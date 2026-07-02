/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_perception.c
 *
 * @author Yuzhang Wu
 *
 * @brief PerceptionTask — LiDAR frame handling, encoder data, sensor snapshot
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "app_perception.h"
#include "app_common.h"
#include "lidar.h"
#include <string.h>

/* Private constants ---------------------------------------------------------*/

/** @brief PerceptionTask stack depth (words) */
#define PERCEPTION_TASK_STACK_DEPTH     (512U)

/** @brief PerceptionTask priority */
#define PERCEPTION_TASK_PRIORITY        (24)

/** @brief LiDAR frame timeout threshold (ms) */
#define LIDAR_TIMEOUT_MS                100U

/** @brief Global distance offset added to raw LiDAR readings (mm) */
#define LIDAR_DIST_OFFSET_MM            280U

/** @brief Maximum valid LiDAR distance after offset correction (mm) */
#define LIDAR_MAX_VALID_DIST_MM         6000U

/* Private variables ---------------------------------------------------------*/

/** @brief PerceptionTask handle */
static TaskHandle_t g_perceptionTaskHandle;

/** @brief Latest perception snapshot (latest-value pattern) */
static PerceptionSnapshot_t g_perceptionSnapshot;

/** @brief LiDAR driver instance */
static RplidarDriver_t *g_rplidarDriver = NULL;

/** @brief LiDAR last valid frame time (milliseconds) */
static uint32_t g_lastLidarFrameTimeMs = 0;

/** @brief Whether LiDAR scanning has been started */
static bool g_lidarScanningStarted = false;

/** @brief LiDAR retry cooldown tick — wait before re-sending scan command */
static TickType_t g_lidarRetryCooldownTick = 0;
#define LIDAR_RETRY_COOLDOWN_MS  800U


/* Private function prototypes -----------------------------------------------*/

/**
 * @brief PerceptionTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void perception_task_entry(void *argument);

/**
 * @brief Perception subsystem init
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int perception_hw_init(void);

/**
 * @brief Periodic perception update — collect sensor data into snapshot
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void perception_update(void);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Perception subsystem init
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int perception_hw_init(void)
{
    /** Clear snapshot to zero */
    memset(&g_perceptionSnapshot, 0, sizeof(g_perceptionSnapshot));
    g_perceptionSnapshot.lidarValid = false;

    /** Initialize RPLIDAR driver (defer start_scanning to task context) */
    g_rplidarDriver = rplidar_get_default_driver();
    if (rplidar_init(g_rplidarDriver) != 0) {
        APP_DEBUG("[APP_PERC] RPLIDAR init failed\r\n");
        return -1;
    }

    APP_DEBUG("[APP_PERC] Perception subsystem initialized\r\n");

    return 0;
}

/**
 * @brief PerceptionTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void perception_task_entry(void *argument)
{
    (void)argument;
    TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(APP_PERCEPTION_PERIOD_MS));

        /** Heartbeat: print every 1s (20 cycles at 50ms) */
        // static uint32_t hb = 0;
        // if (++hb >= 20) {
        //     hb = 0;
        //     APP_DEBUG("[PERC_HB] scan=%d dma_cb=%lu ok=%lu fail=%lu"
        //               " dma_err=%lu uart_err=%lX\r\n",
        //               g_lidarScanningStarted,
        //               (unsigned long)g_lidar_dma_cb_count,
        //               (unsigned long)g_lidar_parse_ok_count,
        //               (unsigned long)g_lidar_parse_fail_count,
        //               (unsigned long)g_lidar_dma_err_count,
        //               (unsigned long)RPLIDAR_UART->ErrorCode);
        //     fflush(stdout);
        // }

        /** Start LiDAR scanning (blocking descriptor handshake).
         *  Returns 1 on success, negative on failure. */
        if (!g_lidarScanningStarted) {
            TickType_t now = xTaskGetTickCount();

            /* ── Cooldown after failed attempt: wait before retry ── */
            if (g_lidarRetryCooldownTick != 0) {
                if ((now - g_lidarRetryCooldownTick)
                    < pdMS_TO_TICKS(LIDAR_RETRY_COOLDOWN_MS)) {
                    fflush(stdout);
                    continue;
                }
                g_lidarRetryCooldownTick = 0;
                APP_DEBUG("[APP_PERC] Cooldown over, retrying scan...\r\n");
            }
            APP_DEBUG("[APP_PERC] Sending LiDAR scan command...\r\n");
            fflush(stdout);
            int startRet = rplidar_start_scanning(g_rplidarDriver);
            if (startRet == 1) {
                APP_DEBUG("[APP_PERC] RPLIDAR C1 started @ 460800 baud\r\n");
                g_lidarScanningStarted = true;
                g_lastLidarFrameTimeMs = now;
            } else {
                APP_DEBUG("[APP_PERC] start_scanning failed (%d), cooldown\r\n",
                          startRet);
                g_lidarRetryCooldownTick = now;
            }
            fflush(stdout);
            continue;
        }

        perception_update();
    }
}

/**
 * @brief Periodic perception update — collect sensor data into snapshot
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void perception_update(void)
{

    /**
     * SOF frame sync watchdog: detects half-frame lockup and resets DMA.
     * Called every 50ms — well within LIDAR_SOF_TIMEOUT_MS (200ms).
     */
    lidar_check_frame_timeout();

    /**
     * Copy distance data from the direct array (written by DMA ISR).
     * The ISR updates g_lidar_direct_dist[] in real-time using min-tracking
     * (keeps the smallest non-zero distance per bin).  No explicit clear
     * is needed — the LiDAR's ~182ms rotation cycle naturally overwrites
     * all bins with fresh data.  Maximum staleness is one rotation period,
     * which is acceptable for wall-following at 200ms planning cycle.
     */
    int pointsReceived = 0;
    for (uint32_t i = 0; i < LIDAR_DIST_BINS && i < LIDAR_POINTS_PER_SCAN; i++) {
        uint16_t d = g_lidar_direct_dist[i];
        if (d > 0U) {
            uint32_t corrected = (uint32_t)d + LIDAR_DIST_OFFSET_MM;
            if (corrected > LIDAR_MAX_VALID_DIST_MM) corrected = LIDAR_MAX_VALID_DIST_MM;
            g_perceptionSnapshot.lidarDist[i] = (uint16_t)corrected;
            pointsReceived++;
        } else {
            g_perceptionSnapshot.lidarDist[i] = 0;
        }
    }

    /**
     * PERC.valid debounce: N=3 consecutive valid frames → lidarValid=true
     *                      M=2 consecutive invalid frames → lidarValid=false
     *
     * Rationale: a single dropped frame (UART glitch) should NOT invalidate
     * perception; conversely, a single good frame after sustained outage
     * should not immediately re-enable Planner at full speed.
     */
    g_perceptionSnapshot.percFrameCount++;
    if (pointsReceived > 0) {
        g_perceptionSnapshot.percOkCount++;
        if (g_perceptionSnapshot.percValidDebounceCnt < PERC_VALID_DEBOUNCE_N) {
            g_perceptionSnapshot.percValidDebounceCnt++;
        }
    } else {
        g_perceptionSnapshot.percFailCount++;
        if (g_perceptionSnapshot.percValidDebounceCnt > 0) {
            g_perceptionSnapshot.percValidDebounceCnt--;
        }
    }

    /** Apply hysteresis: only transition lidarValid after threshold */
    if (g_perceptionSnapshot.percValidDebounceCnt >= PERC_VALID_DEBOUNCE_N) {
        g_perceptionSnapshot.lidarValid = true;
    } else if (g_perceptionSnapshot.percValidDebounceCnt == 0) {
        g_perceptionSnapshot.lidarValid = false;
    }
    /* else: hold current state (hysteresis zone) */

    /** Timestamps for freshness checks */
    g_perceptionSnapshot.timestampMs = xTaskGetTickCount();
    g_perceptionSnapshot.percHeartbeatMs = g_perceptionSnapshot.timestampMs;

    /* Debug: log point count every 2s */
    {
        static uint32_t dbghb = 0;
        if (++dbghb >= 40) {
            dbghb = 0;
            APP_DEBUG("[PERC] pts=%d valid=%d deb=%u ok=%lu fail=%lu sof_to=%lu q_ovf=%lu\r\n",
                      pointsReceived,
                      g_perceptionSnapshot.lidarValid,
                      (unsigned)g_perceptionSnapshot.percValidDebounceCnt,
                      (unsigned long)g_perceptionSnapshot.percOkCount,
                      (unsigned long)g_perceptionSnapshot.percFailCount,
                      (unsigned long)g_lidar_sof_timeout_count,
                      (unsigned long)g_lidar_queue_overflow_count);
            fflush(stdout);
        }
    }

    /** Encoder speeds: left as 0 for now (VFH only needs LiDAR) */
    g_perceptionSnapshot.leftSpeedRpm = 0.0f;
    g_perceptionSnapshot.rightSpeedRpm = 0.0f;

    /** IMU fields: left as 0 (ControlTask handles IMU independently) */
    g_perceptionSnapshot.imuYaw   = 0.0f;
    g_perceptionSnapshot.imuPitch = 0.0f;
    g_perceptionSnapshot.imuRoll  = 0.0f;
}

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize PerceptionTask and create the RTOS task
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
int app_perception_init(void)
{
    int ret = perception_hw_init();
    if (ret != 0) {
        APP_DEBUG("[APP_PERC] Perception init failed: %d\r\n", ret);
        return ret;
    }

    /** Create PerceptionTask (FreeRTOS native API) */
    APP_DEBUG("[APP_PERC] heap free before: %u\r\n",
              (unsigned)xPortGetFreeHeapSize());
    fflush(stdout);

    BaseType_t xRet = xTaskCreate(perception_task_entry,
                                   "PercTask",
                                   PERCEPTION_TASK_STACK_DEPTH,
                                   NULL,
                                   PERCEPTION_TASK_PRIORITY,
                                   &g_perceptionTaskHandle);
    APP_DEBUG("[APP_PERC] xTaskCreate returned: %ld\r\n", (long)xRet);
    fflush(stdout);
    if (xRet != pdPASS) {
        APP_DEBUG("[APP_PERC] Failed to create PerceptionTask\r\n");
        return -1;
    }

    APP_DEBUG("[APP_PERC] PerceptionTask created, heap free: %u\r\n",
              (unsigned)xPortGetFreeHeapSize());
    fflush(stdout);
    return 0;
}

/**
 * @brief Get the latest perception snapshot (latest-value pattern)
 * @param[out] snap : Pointer to PerceptionSnapshot_t to receive the copy
 * @return 0 on success, -1 on NULL parameter
 * @note    Non-blocking, returns immediately with a copy of the latest snapshot.
 *          Safe to call from any task context (no mutex — single-writer pattern).
 */
int app_perception_get_snapshot(PerceptionSnapshot_t *snap)
{
    if (snap == NULL) {
        return -1;
    }

    /**
     * Single-writer (PerceptionTask), multi-reader pattern.
     * Since PerceptionSnapshot_t is ~740 bytes (360 × uint16_t + overhead),
     * a simple memcpy is safe as long as the reader doesn't need atomic
     * consistency across all fields. For VFH, only lidarDist matters.
     */
    memcpy(snap, &g_perceptionSnapshot, sizeof(PerceptionSnapshot_t));
    return 0;
}
