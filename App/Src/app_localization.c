/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_localization.c
 *
 * @author Yuzhang Wu
 *
 * @brief LocalizationMappingTask — odometry, pose estimation, map update
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "app_localization.h"
#include "app_common.h"
#include "app_control.h"
#include "lib_odometry.h"
#include "encoder.h"

/* Private constants ---------------------------------------------------------*/

/** @brief LocalizationMappingTask stack depth (words) */
#define LOCALIZATION_TASK_STACK_DEPTH   (256U)

/** @brief LocalizationMappingTask priority */
#define LOCALIZATION_TASK_PRIORITY      (5)

/** @brief Wheel diameter in meters */
#define WHEEL_DIAMETER_M    0.0685f

/** @brief Wheel base (center-to-center) in meters */
#define WHEEL_BASE_M        0.170f

/* Private variables ---------------------------------------------------------*/

/** @brief LocalizationMappingTask handle */
static TaskHandle_t g_localizationTaskHandle;

/** @brief Current robot pose estimate */
static Pose_t g_robotPose;

/** @brief Odometry instance */
static Odometry_t g_odometry;

/* Private function prototypes -----------------------------------------------*/

/**
 * @brief LocalizationMappingTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void localization_task_entry(void *argument);

/**
 * @brief Localization subsystem init
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int localization_init(void);

/**
 * @brief Periodic localization update — odometry + map
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void localization_update(void);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Localization subsystem init
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int localization_init(void)
{
    /** Initialize pose to origin */
    g_robotPose.x = 0.0f;
    g_robotPose.y = 0.0f;
    g_robotPose.theta = 0.0f;

    /** Initialize odometry with robot physical parameters */
    int ret = odometry_init(&g_odometry, WHEEL_DIAMETER_M, WHEEL_BASE_M,
                            ENCODER_CPR);
    if (ret != 0) {
        APP_DEBUG("[APP_LOC] Odometry init failed: %d\r\n", ret);
        return ret;
    }

    /** TODO: Initialize occupancy grid map (lightweight) */

    APP_DEBUG("[APP_LOC] Localization subsystem initialized\r\n");
    return 0;
}

/**
 * @brief LocalizationMappingTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void localization_task_entry(void *argument)
{
    (void)argument;
    TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(APP_LOCALIZATION_PERIOD_MS));
        localization_update();
    }
}

/**
 * @brief Periodic localization update — odometry + map
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void localization_update(void)
{
    /** Step 1: Read encoder deltas from ControlTask */
    int32_t delta_left = 0, delta_right = 0;
    app_control_get_encoder_deltas(&delta_left, &delta_right);

    /** Step 2: Update odometry */
    odometry_update(&g_odometry, delta_left, delta_right);

    /** Step 3: Copy odometry pose to global pose */
    g_robotPose.x = g_odometry.x;
    g_robotPose.y = g_odometry.y;
    g_robotPose.theta = g_odometry.theta;

    /** TODO: If LiDAR data available, attempt scan-based correction */
    /** TODO: Update occupancy grid map with new LiDAR scan */
}

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize LocalizationMappingTask and create the RTOS task
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
int app_localization_init(void)
{
    int ret = localization_init();
    if (ret != 0) {
        APP_DEBUG("[APP_LOC] Localization init failed: %d\r\n", ret);
        return ret;
    }

    /** Create LocalizationMappingTask (FreeRTOS native API) */
    BaseType_t xRet = xTaskCreate(localization_task_entry,
                                   "LocMapTask",
                                   LOCALIZATION_TASK_STACK_DEPTH,
                                   NULL,
                                   LOCALIZATION_TASK_PRIORITY,
                                   &g_localizationTaskHandle);
    if (xRet != pdPASS) {
        APP_DEBUG("[APP_LOC] Failed to create LocalizationMappingTask\r\n");
        return -1;
    }

    APP_DEBUG("[APP_LOC] LocalizationMappingTask created\r\n");
    return 0;
}

/**
 * @brief Get the current robot pose estimate
 * @param[out] pose : Pointer to Pose_t to receive the current estimate
 * @return 0 on success, -1 on invalid parameter
 */
int app_localization_get_pose(Pose_t *pose)
{
    if (pose == NULL) {
        return -1;
    }
    pose->x     = g_robotPose.x;
    pose->y     = g_robotPose.y;
    pose->theta = g_robotPose.theta;
    return 0;
}
