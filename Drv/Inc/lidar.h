/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file rplidar.h
 *
 * @author Yuzhang Wu
 *
 * @brief RPLIDAR C1 Driver - Protocol parsing, frame synchronization, data
 * extraction Uses USART3 @ 921600 baud with DMA + Idle interrupt for circular
 * reception
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef RPLIDAR_H
#define RPLIDAR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include "usart.h"
#include <stdbool.h>
#include <stdint.h>

/* ==================== Configuration Constants ==================== */

/** RPLIDAR C1 Communication Settings */
#define RPLIDAR_UART (&huart3)   ///< USART3 for RPLIDAR connection
#define RPLIDAR_BAUDRATE 460800U ///< RPLIDAR C1 baudrate

/** Frame Format (RPLIDAR C1 Protocol) */
#define RPLIDAR_BUFFER_SIZE 40U

/** Data Structure Sizes */
#define RPLIDAR_POINTS_QUEUE_LEN 130U   ///< Points per 360° scan

/** Timing Parameters (ms) */
#define RPLIDAR_SCAN_TIMEOUT 1000U ///< Maximum time between frames (1s)
#define RPLIDAR_SAMPLE_INTERVAL_US                                             \
  (1000000UL / 2048UL) ///< Time between samples at 2048Hz internal rate

/**
 * @brief Perception valid debounce thresholds
 * N consecutive valid frames → lidarValid=true
 * M consecutive invalid frames → lidarValid=false
 */
#define PERC_VALID_DEBOUNCE_N    3U
#define PERC_VALID_DEBOUNCE_M    2U

/**
 * @brief Frame sync watchdog: if no SOF detected within this period (ms),
 *        reset parser state machine to recover from half-frame lockup.
 */
#define LIDAR_SOF_TIMEOUT_MS     200U

/** Angular Resolution */
#define RPLIDAR_ANGLES_TOTAL 360U    ///< Full rotation in degrees
#define RPLIDAR_ANGLES_RESOLUTION 2U ///< ~2° resolution (360° / 180 points)

/** Distance Limits (mm) */
#define RPLIDAR_DISTANCE_MIN_MM 100U ///< Minimum valid distance (0.1m)
#define RPLIDAR_DISTANCE_MAX_MM                                                \
  8190U ///< Maximum valid distance (8.19m from protocol)

/** Checksum Calculation */
#define RPLIDAR_CHECKSUM_MASK 0xFF ///< XOR checksum mask

/* ==================== Data Structures ==================== */

/** Single laser measurement point */
typedef struct {
  uint8_t quality;
  float distance_mm;     ///< Distance in millimeters
  float angle_deg;       ///< Angle in degrees (0-360)
} RplidarPoint_t;

typedef struct {
  uint16_t w;
  uint16_t r;
  RplidarPoint_t points[RPLIDAR_POINTS_QUEUE_LEN]; ///< Array of 180 points
} PointsQueue_t;

/** RPLIDAR driver state machine */
typedef enum {
  RPLIDAR_STATE_IDLE = 0,
  RPLIDAR_STATE_INIT_WAIT_DESC,  ///< Waiting for 7-byte response descriptor (non-blocking IT)
  RPLIDAR_STATE_SCAN,            ///< Actively receiving measurement data via DMA
  RPLIDAR_STATE_TIMEOUT          ///< Frame acquisition timed out
} RplidarState_t;

/** RPLIDAR driver handle - maintains all internal state */
typedef struct {
  RplidarState_t state;                  
  uint8_t rx_buffer[RPLIDAR_BUFFER_SIZE]; 
  bool initialized;                      
  PointsQueue_t points_queue;

  /* Non-blocking init: response descriptor reception */
  uint8_t  init_desc_buf[7];          /**< 7-byte response descriptor buffer */
  uint8_t  init_desc_idx;             /**< Bytes received so far */
  uint32_t init_desc_start_tick;      /**< Tick when we started waiting for descriptor */

  /* Frame sync / health monitoring */
  uint32_t last_sof_tick_ms;          /**< Last start-of-frame tick (for watchdog) */
  uint32_t sof_timeout_reset_count;   /**< Number of parser resets due to SOF timeout */
  uint32_t queue_overflow_count;      /**< Number of times queue was full on insert */
} RplidarDriver_t;

/* ==================== API Functions ==================== */

/**
 * @brief Initialize RPLIDAR driver
 * @param[in] driver: Pointer to RplidarDriver_t instance
 * @return 0 on success, negative error code on failure
 */
int rplidar_init(RplidarDriver_t *driver);

/**
 * @brief Get the default LiDAR driver instance used by BSP callbacks
 * @return Pointer to the singleton driver instance
 */
RplidarDriver_t *rplidar_get_default_driver(void);

/**
 * @brief Handle UART Rx event forwarded from Bsp layer
 * @param[in] huart: UART handle that triggered the event
 * @param[in] size: HAL-reported received byte count
 */
void lidar_on_uart_rx_event(UART_HandleTypeDef *huart, uint16_t size);

/**
 * @brief Start continuous scanning mode (blocking init: STOP → drain → SCAN → descriptor → DMA)
 * @param[in] driver: Pointer to RplidarDriver_t instance
 * @return 1 on success (DMA scanning started), negative error code on failure
 */
int rplidar_start_scanning(RplidarDriver_t *driver);

/**
 * @brief Non-blocking init poll (DEPRECATED — rplidar_start_scanning now handles init synchronously)
 */
int rplidar_init_poll(RplidarDriver_t *driver);

/**
 * @brief Stop scanning mode (motor spins down)
 * @param[in] driver: Pointer to RplidarDriver_t instance
 * @return 0 on success, negative error code on failure
 */
int rplidar_stop_scanning(RplidarDriver_t *driver);

/**
 * @brief Process incoming UART data (called from ISR or polling)
 * @param[in] driver: Pointer to RplidarDriver_t instance
 * @param[in] data: Byte to process
 * @param[in] size: Number of bytes processed
 */
void rplidar_process_byte(RplidarDriver_t *driver, uint8_t data, uint16_t size);


bool rplidar_get_point(RplidarDriver_t *driver, RplidarPoint_t *ptn);


/**
 * @brief Check if new scan data is available
 * @param[in] driver: Pointer to RplidarDriver_t instance
 * @return true if data_ready flag is set
 */
bool rplidar_is_data_available(RplidarDriver_t *driver);

/**
 * @brief Clear the data_ready flag (acknowledge data receipt)
 * @param[in] driver: Pointer to RplidarDriver_t instance
 */
void rplidar_acknowledge_data(RplidarDriver_t *driver);

/**
 * @brief Get driver health/status
 * @param[in] driver: Pointer to RplidarDriver_t instance
 * @return true if driver is initialized and receiving data
 */
bool rplidar_is_healthy(RplidarDriver_t *driver);

/**
 * @brief Calculate distance metric for a single point
 * @param[in] point: Pointer to RplidarPoint_t
 * @return Distance classification: -1=invalid, 0=near, 1=far, 2=very_far
 */
int rplidar_point_distance_metric(const RplidarPoint_t *point);

/* ==================== Internal Functions (for external use)
 * ==================== */

/**
 * @brief SOF frame sync watchdog — call periodically from PerceptionTask
 *
 * Detects half-frame lockup (no start-of-frame byte within timeout)
 * and resets DMA reception cleanly. Must be called at ≥ 20 Hz.
 */
void lidar_check_frame_timeout(void);

/**
 * @brief Internal function to parse a validated frame
 * Called when RPLIDAR_STATE_VALIDATED is reached
 */
void rplidar_parse_frame(RplidarDriver_t *driver);

/**
 * @brief USART3 Idle Interrupt Handler callback - Called from usart.c
 * Processes all bytes received via DMA
 */
void rplidar_on_uart_idle();

/**
 * @brief Direct distance array — ISR writes directly, PerceptionTask reads
 *
 * Updated by DMA callback after each 5-byte sample is parsed.
 * Each write is atomic (uint16_t on Cortex-M4), so no lock needed.
 * PerceptionTask copies this array into its snapshot each cycle.
 */
#define LIDAR_DIST_BINS  360U
extern volatile uint16_t g_lidar_direct_dist[LIDAR_DIST_BINS];

/** @brief Flag: set true by ISR after first valid sample received */
extern volatile bool g_lidar_direct_valid;

/** @brief Flag: set by ISR when angle wraps to <10° (start of new 360° rotation) */
extern volatile bool g_lidar_new_scan_flag;

/** Clear all distance bins (call from PerceptionTask at start of each cycle) */
void lidar_direct_dist_clear(void);

/* Debug counters for DMA reception diagnostics */
extern volatile uint32_t g_lidar_dma_cb_count;
extern volatile uint32_t g_lidar_parse_ok_count;
extern volatile uint32_t g_lidar_parse_fail_count;
extern volatile uint32_t g_lidar_dma_err_count;
extern volatile uint32_t g_lidar_sof_timeout_count;
extern volatile uint32_t g_lidar_queue_overflow_count;

#ifdef __cplusplus
}
#endif

#endif /* RPLIDAR_H */

