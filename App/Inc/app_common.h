/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_common.h
 *
 * @author Yuzhang Wu
 *
 * @brief Common definitions for the AMR application layer
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef APP_COMMON_H
#define APP_COMMON_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "event_groups.h"

/* Debug macros --------------------------------------------------------------*/
#define APP_DEBUG_ENABLE  /**< Comment out to disable debug output */
/**
 * @brief Debug output macro
 * @note  Define APP_DEBUG_ENABLE to enable debug printf output
 *        Comment out or undefine to disable all debug output in production
 */
#ifdef APP_DEBUG_ENABLE
    #define APP_DEBUG(fmt, ...) printf(fmt, ##__VA_ARGS__)
#else
    #define APP_DEBUG(fmt, ...) ((void)0)
#endif

/* Exported constants --------------------------------------------------------*/

/** @brief ControlTask period (ms) */
#define APP_CONTROL_PERIOD_MS       10

/** @brief PerceptionTask period (ms) */
#define APP_PERCEPTION_PERIOD_MS    50

/** @brief LocalizationMappingTask period (ms) */
#define APP_LOCALIZATION_PERIOD_MS  100

/** @brief SupervisorTask period (ms) */
#define APP_SUPERVISOR_PERIOD_MS    50

/** @brief PlanningTask period (ms) */
#define APP_PLANNING_PERIOD_MS      100

/** @brief UiCommTask period (ms) */
#define APP_UICOMM_PERIOD_MS        100

/** @brief Number of LiDAR points per scan (placeholder) */
#define LIDAR_POINTS_PER_SCAN       360

/** @brief Motor stall detection: PWM offset threshold (|pwm| > this = candidate) */
#define MOTOR_STALL_PWM_THRESHOLD   200

/** @brief Motor stall detection: RPM below this = wheel not moving */
#define MOTOR_STALL_RPM_THRESHOLD   2.0f

/** @brief Motor stall detection: persistence in ControlTask cycles (10ms each) */
#define MOTOR_STALL_PERSIST_CYCLES  50

/* Exported types ------------------------------------------------------------*/

/**
 * @brief System operating mode
 * @note  SupervisorTask is the sole arbiter of state transitions
 */
typedef enum {
    SYS_MODE_IDLE = 0,          /**< Idle: motors stopped, waiting for start */
    SYS_MODE_READY,             /**< Ready: system armed, waiting for command */
    SYS_MODE_EXPLORE,           /**< Explore: autonomous maze exploration */
    SYS_MODE_GO_EXIT,           /**< Go Exit: navigate from Start to Exit */
    SYS_MODE_RETURN_HOME,       /**< Return Home: navigate from Exit to Start */
    SYS_MODE_FAULT,             /**< Fault: recoverable error detected */
    SYS_MODE_E_STOP,            /**< Emergency Stop: immediate halt */
    SYS_MODE_COUNT              /**< Number of modes (do not use as mode) */
} SystemMode_t;

/**
 * @brief Fault flags (bitfield)
 * @note  Each bit represents an independent fault source
 */
typedef enum {
    FAULT_NONE              = 0x0000,
    FAULT_LIDAR_TIMEOUT     = 0x0001,   /**< LiDAR data not received in time */
    FAULT_ENCODER_STUCK     = 0x0002,   /**< Encoder reports zero for too long */
    FAULT_BATTERY_LOW       = 0x0004,   /**< Battery voltage below threshold */
    FAULT_MOTOR_STALL       = 0x0008,   /**< Motor current too high */
    FAULT_PLANNING_FAILED   = 0x0010,   /**< Planner cannot find valid path */
    FAULT_E_STOP_INPUT      = 0x0020    /**< Hardware e-stop button pressed */
} FaultFlag_t;

/**
 * @brief Supervisor request source
 */
typedef enum {
    REQ_SOURCE_NONE = 0,
    REQ_SOURCE_UI,              /**< Request from UiCommTask */
    REQ_SOURCE_COMM,            /**< Request from CommTask (Bluetooth) */
    REQ_SOURCE_SAFETY,          /**< Request from safety fault detection */
    REQ_SOURCE_PLANNING         /**< Request from PlanningTask (goal reached) */
} RequestSource_t;

/**
 * @brief Supervisor request type
 */
typedef enum {
    REQ_TYPE_NONE = 0,
    REQ_TYPE_SET_MODE,          /**< Request to change system mode */
    REQ_TYPE_E_STOP,            /**< Emergency stop request */
    REQ_TYPE_RESUME             /**< Resume from fault/idle */
} RequestType_t;

/**
 * @brief Supervisor request message (passed via queue)
 */
typedef struct {
    RequestSource_t source;     /**< Who sent this request */
    RequestType_t   type;       /**< What kind of request */
    SystemMode_t    targetMode; /**< Target mode (for REQ_TYPE_SET_MODE) */
} SupervisorRequest_t;

/**
 * @brief Robot pose estimate (2D)
 */
typedef struct {
    float x;                    /**< X position in meters */
    float y;                    /**< Y position in meters */
    float theta;                /**< Heading angle in radians */
} Pose_t;

/**
 * @brief Differential drive wheel speeds
 */
typedef struct {
    float leftRpm;              /**< Left wheel speed in rpm */
    float rightRpm;             /**< Right wheel speed in rpm */
} WheelSpeed_t;

/**
 * @brief Control target — what the robot should be doing
 */
typedef struct {
    float linearVel;            /**< Linear velocity command (m/s) */
    float angularVel;           /**< Angular velocity command (rad/s) */
    bool  active;               /**< Whether motion commands are valid */
} ControlTarget_t;

/**
 * @brief Perception snapshot — latest sensor readings
 * @note  This is a "latest value" structure, not a queue
 */
typedef struct {
    float    leftSpeedRpm;      /**< Left wheel current speed (rpm) */
    float    rightSpeedRpm;     /**< Right wheel current speed (rpm) */
    float    imuYaw;            /**< IMU yaw angle (degrees) */
    float    imuPitch;          /**< IMU pitch angle (degrees) */
    float    imuRoll;           /**< IMU roll angle (degrees) */
    uint32_t timestampMs;       /**< Timestamp when snapshot was taken */
    bool     lidarValid;        /**< Whether LiDAR data is valid (debounced) */
    uint16_t lidarDist[LIDAR_POINTS_PER_SCAN]; /**< LiDAR distances (mm) */

    /* Perception health — for Planner safety gating */
    uint8_t  percValidDebounceCnt;   /**< Consecutive valid/invalid frames counter */
    uint32_t percFrameCount;         /**< Total perception frames processed */
    uint32_t percOkCount;            /**< Frames with pointsReceived > 0 */
    uint32_t percFailCount;          /**< Frames with pointsReceived == 0 */
    uint32_t percHeartbeatMs;        /**< Last perception update timestamp */
} PerceptionSnapshot_t;

/**
 * @brief Planning output — navigation commands for the control layer
 */
typedef struct {
    float targetLinearVel;      /**< Target linear velocity (m/s) */
    float targetAngularVel;     /**< Target angular velocity (rad/s) */
    bool  hasTarget;            /**< Whether a valid target exists */
    bool  goalReached;          /**< Whether the current goal has been reached */
} PlanningOutput_t;

/* Exported variables (declared extern, defined in app.c) --------------------*/

/** @brief Current system mode — only SupervisorTask writes this */
extern volatile SystemMode_t g_systemMode;

/** @brief Fault flags — written by various tasks, read by Supervisor */
extern volatile uint32_t g_faultFlags;

/* Exported RTOS communication handles (defined in app.c) --------------------*/

/** @brief Queue for SupervisorTask requests (SupervisorRequest_t) */
extern QueueHandle_t g_supervisorReqQueue;

/** @brief Event group for system-wide status flags */
extern EventGroupHandle_t g_systemEventFlags;

/* System event flag bit positions */
#define EVT_FLAG_LIDAR_READY    (1U << 0)   /**< New LiDAR frame available */
#define EVT_FLAG_ODOM_READY     (1U << 1)   /**< New odometry data available */
#define EVT_FLAG_MAP_UPDATED    (1U << 2)   /**< Map has been updated */
#define EVT_FLAG_PATH_READY     (1U << 3)   /**< New path available from planner */
#define EVT_FLAG_MODE_CHANGED   (1U << 4)   /**< System mode just changed */

#ifdef __cplusplus
}
#endif

#endif /* APP_COMMON_H */
