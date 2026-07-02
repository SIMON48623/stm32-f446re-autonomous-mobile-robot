/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_supervisor.c
 *
 * @author Yuzhang Wu
 *
 * @brief SupervisorTask — system state machine arbiter, mode transitions
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "app_supervisor.h"
#include "app_common.h"
#include "app_control.h"
#include "app_planning.h"
#include "app_ui.h"
#include "lib_map.h"
#include "lib_maze.h"

/* Private constants ---------------------------------------------------------*/

/** @brief SupervisorTask stack depth (words) */
#define SUPERVISOR_TASK_STACK_DEPTH (256U)

/** @brief SupervisorTask priority */
#define SUPERVISOR_TASK_PRIORITY    (4)

/* Private variables ---------------------------------------------------------*/

/** @brief SupervisorTask handle */
static TaskHandle_t g_supervisorTaskHandle;

/** @brief Default exit grid coordinate (maze center) */
#define SUPERVISOR_DEFAULT_EXIT_GX  MAZE_EXIT_GX
#define SUPERVISOR_DEFAULT_EXIT_GY  MAZE_EXIT_GY

/** @brief Start and exit grid coordinates */
static int g_startGx = 0;
static int g_startGy = 0;
static int g_exitGx  = SUPERVISOR_DEFAULT_EXIT_GX;
static int g_exitGy  = SUPERVISOR_DEFAULT_EXIT_GY;
static bool g_startCaptured = false;

/* Private function prototypes -----------------------------------------------*/

/**
 * @brief SupervisorTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void supervisor_task_entry(void *argument);

/**
 * @brief Supervisor subsystem init
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int supervisor_init(void);

/**
 * @brief Periodic supervisor update — state machine logic
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void supervisor_update(void);

/**
 * @brief Handle an incoming supervisor request
 * @param[in]  pReq : Pointer to the request message
 * @param[out] : None
 * @return None
 */
static void supervisor_handle_request(const SupervisorRequest_t *pReq);

/**
 * @brief Check fault flags and transition to FAULT if needed
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void supervisor_check_faults(void);

/**
 * @brief Convert system mode enum to string for debug output
 * @param[in]  mode : System mode enum value
 * @param[out] : None
 * @return Pointer to static string representation
 */
static const char *supervisor_mode_to_string(SystemMode_t mode);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Supervisor subsystem init
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int supervisor_init(void)
{
    g_systemMode = SYS_MODE_IDLE;
    g_faultFlags = FAULT_NONE;
    g_startCaptured = false;

    APP_DEBUG("[APP_SUP] Supervisor initialized, mode=IDLE\r\n");
    return 0;
}

/**
 * @brief SupervisorTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void supervisor_task_entry(void *argument)
{
    (void)argument;
    TickType_t lastWakeTime = xTaskGetTickCount();
    SupervisorRequest_t req;

    for (;;) {
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(APP_SUPERVISOR_PERIOD_MS));

        /** Drain all pending requests from the queue (non-blocking) */
        while (xQueueReceive(g_supervisorReqQueue, &req, 0) == pdPASS) {
            supervisor_handle_request(&req);
        }

        /** Check fault flags and update state machine */
        supervisor_check_faults();
        supervisor_update();
    }
}

/**
 * @brief Periodic supervisor update — state machine logic
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void supervisor_update(void)
{
    switch (g_systemMode) {
    case SYS_MODE_IDLE:
        break;

    case SYS_MODE_READY:
        break;

    case SYS_MODE_EXPLORE:
        if (!g_startCaptured) {
            Pose_t pose;
            if (app_control_get_pose(&pose) == 0) {
                maze_world_to_grid(pose.x, pose.y, &g_startGx, &g_startGy);
                g_startCaptured = true;
                APP_DEBUG("[APP_SUP] Start captured: grid(%d,%d)\r\n",
                          g_startGx, g_startGy);
            }
        }
        break;

    case SYS_MODE_GO_EXIT:
    case SYS_MODE_RETURN_HOME:
        break;

    case SYS_MODE_FAULT:
        break;

    case SYS_MODE_E_STOP:
        break;

    default:
        g_systemMode = SYS_MODE_IDLE;
        break;
    }
}

/**
 * @brief Handle an incoming supervisor request
 * @param[in]  pReq : Pointer to the request message
 * @param[out] : None
 * @return None
 */
static void supervisor_handle_request(const SupervisorRequest_t *pReq)
{
    if (pReq == NULL) {
        return;
    }

    switch (pReq->type) {
    case REQ_TYPE_SET_MODE:
        if (pReq->targetMode >= SYS_MODE_COUNT) break;

        if (pReq->source == REQ_SOURCE_PLANNING) {
            if (pReq->targetMode == SYS_MODE_GO_EXIT &&
                g_systemMode == SYS_MODE_EXPLORE) {
                APP_DEBUG("[APP_SUP] EXPLORE → GO_EXIT\r\n");
                g_systemMode = SYS_MODE_GO_EXIT;
                app_planning_set_goal(g_exitGx, g_exitGy);
            } else if (pReq->targetMode == SYS_MODE_IDLE &&
                       g_systemMode == SYS_MODE_GO_EXIT) {
                APP_DEBUG("[APP_SUP] GO_EXIT goal reached → RETURN_HOME\r\n");
                g_systemMode = SYS_MODE_RETURN_HOME;
                app_planning_set_goal(g_startGx, g_startGy);
            } else if (pReq->targetMode == SYS_MODE_IDLE &&
                       g_systemMode == SYS_MODE_RETURN_HOME) {
                APP_DEBUG("[APP_SUP] RETURN_HOME goal reached → IDLE\r\n");
                g_systemMode = SYS_MODE_IDLE;
            }
        } else {
            APP_DEBUG("[APP_SUP] Mode: %s -> %s (from %d)\r\n",
                      supervisor_mode_to_string(g_systemMode),
                      supervisor_mode_to_string(pReq->targetMode),
                      pReq->source);
            g_systemMode = pReq->targetMode;

            if (pReq->targetMode == SYS_MODE_GO_EXIT) {
                app_planning_set_goal(g_exitGx, g_exitGy);
            } else if (pReq->targetMode == SYS_MODE_RETURN_HOME) {
                app_planning_set_goal(g_startGx, g_startGy);
            }

            app_ui_refresh_now();
        }

        if (g_systemEventFlags != NULL) {
            xEventGroupSetBits(g_systemEventFlags, EVT_FLAG_MODE_CHANGED);
        }
        break;

    case REQ_TYPE_E_STOP:
        APP_DEBUG("[APP_SUP] E-STOP requested (from %d)\r\n", pReq->source);
        g_systemMode = SYS_MODE_E_STOP;
        g_faultFlags |= FAULT_E_STOP_INPUT;
        app_ui_refresh_now();
        break;

    case REQ_TYPE_RESUME:
        if (g_systemMode == SYS_MODE_FAULT) {
            APP_DEBUG("[APP_SUP] Resume from FAULT\r\n");
            g_systemMode = SYS_MODE_IDLE;
            g_faultFlags = FAULT_NONE;
        }
        break;

    default:
        break;
    }
}

/**
 * @brief Check fault flags and transition to FAULT if needed
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void supervisor_check_faults(void)
{
    if (g_faultFlags != FAULT_NONE && g_systemMode != SYS_MODE_E_STOP) {
        APP_DEBUG("[APP_SUP] Fault detected: 0x%04lX, entering FAULT mode\r\n",
                  (unsigned long)g_faultFlags);
        g_systemMode = SYS_MODE_FAULT;
        app_ui_refresh_now();
    }
}

/**
 * @brief Convert system mode enum to string for debug output
 * @param[in]  mode : System mode enum value
 * @param[out] : None
 * @return Pointer to static string representation
 */
static const char *supervisor_mode_to_string(SystemMode_t mode)
{
    switch (mode) {
    case SYS_MODE_IDLE:         return "IDLE";
    case SYS_MODE_READY:        return "READY";
    case SYS_MODE_EXPLORE:      return "EXPLORE";
    case SYS_MODE_GO_EXIT:      return "GO_EXIT";
    case SYS_MODE_RETURN_HOME:  return "RETURN_HOME";
    case SYS_MODE_FAULT:        return "FAULT";
    case SYS_MODE_E_STOP:       return "E_STOP";
    default:                    return "UNKNOWN";
    }
}

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize SupervisorTask and create the RTOS task
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
int app_supervisor_init(void)
{
    int ret = supervisor_init();
    if (ret != 0) {
        APP_DEBUG("[APP_SUP] Supervisor init failed: %d\r\n", ret);
        return ret;
    }

    /** Create SupervisorTask (FreeRTOS native API) */
    BaseType_t xRet = xTaskCreate(supervisor_task_entry,
                                   "SupervisorTask",
                                   SUPERVISOR_TASK_STACK_DEPTH,
                                   NULL,
                                   SUPERVISOR_TASK_PRIORITY,
                                   &g_supervisorTaskHandle);
    if (xRet != pdPASS) {
        APP_DEBUG("[APP_SUP] Failed to create SupervisorTask\r\n");
        return -1;
    }

    APP_DEBUG("[APP_SUP] SupervisorTask created\r\n");
    return 0;
}

void app_supervisor_set_exit(int gx, int gy)
{
    g_exitGx = gx;
    g_exitGy = gy;
    APP_DEBUG("[APP_SUP] Exit set: grid(%d,%d)\r\n", gx, gy);
}
