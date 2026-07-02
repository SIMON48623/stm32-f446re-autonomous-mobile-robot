/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app.c
 *
 * @author Yuzhang Wu
 *
 * @brief Application layer — unified entry point and shared state definitions
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "app.h"
#include "app_common.h"
#include "app_control.h"
#include "app_perception.h"
#include "app_localization.h"
#include "app_supervisor.h"
#include "app_planning.h"
#include "app_ui.h"
#include "test_unit.h"

/* Private constants ---------------------------------------------------------*/

/** @brief Supervisor request queue depth */
#define SUPERVISOR_REQ_QUEUE_DEPTH  8

/* Exported variables --------------------------------------------------------*/

/** @brief Current system mode — only SupervisorTask writes this */
volatile SystemMode_t g_systemMode = SYS_MODE_IDLE;

/** @brief Fault flags — written by various tasks, read by Supervisor */
volatile uint32_t g_faultFlags = FAULT_NONE;

/* RTOS communication handles ------------------------------------------------*/

/** @brief Queue for SupervisorTask requests */
QueueHandle_t g_supervisorReqQueue = NULL;

/** @brief Event group for system-wide status flags */
EventGroupHandle_t g_systemEventFlags = NULL;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize the entire application layer
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 *
 * Creates RTOS communication primitives and initializes all submodules
 * in dependency order: Control -> Perception -> Localization ->
 * Supervisor -> Planning -> UI/Comm.
 */
int app_init(void)
{
    int ret;

    APP_DEBUG("[APP] Initializing application layer...\r\n");

    /** Create RTOS communication primitives (FreeRTOS native API) */
    g_supervisorReqQueue = xQueueCreate(SUPERVISOR_REQ_QUEUE_DEPTH,
                                         sizeof(SupervisorRequest_t));
    if (g_supervisorReqQueue == NULL) {
        APP_DEBUG("[APP] Failed to create supervisor request queue\r\n");
        return -1;
    }

    g_systemEventFlags = xEventGroupCreate();
    if (g_systemEventFlags == NULL) {
        APP_DEBUG("[APP] Failed to create system event flags\r\n");
        return -1;
    }

    APP_DEBUG("[APP] RTOS primitives created\r\n");

    /** Initialize submodules in order of dependency */
    // ret = app_control_init();
    // if (ret != 0) {
    //     return ret;
    // }

    // ret = app_perception_init();
    // if (ret != 0) {
    //     return ret;
    // }

    // ret = app_localization_init();
    // if (ret != 0) {
    //     return ret;
    // }

    // ret = app_supervisor_init();
    // if (ret != 0) {
    //     return ret;
    // }

    // ret = app_planning_init();
    // if (ret != 0) {
    //     return ret;
    // }

    // ret = app_ui_comm_init();
    // if (ret != 0) {
    //     return ret;
    // }

    /** Initialize unit test module */
    ret = test_unit_init();
    if (ret != 0) {
        APP_DEBUG("[APP] Unit test init failed: %d\r\n", ret);
        return ret;
    }

    /** Run OLED display test */
    ret = test_oled_display();
    if (ret != 0) {
        APP_DEBUG("[APP] OLED test failed: %d\r\n", ret);
        return ret;
    }

    /** Run odometry verification test (blocks forever, prints pose via serial) */
    ret = test_odometry();
    if (ret != 0) {
        APP_DEBUG("[APP] Odometry test failed: %d\r\n", ret);
        return ret;
    }

    APP_DEBUG("[APP] All submodules initialized successfully\r\n");
    return 0;
}
