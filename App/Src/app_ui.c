/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_ui.c
 *
 * @author Yuzhang Wu
 *
 * @brief UiCommTask — UART commands, Bluetooth telemetry, debug output
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "app_ui.h"
#include "app_common.h"
#include "lib_cmd.h"
/* OLED display is disabled for the video telemetry build. */
/* #include "oled.h" */
/* #include "font.h" */
#include "usart.h"
#include <string.h>

/* Private constants ---------------------------------------------------------*/

/** @brief UiCommTask stack depth (words) */
#define UICOMM_TASK_STACK_DEPTH (512U)

/** @brief UiCommTask priority (lowest among application tasks) */
#define UICOMM_TASK_PRIORITY    (1)

/* Private variables ---------------------------------------------------------*/

/** @brief UiCommTask handle */
static TaskHandle_t g_uiTaskHandle;

/** @brief Terminal command line buffer (USART2) */
static CmdLineBuffer_t g_termLineBuf;

/** @brief Bluetooth command line buffer (USART1) */
static CmdLineBuffer_t g_btLineBuf;

/** @brief USART2 terminal RX byte storage */
static uint8_t g_termRxByte;

/** @brief USART1 Bluetooth RX byte storage */
static uint8_t g_btRxByte;

/* Private function prototypes -----------------------------------------------*/

/**
 * @brief UiCommTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void ui_comm_task_entry(void *argument);

/**
 * @brief UI subsystem init (migrated from freertos.c)
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int ui_comm_init(void);

/**
 * @brief Periodic UI update — refresh display, check buttons, send telemetry
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void ui_comm_update(void);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief UI subsystem init (migrated from freertos.c)
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int ui_comm_init(void)
{
    /* OLED display disabled: keep UiComm for UART commands and telemetry only. */
    /*
    OLED_Init();
    OLED_NewFrame();
    OLED_PrintASCIIString(0, 0, "AMR System", &afont16x8, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(0, 16, "Booting...", &afont12x6, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    */

    cmd_linebuf_init(&g_termLineBuf);
    cmd_linebuf_init(&g_btLineBuf);
    if (HAL_UART_Receive_IT(&huart1, &g_btRxByte, 1) != HAL_OK) {
        APP_DEBUG("[APP_UI] USART1 RX start failed\r\n");
    }
    if (HAL_UART_Receive_IT(&huart2, &g_termRxByte, 1) != HAL_OK) {
        APP_DEBUG("[APP_UI] USART2 RX start failed\r\n");
    }

    APP_DEBUG("[APP_UI] UI command/telemetry initialized (OLED disabled)\r\n");
    return 0;
}

/**
 * @brief UiCommTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void ui_comm_task_entry(void *argument)
{
    (void)argument;
    TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(APP_UICOMM_PERIOD_MS));
        ui_comm_update();
    }
}

/**
 * @brief Periodic UI update — refresh display, check buttons, send telemetry
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void ui_comm_update(void)
{
    /*
     * OLED display disabled for this build. The UI task is retained for
     * UART command processing and periodic telemetry printing.
     */

    /** TODO: Check button inputs and submit requests to SupervisorTask */
    /** TODO: Check potentiometer for parameter adjustment */
}

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize UiCommTask: command/telemetry task creation
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
int app_ui_comm_init(void)
{
    int ret = ui_comm_init();
    if (ret != 0) {
        APP_DEBUG("[APP_UI] UI init failed: %d\r\n", ret);
        return ret;
    }

    /** Create UiCommTask (FreeRTOS native API) */
    BaseType_t xRet = xTaskCreate(ui_comm_task_entry,
                                   "UiCommTask",
                                   UICOMM_TASK_STACK_DEPTH,
                                   NULL,
                                   UICOMM_TASK_PRIORITY,
                                   &g_uiTaskHandle);
    if (xRet != pdPASS) {
        APP_DEBUG("[APP_UI] Failed to create UiCommTask\r\n");
        return -1;
    }

    APP_DEBUG("[APP_UI] UiCommTask created\r\n");
    return 0;
}

void app_ui_feed_char(char c, int source)
{
    CmdLineBuffer_t *lb;

    lb = (source == CMD_SOURCE_BLUETOOTH) ? &g_btLineBuf : &g_termLineBuf;
    if (cmd_linebuf_feed(lb, c)) {
        APP_DEBUG("[APP_UI] CMD %s: %s\r\n",
                  (source == CMD_SOURCE_BLUETOOTH) ? "BT" : "TERM",
                  lb->buf);
        (void)cmd_parse_and_dispatch(lb->buf, (CmdSource_t)source);
        cmd_linebuf_init(lb);
    }
}

void app_ui_uart_rx_callback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        app_ui_feed_char((char)g_btRxByte, CMD_SOURCE_BLUETOOTH);
        HAL_UART_Receive_IT(&huart1, &g_btRxByte, 1);
    } else if (huart == &huart2) {
        app_ui_feed_char((char)g_termRxByte, CMD_SOURCE_TERMINAL);
        HAL_UART_Receive_IT(&huart2, &g_termRxByte, 1);
    }
}

void app_ui_refresh_now(void)
{
    APP_DEBUG("[APP_UI] refresh_now mode=%d fault=0x%04lX\r\n",
              (int)g_systemMode, (unsigned long)g_faultFlags);
    /* OLED display disabled. */
    ui_comm_update();
}
