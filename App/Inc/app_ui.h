/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_ui.h
 *
 * @author Yuzhang Wu
 *
 * @brief UiCommTask — UART commands, Bluetooth telemetry, debug output
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef APP_UI_H
#define APP_UI_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "lib_cmd.h"
#include "main.h"

/**
 * @brief Initialize UiCommTask: command/telemetry task creation
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 *
 * Creates the UiCommTask RTOS task with lowest application priority.
 */
int app_ui_comm_init(void);

/**
 * @brief Process one character from a command source (terminal or Bluetooth)
 * @param[in] c      : Received character
 * @param[in] source : CMD_SOURCE_TERMINAL or CMD_SOURCE_BLUETOOTH
 *
 * Feeds the character into the appropriate line buffer. When a complete
 * line is received, parses it and dispatches to SupervisorTask.
 *
 * Call this from UART RX callbacks or polling loops.
 */
void app_ui_feed_char(char c, int source);

/**
 * @brief Handle one-byte UART RX completion for UI command UARTs
 * @param[in] huart : HAL UART handle
 *
 * Intended to be called from the single project-level HAL_UART_RxCpltCallback().
 */
void app_ui_uart_rx_callback(UART_HandleTypeDef *huart);

/**
 * @brief Refresh OLED immediately from task context
 *
 * Used by SupervisorTask after safety-critical mode changes so the display
 * reflects FAULT/E_STOP without waiting for the next UiCommTask period.
 */
void app_ui_refresh_now(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_UI_H */
