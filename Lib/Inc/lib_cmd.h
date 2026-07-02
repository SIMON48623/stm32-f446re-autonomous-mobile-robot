/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_cmd.h
 *
 * @author Yuzhang Wu
 *
 * @brief Lightweight command parser — terminal / Bluetooth → SupervisorRequest
 *
 * Parses human-readable text commands from UART (terminal or Bluetooth) and
 * translates them into SupervisorRequest_t messages for the SupervisorTask.
 *
 * Supported commands:
 *   explore / exp        → SYS_MODE_EXPLORE
 *   exit / go            → SYS_MODE_GO_EXIT
 *   home / return        → SYS_MODE_RETURN_HOME
 *   stop / idle          → SYS_MODE_IDLE
 *   ready                → SYS_MODE_READY
 *   estop / e            → REQ_TYPE_E_STOP
 *   resume / res         → REQ_TYPE_RESUME
 *   test <1-7>           → set g_maze_test_id + SYS_MODE_READY
 *   status / stat        → print current mode & fault flags
 *
 * @version V1.0 2026-5-26
 *
 *****************************************************************************/

#ifndef LIB_CMD_H
#define LIB_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Command source — which interface sent the command
 */
typedef enum {
    CMD_SOURCE_TERMINAL = 0,    /**< USART2 (ST-Link virtual COM, 9600) */
    CMD_SOURCE_BLUETOOTH       /**< USART1 (Bluetooth module, 115200) */
} CmdSource_t;

/**
 * @brief Parse result
 */
typedef enum {
    CMD_PARSE_OK = 0,           /**< Valid command, request sent to Supervisor */
    CMD_PARSE_UNKNOWN,          /**< Unknown command string */
    CMD_PARSE_EMPTY,            /**< Empty line (whitespace only) */
    CMD_PARSE_ERROR             /**< Internal error */
} CmdParseResult_t;

/**
 * @brief UART line buffer for accumulating received characters
 */
typedef struct {
    char     buf[64];           /**< Line buffer */
    uint8_t  idx;               /**< Current write index */
    bool     complete;          /**< Complete line received (CR/LF seen) */
} CmdLineBuffer_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize a line buffer to empty state
 * @param[in,out] lb : Pointer to line buffer
 */
void cmd_linebuf_init(CmdLineBuffer_t *lb);

/**
 * @brief Feed one character into the line buffer
 * @param[in,out] lb : Pointer to line buffer
 * @param[in]     c  : Received character
 * @return true if a complete line is ready for parsing
 */
bool cmd_linebuf_feed(CmdLineBuffer_t *lb, char c);

/**
 * @brief Parse a complete command line and dispatch to SupervisorTask
 * @param[in] line   : Null-terminated command string
 * @param[in] source : Which interface sent the command
 * @return CmdParseResult_t indicating outcome
 *
 * Called when cmd_linebuf_feed() returns true, or when a full line is
 * available from any other source.
 */
CmdParseResult_t cmd_parse_and_dispatch(const char *line, CmdSource_t source);

#ifdef __cplusplus
}
#endif

#endif /* LIB_CMD_H */
