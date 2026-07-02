/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_cmd.c
 *
 * @author Yuzhang Wu
 *
 * @brief Lightweight command parser implementation
 *
 * @version V1.0 2026-5-26
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "lib_cmd.h"
#include "app_common.h"
#include "stm32f4xx.h"
#include <string.h>
#include <ctype.h>

/* External variables --------------------------------------------------------*/
extern int g_maze_test_id;

/* Private functions ---------------------------------------------------------*/

static RequestSource_t cmd_source_to_request_source(CmdSource_t source)
{
    return (source == CMD_SOURCE_BLUETOOTH) ? REQ_SOURCE_COMM : REQ_SOURCE_UI;
}

static const char *cmd_mode_to_string(SystemMode_t mode)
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

static CmdParseResult_t cmd_send_request(RequestSource_t source,
                                         RequestType_t type,
                                         SystemMode_t targetMode)
{
    SupervisorRequest_t req;

    if (g_supervisorReqQueue == NULL) {
        APP_DEBUG("[CMD] supervisor queue not ready\r\n");
        return CMD_PARSE_ERROR;
    }

    req.source = source;
    req.type = type;
    req.targetMode = targetMode;

    if (__get_IPSR() != 0U) {
        BaseType_t higherPriorityTaskWoken = pdFALSE;

        if (xQueueSendFromISR(g_supervisorReqQueue, &req,
                              &higherPriorityTaskWoken) != pdPASS) {
            return CMD_PARSE_ERROR;
        }
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
        return CMD_PARSE_OK;
    }

    if (xQueueSend(g_supervisorReqQueue, &req, 0) != pdPASS) {
        APP_DEBUG("[CMD] supervisor queue send failed\r\n");
        return CMD_PARSE_ERROR;
    }

    return CMD_PARSE_OK;
}

static void cmd_copy_token_lower(char *dst, size_t dstLen, const char **cursor)
{
    size_t i = 0U;
    const char *p = *cursor;

    while ((*p != '\0') && !isspace((unsigned char)*p)) {
        if (i + 1U < dstLen) {
            dst[i++] = (char)tolower((unsigned char)*p);
        }
        p++;
    }

    dst[i] = '\0';
    *cursor = p;
}

static void cmd_skip_space(const char **cursor)
{
    while ((**cursor != '\0') && isspace((unsigned char)**cursor)) {
        (*cursor)++;
    }
}

/* Exported functions --------------------------------------------------------*/

void cmd_linebuf_init(CmdLineBuffer_t *lb)
{
    if (lb == NULL) {
        return;
    }

    lb->idx = 0U;
    lb->complete = false;
    lb->buf[0] = '\0';
}

bool cmd_linebuf_feed(CmdLineBuffer_t *lb, char c)
{
    if (lb == NULL) {
        return false;
    }

    if ((c == '\r') || (c == '\n')) {
        if (lb->idx > 0U) {
            lb->buf[lb->idx] = '\0';
            lb->complete = true;
            return true;
        }
        return false;
    }

    if ((c == '\b') || ((uint8_t)c == 0x7FU)) {
        if (lb->idx > 0U) {
            lb->idx--;
            lb->buf[lb->idx] = '\0';
        }
        return false;
    }

    if (((uint8_t)c >= 0x20U) && ((uint8_t)c <= 0x7EU)) {
        if (lb->idx < (sizeof(lb->buf) - 1U)) {
            lb->buf[lb->idx++] = c;
            lb->buf[lb->idx] = '\0';
        }
    }

    return false;
}

CmdParseResult_t cmd_parse_and_dispatch(const char *line, CmdSource_t source)
{
    const char *cursor = line;
    RequestSource_t reqSource = cmd_source_to_request_source(source);
    char cmd[16];

    if (line == NULL) {
        return CMD_PARSE_ERROR;
    }

    cmd_skip_space(&cursor);
    if (*cursor == '\0') {
        return CMD_PARSE_EMPTY;
    }

    cmd_copy_token_lower(cmd, sizeof(cmd), &cursor);

    if ((strcmp(cmd, "explore") == 0) || (strcmp(cmd, "exp") == 0)) {
        return cmd_send_request(reqSource, REQ_TYPE_SET_MODE, SYS_MODE_EXPLORE);
    }
    if ((strcmp(cmd, "exit") == 0) || (strcmp(cmd, "go") == 0)) {
        return cmd_send_request(reqSource, REQ_TYPE_SET_MODE, SYS_MODE_GO_EXIT);
    }
    if ((strcmp(cmd, "home") == 0) || (strcmp(cmd, "return") == 0)) {
        return cmd_send_request(reqSource, REQ_TYPE_SET_MODE, SYS_MODE_RETURN_HOME);
    }
    if ((strcmp(cmd, "stop") == 0) || (strcmp(cmd, "idle") == 0)) {
        return cmd_send_request(reqSource, REQ_TYPE_SET_MODE, SYS_MODE_IDLE);
    }
    if (strcmp(cmd, "ready") == 0) {
        return cmd_send_request(reqSource, REQ_TYPE_SET_MODE, SYS_MODE_READY);
    }
    if ((strcmp(cmd, "estop") == 0) || (strcmp(cmd, "e") == 0)) {
        return cmd_send_request(reqSource, REQ_TYPE_E_STOP, SYS_MODE_E_STOP);
    }
    if ((strcmp(cmd, "resume") == 0) || (strcmp(cmd, "res") == 0)) {
        return cmd_send_request(reqSource, REQ_TYPE_RESUME, SYS_MODE_READY);
    }
    if ((strcmp(cmd, "status") == 0) || (strcmp(cmd, "stat") == 0)) {
        APP_DEBUG("[CMD] mode=%s(%d) fault=0x%04lX\r\n",
                  cmd_mode_to_string(g_systemMode),
                  (int)g_systemMode,
                  (unsigned long)g_faultFlags);
        return CMD_PARSE_OK;
    }
    if (strcmp(cmd, "test") == 0) {
        int testId;

        cmd_skip_space(&cursor);
        if ((cursor[0] >= '1') && (cursor[0] <= '7') &&
            ((cursor[1] == '\0') || isspace((unsigned char)cursor[1]))) {
            testId = cursor[0] - '0';
            g_maze_test_id = testId;
            APP_DEBUG("[CMD] maze test %d selected, entering READY\r\n", testId);
            return cmd_send_request(reqSource, REQ_TYPE_SET_MODE, SYS_MODE_READY);
        }

        return CMD_PARSE_ERROR;
    }

    APP_DEBUG("[CMD] unknown command: %s\r\n", cmd);
    return CMD_PARSE_UNKNOWN;
}
