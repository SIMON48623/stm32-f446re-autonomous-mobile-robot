/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app.h
 *
 * @author Yuzhang Wu
 *
 * @brief Application layer unified entry point
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the entire application layer
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 *
 * Creates RTOS communication primitives (queues, event groups) and calls
 * each submodule's init function to create their tasks.
 * Must be called from MX_FREERTOS_Init context (before scheduler start).
 */
int app_init(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_H */
