/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_supervisor.h
 *
 * @author Yuzhang Wu
 *
 * @brief SupervisorTask — system state machine arbiter, mode transitions
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef APP_SUPERVISOR_H
#define APP_SUPERVISOR_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize SupervisorTask and create the RTOS task
 * @return 0 on success, negative error code on failure
 */
int app_supervisor_init(void);

/**
 * @brief Configure exit grid coordinates (call before entering EXPLORE)
 * @param[in] gx : Exit grid X
 * @param[in] gy : Exit grid Y
 */
void app_supervisor_set_exit(int gx, int gy);

#ifdef __cplusplus
}
#endif

#endif /* APP_SUPERVISOR_H */
