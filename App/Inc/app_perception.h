/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_perception.h
 *
 * @author Yuzhang Wu
 *
 * @brief PerceptionTask — LiDAR frame handling, encoder data, sensor snapshot
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef APP_PERCEPTION_H
#define APP_PERCEPTION_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "app_common.h"

/**
 * @brief Initialize PerceptionTask and create the RTOS task
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
int app_perception_init(void);

/**
 * @brief Get the latest perception snapshot (latest-value pattern)
 * @param[out] snap : Pointer to PerceptionSnapshot_t to receive the copy
 * @return 0 on success, -1 on NULL parameter
 * @note    Non-blocking, returns immediately with a copy of the latest snapshot.
 *          Safe to call from any task context (no mutex — single-writer pattern).
 */
int app_perception_get_snapshot(PerceptionSnapshot_t *snap);

#ifdef __cplusplus
}
#endif

#endif /* APP_PERCEPTION_H */
