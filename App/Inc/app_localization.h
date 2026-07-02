/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_localization.h
 *
 * @author Yuzhang Wu
 *
 * @brief LocalizationMappingTask — odometry, pose estimation, map update
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef APP_LOCALIZATION_H
#define APP_LOCALIZATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_common.h"

/**
 * @brief Initialize LocalizationMappingTask and create the RTOS task
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
int app_localization_init(void);

/**
 * @brief Get the current robot pose estimate
 * @param[out] pose : Pointer to Pose_t to receive the current estimate
 * @return 0 on success, -1 on invalid parameter
 */
int app_localization_get_pose(Pose_t *pose);

#ifdef __cplusplus
}
#endif

#endif /* APP_LOCALIZATION_H */
