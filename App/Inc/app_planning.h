/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_planning.h
 *
 * @author Yuzhang Wu
 *
 * @brief PlanningTask V4 -- discrete stop-scan-move segment navigation for the
 *        fixed maze. Global layer retains OGM, A*, Frontier.
 *
 * @version V4.0 2026-5-26
 *
 *****************************************************************************/

#ifndef APP_PLANNING_H
#define APP_PLANNING_H

#include "lib_map.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── Planning events (PlanningTask → Supervisor via queue) ────────────── */

typedef enum {
    PLAN_EVT_NONE = 0,
    PLAN_EVT_EXPLORE_DONE,
    PLAN_EVT_GOAL_REACHED
} PlanningEvent_t;

/**
 * @brief Initialize PlanningTask and create the RTOS task
 * @return 0 on success, negative error code on failure
 */
int app_planning_init(void);

/**
 * @brief Get read-only pointer to the PlanningTask's OGM instance
 * @return Pointer to the internal Map_t (valid after app_planning_init)
 */
const Map_t *app_planning_get_map(void);

/**
 * @brief Set navigation goal (grid coordinates)
 * @param[in] gx : Goal grid X
 * @param[in] gy : Goal grid Y
 */
void app_planning_set_goal(int gx, int gy);

/**
 * @brief Notify Planner that PWM saturation was detected by ControlTask
 */
void app_planning_notify_pwm_saturated(void);

/**
 * @brief Notify Planner that ControlTask detected a motor stall
 */
void app_planning_notify_stall(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_PLANNING_H */
