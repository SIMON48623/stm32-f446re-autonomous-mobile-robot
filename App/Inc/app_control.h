/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_control.h
 *
 * @author Yuzhang Wu
 *
 * @brief ControlTask — motor closed-loop control, PID update, PWM output
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "app_common.h"
/**
 * @brief Initialize ControlTask: motor subsystem init + task creation
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 *
 * Migrates motor subsystem initialization from freertos.c.
 * Creates the ControlTask RTOS task with highest application priority.
 */
int app_control_init(void);

/**
 * @brief Get encoder pulse deltas from both motors
 * @param[out] left_delta  : Left wheel encoder delta (counts since last ControlTask cycle)
 * @param[out] right_delta : Right wheel encoder delta (counts since last ControlTask cycle)
 * @return 0 on success, -1 on invalid parameters
 * @note    Values are from the most recent motor_update() call
 */
int app_control_get_encoder_deltas(int32_t *left_delta, int32_t *right_delta);

/**
 * @brief Get current robot pose estimate from odometry
 * @param[out] pose : Pointer to Pose_t to receive the current estimate
 * @return 0 on success, -1 on invalid parameter
 */
int app_control_get_pose(Pose_t *pose);

/**
 * @brief Set current robot pose estimate directly
 * @param[in] x_m     : X position in meters
 * @param[in] y_m     : Y position in meters
 * @param[in] theta_r : Heading in radians, CCW from +X
 * @return None
 * @note  Used to initialize the maze start pose in a known field frame.
 */
void app_control_set_pose(float x_m, float y_m, float theta_r);

/**
 * @brief Set fixed wheel RPM targets for closed-loop testing
 * @param[in] leftRpm  : Left wheel target speed (rpm)
 * @param[in] rightRpm : Right wheel target speed (rpm)
 * @return None
 * @note  Converts RPM to m/s, heading controller maintains straight line.
 */
void app_control_set_test_target(float leftRpm, float rightRpm);

/**
 * @brief Set linear velocity target with heading hold (straight-line test)
 * @param[in] linearVelMps : Target linear velocity in m/s
 * @return None
 * @note  Sets angularVel=0 and locks heading to current fused theta.
 *        Heading controller will maintain the robot's current heading.
 */
void app_control_set_velocity(float linearVelMps);

/**
 * @brief Set (v, ω) velocity command from planning layer (VFH / path tracker)
 * @param[in] linearVel  : Linear velocity command (m/s)
 * @param[in] angularVel : Angular velocity command (rad/s, CCW positive)
 * @return None
 * @note    Disables heading hold — caller owns steering authority.
 *          Use app_control_set_velocity() or app_control_set_test_target()
 *          to re-enable heading hold for straight-line operation.
 */
void app_control_set_velocity_command(float linearVel, float angularVel);

/**
 * @brief Set (v, ω) velocity command while keeping heading hold state unchanged
 * @param[in] linearVel  : Linear velocity command (m/s)
 * @param[in] angularVel : Angular velocity command (rad/s, CCW positive)
 * @return None
 * @note    Unlike app_control_set_velocity_command(), this does NOT change
 *          g_headingHoldEnabled. Used by test routines that manage heading
 *          hold state explicitly.
 */
void app_control_set_velocity_hold(float linearVel, float angularVel);

/**
 * @brief Get current fused heading angle (IMU + odometry complementary filter)
 * @return Fused theta in radians, range [-π, π]
 */
float app_control_get_fused_heading(void);

/**
 * @brief Disable heading hold controller (for external turn control)
 * @return None
 * @note    Call before using app_control_set_velocity_hold() for in-place turns.
 *          Re-enable via app_control_set_velocity() which implicitly re-locks heading.
 */
void app_control_disable_heading_hold(void);

/**
 * @brief Re-enable heading hold without changing velocity targets
 * @return None
 * @note    Locks heading to current fused theta. Use when returning from
 *          VFH/reactive steering to heading-hold baseline.
 *          Does not modify g_controlTarget.linearVel or .angularVel.
 */
void app_control_enable_heading_hold(void);

/**
 * @brief Reset both motor PID controllers (call on state transitions)
 * @return None
 */
void app_control_reset_motor_pid(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_CONTROL_H */
