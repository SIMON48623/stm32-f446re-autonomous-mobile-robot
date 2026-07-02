#include "lib_pid.h"
#include "main.h"
#include "math.h"
#include <stdbool.h>

/**
******************************************************************************
* @file    lib_pid.c
* @author Yuzhang Wu
* @brief   PID_PRO
*
******************************************************************************
* @attention
*
* All rights reserved.
* *****************************************************************************
*/

void pid_controller_create(pid_controller *pid_controller_ptr, float kp,
                           float ki, float kd, int32_t rate, float output_max) {
  pid_controller_ptr->kp = kp;
  pid_controller_ptr->ki = ki;
  pid_controller_ptr->kd = kd;
  if (rate == 0) {
    rate = 1;
  }
  pid_controller_ptr->rate = rate;
  pid_controller_ptr->output_max = output_max;
  pid_controller_ptr->recent_error = 0;
  pid_controller_ptr->last_error = 0;
  pid_controller_ptr->integral = 0;
  pid_controller_ptr->differential = 0;
  pid_controller_ptr->output = 0;
}

/**
 * @brief This function input the error to the pid controller.
 */
void pid_error_input(pid_controller *pid_controller_ptr, float error,
                     float measure, uint8_t mode) {
  pid_controller_ptr->recent_error = error;
  pid_controller_ptr->measure = measure;
  pid_controller_ptr->mode = mode;
  pid_calculate(pid_controller_ptr);
}

/**
 * @brief This function calculate the result after error input.
 */
void pid_calculate(pid_controller *pid_controller_ptr) {
  // D 项计算：微分作用于测量值 (DoM)
  pid_controller_ptr->differential =
      pid_controller_ptr->measure - pid_controller_ptr->last_measure;

  if (pid_controller_ptr->mode) // 角度环 (处理周期性测量值)
  {
    // 积分衰减：当误差变化超过半个周期时（通常是环绕导致），衰减积分项。
    if (fabs(pid_controller_ptr->recent_error -
             pid_controller_ptr->last_error) > ANGLE_LOOP / 2)
      pid_controller_ptr->integral *= 0.01f;

    // 微分项环绕修正：如果测量值变化量超过半周期，进行周期修正。
    pid_controller_ptr->differential =
        (pid_controller_ptr->differential >= ANGLE_LOOP / 2)
            ? (pid_controller_ptr->differential - ANGLE_LOOP)
        : (pid_controller_ptr->differential <= -ANGLE_LOOP / 2)
            ? (pid_controller_ptr->differential + ANGLE_LOOP)
            : (pid_controller_ptr->differential);
  }

  // 累加积分项 (条件积分 anti-windup)
  // 仅当输出未饱和时才累积积分，防止积分器在 PWM 上限时持续增长
  float raw_output =
      pid_controller_ptr->kp * pid_controller_ptr->recent_error +
      (pid_controller_ptr->ki * (pid_controller_ptr->integral +
                                  pid_controller_ptr->recent_error)) /
          pid_controller_ptr->rate +
      (pid_controller_ptr->kd * pid_controller_ptr->differential) *
          pid_controller_ptr->rate;

  bool saturated = (raw_output > pid_controller_ptr->output_max ||
                    raw_output < -pid_controller_ptr->output_max);

  if (!saturated) {
      pid_controller_ptr->integral += pid_controller_ptr->recent_error;
  }
  /* else: output saturated — freeze integrator (anti-windup) */

  // 积分限幅
  pid_controller_ptr->integral =
      (pid_controller_ptr->integral >= INTEGRAL_LIMIT) ? INTEGRAL_LIMIT
      : (pid_controller_ptr->integral <= -INTEGRAL_LIMIT)
          ? -INTEGRAL_LIMIT
          : pid_controller_ptr->integral;

  // 更新上次误差
  pid_controller_ptr->last_error = pid_controller_ptr->recent_error;

  // PID 输出计算 (离散形式)
  pid_controller_ptr->output = raw_output;

  // 输出限幅
  if (pid_controller_ptr->output > pid_controller_ptr->output_max)
    pid_controller_ptr->output = pid_controller_ptr->output_max;
  else if (pid_controller_ptr->output < -pid_controller_ptr->output_max)
    pid_controller_ptr->output = -pid_controller_ptr->output_max;

  // 更新上次测量值 (用于下一轮的 D 项计算)
  pid_controller_ptr->last_measure = pid_controller_ptr->measure;
}

/**
 * @brief This function output the result.
 */
float pid_output(pid_controller *pid_controller_ptr) {
  return pid_controller_ptr->output;
}

void pid_reset(pid_controller *pid_controller_ptr) {
  pid_controller_ptr->recent_error = 0;
  pid_controller_ptr->last_error = 0;
  pid_controller_ptr->integral = 0;
  pid_controller_ptr->differential = 0;
  pid_controller_ptr->output = 0;
  pid_controller_ptr->measure = 0;
  pid_controller_ptr->last_measure = 0;
}
