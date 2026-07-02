#ifndef __LIB_PID_H
#define __LIB_PID_H
/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  PID controller base Configuration Structure definition
 */

#define NORMAL 0
#define ANGLE 1

#define ANGLE_LOOP 8191.0f      // 完整的环绕周期 (2^13 - 1 附近，或者 2^13)
#define INTEGRAL_LIMIT 20000.0f // 积分项的最大限制

typedef struct {
  float kp;
  float ki;
  float kd;
  int32_t rate;
  float output_max;
  float recent_error;
  float last_error;
  float integral;
  float integral_max;
  float differential;
  float output;
  float measure;
  float last_measure;
  uint8_t mode;
} pid_controller;

/* Control functions  ************************************************/
void pid_controller_create(pid_controller *pid_controller_ptr, float kp,
                           float ki, float kd, int32_t rate, float output_max);
void pid_error_input(pid_controller *pid_controller_ptr, float error,
                     float measure, uint8_t mode);
void pid_calculate(pid_controller *pid_controller_ptr);
float pid_output(pid_controller *pid_controller_ptr);
void pid_reset(pid_controller *pid_controller_ptr);

#ifdef __cplusplus
}
#endif

#endif