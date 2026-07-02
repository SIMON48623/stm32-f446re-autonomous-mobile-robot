/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file motor.h
 *
 * @author Yuzhang Wu
 *
 * @brief Motor driver interface for AT8236 H-bridge with Sign-Magnitude mode
 *
 * @version V1.0 2026-5-8
 *
 *****************************************************************************/

#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "encoder.h"
#include "lib_pid.h"

/* Exported constants --------------------------------------------------------*/
/** @brief PWM center point (50% duty cycle = motor stop) */
#define MOTOR_PWM_CENTER        500

/** @brief Maximum PWM offset from center (0 ~ 500) */
#define MOTOR_PWM_MAX_OFFSET    500

/** @brief PWM period (TIM8 ARR + 1) */
#define MOTOR_PWM_PERIOD        1000

/** @brief Default PID proportional gain */
#define MOTOR_PID_KP            10.0f

/** @brief Default PID integral gain */
#define MOTOR_PID_KI            5.0f

/** @brief Default PID derivative gain */
#define MOTOR_PID_KD            0.0f

/** @brief PID update rate (Hz), matches ControlTask period (10ms) */
#define MOTOR_PID_RATE          (1000 / 10)

/** @brief Maximum target speed limit (rpm, motor shaft) */
#define MOTOR_SPEED_MAX_RPM     300.0f

/** @brief Minimum effective speed (rpm) — below this wheels can't overcome friction */
#define MOTOR_MIN_SPEED_RPM     3.0f

/* Exported types ------------------------------------------------------------*/
/**
 * @brief Motor handle structure
 * @note  Contains hardware configuration, encoder, PID controller and state
 */
typedef struct {
    /* Hardware configuration */
    TIM_HandleTypeDef *htimPwm;         /* PWM timer handle (TIM8) */
    uint32_t           channel;         /* PWM channel (TIM_CHANNEL_1 or TIM_CHANNEL_2) */

    /* Encoder instance */
    Encoder_Handle_t   encoder;

    /* PID controller instance */
    pid_controller     pid;

    /* Runtime state */
    float              targetSpeedRpm;  /* Target speed (rpm) */
    float              currentSpeedRpm; /* Current speed (rpm) */
    int32_t            pwmOffset;       /* PWM offset from center (-500 ~ +500) */
    bool               pwmSaturated;    /**< True if PID output hit ±max this cycle */
} Motor_Handle_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize motor driver
 * @param[in,out] hMotor    : Motor handle pointer
 * @param[in]     htimPwm   : PWM timer handle (TIM8)
 * @param[in]     channel   : PWM channel (TIM_CHANNEL_1 or TIM_CHANNEL_2)
 * @param[in]     htimEnc   : Encoder timer handle (TIM3 or TIM4)
 * @return 0 on success, negative error code on failure
 * @note    Must be called after MX_TIM8_Init() and MX_TIMx_Init()
 * @note    Safe to call from task context only (not ISR)
 */
int motor_init(Motor_Handle_t *hMotor,
               TIM_HandleTypeDef *htimPwm, uint32_t channel,
               TIM_HandleTypeDef *htimEnc);

/**
 * @brief Set target motor speed
 * @param[in,out] hMotor    : Motor handle pointer
 * @param[in]     speedRpm  : Target speed in rpm (motor shaft), clamped to ±MOTOR_SPEED_MAX_RPM
 * @return 0 on success, negative error code on failure
 * @note    Safe to call from task context only (not ISR)
 */
int motor_set_target_speed(Motor_Handle_t *hMotor, float speedRpm);

/**
 * @brief Run motor PID control loop update
 * @param[in,out] hMotor : Motor handle pointer
 * @return 0 on success, negative error code on failure
 * @note    Must be called periodically at ENCODER_SAMPLE_MS interval
 * @note    Safe to call from task context only (not ISR)
 */
int motor_update(Motor_Handle_t *hMotor);

/**
 * @brief Emergency stop motor immediately
 * @param[in,out] hMotor : Motor handle pointer
 * @return 0 on success, negative error code on failure
 * @note    Resets PID integrator to prevent windup
 * @note    Safe to call from task context only (not ISR)
 */
int motor_stop(Motor_Handle_t *hMotor);

/**
 * @brief Get current motor speed
 * @param[in] hMotor : Motor handle pointer
 * @return Current speed in rpm (motor shaft)
 * @note    Safe to call from task context only (not ISR)
 */
float motor_get_speed(const Motor_Handle_t *hMotor);

/**
 * @brief Get target motor speed
 * @param[in] hMotor : Motor handle pointer
 * @return Target speed in rpm (motor shaft)
 * @note    Safe to call from task context only (not ISR)
 */
float motor_get_target_speed(const Motor_Handle_t *hMotor);

/**
 * @brief Set PWM output directly (bypass PID, for debugging)
 * @param[in,out] hMotor    : Motor handle pointer
 * @param[in]     pwmOffset : PWM offset from center (-500 ~ +500)
 * @return 0 on success, negative error code on failure
 * @note    Safe to call from task context only (not ISR)
 */
int motor_set_pwm_direct(Motor_Handle_t *hMotor, int32_t pwmOffset);

/**
 * @brief Reset motor PID state (clear accumulated output and error history)
 * @param[in,out] motor : Motor handle
 */
void motor_reset_pid(Motor_Handle_t *motor);

/**
 * @brief Check if motor PWM saturated this cycle
 * @param[in] motor : Motor handle
 * @return true if PWM output reached ±max this update cycle
 */
bool motor_is_pwm_saturated(const Motor_Handle_t *motor);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
