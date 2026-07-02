/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file motor.c
 *
 * @author Yuzhang Wu
 *
 * @brief Motor driver implementation for AT8236 H-bridge with Sign-Magnitude mode
 *
 * @version V1.0 2026-5-8
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "tim.h"

/* Private constants ---------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/

/**
 * @brief Set PWM output with offset from center point
 * @param[in,out] hMotor : Motor handle pointer
 * @param[in]     offset : PWM offset from center (-500 ~ +500)
 * @return None
 * @note    AT8236 Sign-Magnitude mode: center=500, offset controls direction and speed
 **/
static void motor_set_pwm(Motor_Handle_t *hMotor, int32_t offset);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Set PWM output with offset from center point
 * @param[in,out] hMotor : Motor handle pointer
 * @param[in]     offset : PWM offset from center (-500 ~ +500)
 * @return None
 * @note    AT8236 Sign-Magnitude mode: center=500, offset controls direction and speed
 **/
static void motor_set_pwm(Motor_Handle_t *hMotor, int32_t offset)
{
    /** Detect saturation before clamping */
    hMotor->pwmSaturated = (offset >= MOTOR_PWM_MAX_OFFSET ||
                            offset <= -MOTOR_PWM_MAX_OFFSET);

    /* Clamp offset to valid range */
    if (offset > MOTOR_PWM_MAX_OFFSET) {
        offset = MOTOR_PWM_MAX_OFFSET;
    } else if (offset < -MOTOR_PWM_MAX_OFFSET) {
        offset = -MOTOR_PWM_MAX_OFFSET;
    }

    hMotor->pwmOffset = offset;

    /* AT8236 Sign-Magnitude: center point 500, offset controls direction and speed */
    uint32_t compare = (uint32_t)(MOTOR_PWM_CENTER + offset);
    __HAL_TIM_SET_COMPARE(hMotor->htimPwm, hMotor->channel, compare);
}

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
               TIM_HandleTypeDef *htimEnc)
{
    /* Validate input parameters */
    if (hMotor == NULL || htimPwm == NULL || htimEnc == NULL) {
        return -1;
    }

    /* Store hardware configuration */
    hMotor->htimPwm = htimPwm;
    hMotor->channel = channel;

    /* Initialize encoder */
    int ret = encoder_init(&hMotor->encoder, htimEnc);
    if (ret != 0) {
        return ret;
    }

    /* Initialize PID controller with default parameters */
    pid_controller_create(&hMotor->pid,
                          MOTOR_PID_KP, MOTOR_PID_KI, MOTOR_PID_KD,
                          MOTOR_PID_RATE, (float)MOTOR_PWM_MAX_OFFSET);

    /* Initialize runtime state */
    hMotor->targetSpeedRpm = 0.0f;
    hMotor->currentSpeedRpm = 0.0f;
    hMotor->pwmOffset = 0;
    hMotor->pwmSaturated = false;

    /* Set output to stop state */
    motor_set_pwm(hMotor, 0);

    return 0;
}

/**
 * @brief Set target motor speed
 * @param[in,out] hMotor    : Motor handle pointer
 * @param[in]     speedRpm  : Target speed in rpm (motor shaft), clamped to ±MOTOR_SPEED_MAX_RPM
 * @return 0 on success, negative error code on failure
 * @note    Safe to call from task context only (not ISR)
 */
int motor_set_target_speed(Motor_Handle_t *hMotor, float speedRpm)
{
    /* Validate input parameters */
    if (hMotor == NULL) {
        return -1;
    }

    /* Clamp speed to valid range */
    if (speedRpm > MOTOR_SPEED_MAX_RPM) {
        speedRpm = MOTOR_SPEED_MAX_RPM;
    } else if (speedRpm < -MOTOR_SPEED_MAX_RPM) {
        speedRpm = -MOTOR_SPEED_MAX_RPM;
    }

    /**
     * Deadband: if |speedRpm| is below MOTOR_MIN_SPEED_RPM but non-zero,
     * bump it to ±MOTOR_MIN_SPEED_RPM.  Below this threshold the PWM output
     * cannot overcome static friction and the wheel won't turn.
     * Zero stays zero (explicit stop).
     */
    if (speedRpm > 0.0f && speedRpm < MOTOR_MIN_SPEED_RPM) {
        speedRpm = MOTOR_MIN_SPEED_RPM;
    } else if (speedRpm < 0.0f && speedRpm > -MOTOR_MIN_SPEED_RPM) {
        speedRpm = -MOTOR_MIN_SPEED_RPM;
    }

    hMotor->targetSpeedRpm = speedRpm;

    return 0;
}

/**
 * @brief Run motor PID control loop update
 * @param[in,out] hMotor : Motor handle pointer
 * @return 0 on success, negative error code on failure
 * @note    Must be called periodically at ENCODER_SAMPLE_MS interval
 * @note    Safe to call from task context only (not ISR)
 */
int motor_update(Motor_Handle_t *hMotor)
{
    /* Validate input parameters */
    if (hMotor == NULL) {
        return -1;
    }

    /* Step 1: Read current speed from encoder (negate to match motor direction) */
    hMotor->currentSpeedRpm = -encoder_update(&hMotor->encoder);

    /* Step 2: Calculate speed error */
    float error = hMotor->targetSpeedRpm - hMotor->currentSpeedRpm;

    /* Step 3: Run PID calculation (mode=NORMAL, measure=current speed) */
    pid_error_input(&hMotor->pid, error, hMotor->currentSpeedRpm, NORMAL);

    /* Step 4: Get PID output and set PWM */
    int32_t pwmOffset = (int32_t)pid_output(&hMotor->pid);
    motor_set_pwm(hMotor, pwmOffset);

    return 0;
}

/**
 * @brief Emergency stop motor immediately
 * @param[in,out] hMotor : Motor handle pointer
 * @return 0 on success, negative error code on failure
 * @note    Resets PID integrator to prevent windup
 * @note    Safe to call from task context only (not ISR)
 */
int motor_stop(Motor_Handle_t *hMotor)
{
    /* Validate input parameters */
    if (hMotor == NULL) {
        return -1;
    }

    /* Clear target speed */
    hMotor->targetSpeedRpm = 0.0f;

    /* Reset PID state to prevent integral windup */
    hMotor->pid.integral = 0.0f;
    hMotor->pid.recent_error = 0.0f;
    hMotor->pid.last_error = 0.0f;
    hMotor->pid.differential = 0.0f;
    hMotor->pid.last_measure = 0.0f;

    /* Set output to stop state */
    motor_set_pwm(hMotor, 0);

    return 0;
}

/**
 * @brief Get current motor speed
 * @param[in] hMotor : Motor handle pointer
 * @return Current speed in rpm (motor shaft)
 * @note    Safe to call from task context only (not ISR)
 */
float motor_get_speed(const Motor_Handle_t *hMotor)
{
    if (hMotor == NULL) {
        return 0.0f;
    }

    return hMotor->currentSpeedRpm;
}

/**
 * @brief Get target motor speed
 * @param[in] hMotor : Motor handle pointer
 * @return Target speed in rpm (motor shaft)
 * @note    Safe to call from task context only (not ISR)
 */
float motor_get_target_speed(const Motor_Handle_t *hMotor)
{
    if (hMotor == NULL) {
        return 0.0f;
    }

    return hMotor->targetSpeedRpm;
}

/**
 * @brief Set PWM output directly (bypass PID, for debugging)
 * @param[in,out] hMotor    : Motor handle pointer
 * @param[in]     pwmOffset : PWM offset from center (-500 ~ +500)
 * @return 0 on success, negative error code on failure
 * @note    Safe to call from task context only (not ISR)
 */
int motor_set_pwm_direct(Motor_Handle_t *hMotor, int32_t pwmOffset)
{
    /* Validate input parameters */
    if (hMotor == NULL) {
        return -1;
    }

    motor_set_pwm(hMotor, pwmOffset);

    return 0;
}

void motor_reset_pid(Motor_Handle_t *motor)
{
    if (motor == NULL) {
        return;
    }
    pid_reset(&motor->pid);
    motor->pwmOffset = 0;
}

bool motor_is_pwm_saturated(const Motor_Handle_t *motor)
{
    if (motor == NULL) {
        return false;
    }
    return motor->pwmSaturated;
}
