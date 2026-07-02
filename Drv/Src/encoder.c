/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file encoder.c
 *
 * @author Yuzhang Wu
 *
 * @brief Quadrature encoder implementation for MCS20 motor with 13-line Hall encoder
 *
 * @version V1.0 2026-5-8
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "encoder.h"
#include "tim.h"

/* Private constants ---------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/

/* Private functions ---------------------------------------------------------*/

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize encoder and start timer in encoder mode
 * @param[in,out] hEnc : Encoder handle pointer
 * @param[in]     htim : Timer handle (TIM3 or TIM4)
 * @return 0 on success, negative error code on failure
 * @note    Must be called after MX_TIMx_Init()
 * @note    Safe to call from task context only (not ISR)
 */
int encoder_init(Encoder_Handle_t *hEnc, TIM_HandleTypeDef *htim)
{
    /* Validate input parameters */
    if (hEnc == NULL || htim == NULL) {
        return -1;
    }

    /* Store timer handle */
    hEnc->htim = htim;

    /* Initialize state */
    hEnc->lastCount = 0;
    hEnc->delta = 0;
    hEnc->speedRpm = 0.0f;

    /* Start encoder interface */
    HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);

    return 0;
}

/**
 * @brief Update encoder speed calculation
 * @param[in,out] hEnc : Encoder handle pointer
 * @return Current speed in rpm (motor shaft)
 * @note    Must be called periodically at ENCODER_SAMPLE_MS interval
 * @note    Handles 16-bit counter overflow automatically
 * @note    Safe to call from task context only (not ISR)
 */
float encoder_update(Encoder_Handle_t *hEnc)
{
    /* Validate input parameters */
    if (hEnc == NULL) {
        return 0.0f;
    }

    /* Read current counter value */
    int32_t currentCount = (int32_t)__HAL_TIM_GET_COUNTER(hEnc->htim);

    /* Calculate delta with overflow handling for 16-bit counter */
    int32_t delta = currentCount - hEnc->lastCount;

    if (delta > 32767) {
        /* Counter wrapped around downward */
        delta -= 65536;
    } else if (delta < -32768) {
        /* Counter wrapped around upward */
        delta += 65536;
    }

    /* Store delta and update last count for next calculation */
    hEnc->delta = delta;
    hEnc->lastCount = currentCount;

    /*
     * Speed calculation formula:
     *   rpm = (delta / CPR) * (1000 / sample_ms) * 60
     *       = delta * 60000 / (CPR * sample_ms)
     *
     * Where:
     *   CPR = ENCODER_CPR (1560 counts/rev for 13-line encoder with 30:1 gearbox)
     *   sample_ms = ENCODER_SAMPLE_MS (50ms)
     */
    hEnc->speedRpm = (float)delta * 60000.0f /
                     ((float)ENCODER_CPR * (float)ENCODER_SAMPLE_MS);

    return hEnc->speedRpm;
}

/**
 * @brief Get last calculated speed
 * @param[in] hEnc : Encoder handle pointer
 * @return Current speed in rpm (motor shaft)
 * @note    Returns cached value, does not perform new measurement
 * @note    Safe to call from task context only (not ISR)
 */
float encoder_get_speed(const Encoder_Handle_t *hEnc)
{
    if (hEnc == NULL) {
        return 0.0f;
    }

    return hEnc->speedRpm;
}

/**
 * @brief Get pulse delta from last encoder_update()
 * @param[in] hEnc : Encoder handle pointer
 * @return Pulse delta (positive = forward according to timer wiring)
 * @note    Returns cached value from the most recent encoder_update() call
 * @note    Safe to call from task context only (not ISR)
 */
int32_t encoder_get_delta(const Encoder_Handle_t *hEnc)
{
    if (hEnc == NULL) {
        return 0;
    }

    return hEnc->delta;
}

/**
 * @brief Get raw counter value
 * @param[in] hEnc : Encoder handle pointer
 * @return Current timer counter value
 * @note    Safe to call from task context only (not ISR)
 */
int32_t encoder_get_count(const Encoder_Handle_t *hEnc)
{
    if (hEnc == NULL) {
        return 0;
    }

    return (int32_t)__HAL_TIM_GET_COUNTER(hEnc->htim);
}

/**
 * @brief Reset encoder counter and state
 * @param[in,out] hEnc : Encoder handle pointer
 * @return 0 on success, negative error code on failure
 * @note    Safe to call from task context only (not ISR)
 */
int encoder_reset(Encoder_Handle_t *hEnc)
{
    /* Validate input parameters */
    if (hEnc == NULL) {
        return -1;
    }

    /* Reset hardware counter */
    __HAL_TIM_SET_COUNTER(hEnc->htim, 0);

    /* Reset software state */
    hEnc->lastCount = 0;
    hEnc->delta = 0;
    hEnc->speedRpm = 0.0f;

    return 0;
}
