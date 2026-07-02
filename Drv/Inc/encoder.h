/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file encoder.h
 *
 * @author Yuzhang Wu
 *
 * @brief Quadrature encoder interface for MCS20 motor with 13-line Hall encoder
 *
 * @version V1.0 2026-5-8
 *
 *****************************************************************************/

#ifndef __ENCODER_H
#define __ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include "main.h"

/* Exported constants --------------------------------------------------------*/
/** @brief Encoder lines per motor revolution (before gearbox) */
#define ENCODER_LINES           13

/** @brief Gearbox reduction ratio */
#define ENCODER_GEAR_RATIO      30

/** @brief Pulses per revolution at motor shaft (after gearbox, before quadrature) */
#define ENCODER_PPR             (ENCODER_LINES * ENCODER_GEAR_RATIO)

/** @brief Counts per revolution at motor shaft (TI12 mode, 4x quadrature) */
#define ENCODER_CPR             (ENCODER_PPR * 4)

/** @brief Speed sampling period in milliseconds (must match APP_CONTROL_PERIOD_MS) */
#define ENCODER_SAMPLE_MS       10

/* Exported types ------------------------------------------------------------*/
/**
 * @brief Encoder handle structure
 * @note  Contains timer handle and runtime state for one encoder instance
 */
typedef struct {
    TIM_HandleTypeDef *htim;            /* Timer handle (TIM3 or TIM4) */
    int32_t            lastCount;       /* Previous counter value for delta calculation */
    int32_t            delta;           /* Pulse delta since last encoder_update() */
    float              speedRpm;        /* Current speed in rpm (motor shaft) */
    int8_t             invert;          /* 0 = normal, 1 = invert delta sign */
} Encoder_Handle_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize encoder and start timer in encoder mode
 * @param[in,out] hEnc : Encoder handle pointer
 * @param[in]     htim : Timer handle (TIM3 or TIM4)
 * @return 0 on success, negative error code on failure
 * @note    Must be called after MX_TIMx_Init()
 * @note    Safe to call from task context only (not ISR)
 */
int encoder_init(Encoder_Handle_t *hEnc, TIM_HandleTypeDef *htim);

/**
 * @brief Update encoder speed calculation
 * @param[in,out] hEnc : Encoder handle pointer
 * @return Current speed in rpm (motor shaft)
 * @note    Must be called periodically at ENCODER_SAMPLE_MS interval
 * @note    Handles 16-bit counter overflow automatically
 * @note    Safe to call from task context only (not ISR)
 */
float encoder_update(Encoder_Handle_t *hEnc);

/**
 * @brief Get last calculated speed
 * @param[in] hEnc : Encoder handle pointer
 * @return Current speed in rpm (motor shaft)
 * @note    Returns cached value, does not perform new measurement
 * @note    Safe to call from task context only (not ISR)
 */
float encoder_get_speed(const Encoder_Handle_t *hEnc);

/**
 * @brief Get pulse delta from last encoder_update()
 * @param[in] hEnc : Encoder handle pointer
 * @return Pulse delta (positive = forward according to timer wiring)
 * @note    Returns cached value from the most recent encoder_update() call
 * @note    Safe to call from task context only (not ISR)
 */
int32_t encoder_get_delta(const Encoder_Handle_t *hEnc);

/**
 * @brief Get raw counter value
 * @param[in] hEnc : Encoder handle pointer
 * @return Current timer counter value
 * @note    Safe to call from task context only (not ISR)
 */
int32_t encoder_get_count(const Encoder_Handle_t *hEnc);

/**
 * @brief Reset encoder counter and state
 * @param[in,out] hEnc : Encoder handle pointer
 * @return 0 on success, negative error code on failure
 * @note    Safe to call from task context only (not ISR)
 */
int encoder_reset(Encoder_Handle_t *hEnc);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H */
