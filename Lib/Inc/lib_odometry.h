/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_odometry.h
 *
 * @author Yuzhang Wu
 *
 * @brief Differential drive odometry — pure math, no HAL dependency
 *
 * @version V1.0 2026-5-10
 *
 *****************************************************************************/

#ifndef LIB_ODOMETRY_H
#define LIB_ODOMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Odometry state and configuration
 */
typedef struct {
    /* Configuration (set once at init) */
    float wheel_diameter;   /**< Wheel diameter in meters */
    float wheel_base;       /**< Distance between wheel centers in meters */
    int32_t cpr;            /**< Encoder counts per wheel revolution */

    /* Derived constants (computed at init) */
    float dist_per_count;   /**< Distance per encoder count (m) */

    /* Calibration scale factors (1.0 = nominal, set after calibration) */
    float scale_left;       /**< Left wheel scale factor (counts × scale = corrected) */
    float scale_right;      /**< Right wheel scale factor */

    /* Accumulated pose */
    float x;                /**< X position in meters */
    float y;                /**< Y position in meters */
    float theta;            /**< Heading in radians */

    /* Last delta (for debugging / logging) */
    float last_dx;          /**< Last X displacement (m) */
    float last_dy;          /**< Last Y displacement (m) */
    float last_dtheta;      /**< Last heading change (rad) */
    float last_ds;          /**< Last linear displacement (m) */
} Odometry_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize odometry with robot parameters
 * @param[in,out] odo           : Odometry handle
 * @param[in]     wheel_diameter : Wheel diameter in meters
 * @param[in]     wheel_base     : Wheel base (center-to-center) in meters
 * @param[in]     cpr            : Encoder counts per wheel revolution
 * @return 0 on success, -1 on invalid parameters
 */
int odometry_init(Odometry_t *odo, float wheel_diameter, float wheel_base,
                  int32_t cpr);

/**
 * @brief Update odometry with new encoder deltas
 * @param[in,out] odo         : Odometry handle
 * @param[in]     delta_left  : Left wheel encoder delta (counts, positive = forward)
 * @param[in]     delta_right : Right wheel encoder delta (counts, positive = forward)
 * @return None
 * @note    Call this at a fixed period (e.g. 50ms or 100ms)
 * @note    Uses midpoint integration for better accuracy
 */
void odometry_update(Odometry_t *odo, int32_t delta_left, int32_t delta_right);

/**
 * @brief Reset odometry pose to origin
 * @param[in,out] odo : Odometry handle
 * @return None
 */
void odometry_reset(Odometry_t *odo);

/**
 * @brief Set left/right wheel calibration scale factors
 * @param[in,out] odo : Odometry handle
 * @param[in] scaleL  : Left wheel scale (default 1.0)
 * @param[in] scaleR  : Right wheel scale (default 1.0)
 * @return None
 * @note  scale > 1.0 = wheel covers more distance per count than nominal.
 *        Calibration: run straight N meters, compare left/right pulse totals,
 *        set scaleL/scaleR = (expected_pulses / actual_pulses).
 */
void odometry_set_calibration(Odometry_t *odo, float scaleL, float scaleR);

#ifdef __cplusplus
}
#endif

#endif /* LIB_ODOMETRY_H */
