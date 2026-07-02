/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_odometry.c
 *
 * @author Yuzhang Wu
 *
 * @brief Differential drive odometry — pure math, no HAL dependency
 *
 * @version V1.0 2026-5-10
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "lib_odometry.h"
#include <math.h>

/* Private constants ---------------------------------------------------------*/

/** @brief PI constant */
#ifndef M_PI
#define M_PI  3.14159265358979323846f
#endif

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
                  int32_t cpr)
{
    if (odo == NULL || wheel_diameter <= 0.0f || wheel_base <= 0.0f || cpr <= 0) {
        return -1;
    }

    odo->wheel_diameter = wheel_diameter;
    odo->wheel_base = wheel_base;
    odo->cpr = cpr;

    /* Distance per encoder count = circumference / CPR */
    odo->dist_per_count = (M_PI * wheel_diameter) / (float)cpr;

    /* Default calibration: no correction */
    odo->scale_left  = 1.0f;
    odo->scale_right = 1.0f;

    /* Reset pose */
    odo->x = 0.0f;
    odo->y = 0.0f;
    odo->theta = 0.0f;

    odo->last_dx = 0.0f;
    odo->last_dy = 0.0f;
    odo->last_dtheta = 0.0f;
    odo->last_ds = 0.0f;

    return 0;
}

/**
 * @brief Update odometry with new encoder deltas
 * @param[in,out] odo         : Odometry handle
 * @param[in]     delta_left  : Left wheel encoder delta (counts, positive = forward)
 * @param[in]     delta_right : Right wheel encoder delta (counts, positive = forward)
 * @return None
 * @note    Uses midpoint integration for better accuracy:
 *          1. Compute left/right arc distances
 *          2. Compute linear displacement ds and angular displacement dtheta
 *          3. Update position using midpoint heading
 */
void odometry_update(Odometry_t *odo, int32_t delta_left, int32_t delta_right)
{
    if (odo == NULL) {
        return;
    }

    /* Convert encoder counts to arc distances (with calibration) */
    float ds_left  = (float)delta_left  * odo->dist_per_count * odo->scale_left;
    float ds_right = (float)delta_right * odo->dist_per_count * odo->scale_right;

    /* Differential drive kinematics */
    float ds     = (ds_left + ds_right) * 0.5f;
    float dtheta = (ds_right - ds_left) / odo->wheel_base;

    /* Store deltas for debugging */
    odo->last_ds = ds;
    odo->last_dtheta = dtheta;

    /* Update pose using midpoint integration */
    float theta_mid = odo->theta + dtheta * 0.5f;
    odo->last_dx = ds * cosf(theta_mid);
    odo->last_dy = ds * sinf(theta_mid);

    odo->x     += odo->last_dx;
    odo->y     += odo->last_dy;
    odo->theta += dtheta;

    /* Normalize theta to [-PI, PI] */
    if (odo->theta > M_PI) {
        odo->theta -= 2.0f * M_PI;
    } else if (odo->theta < -M_PI) {
        odo->theta += 2.0f * M_PI;
    }
}

/**
 * @brief Reset odometry pose to origin
 * @param[in,out] odo : Odometry handle
 * @return None
 */
void odometry_reset(Odometry_t *odo)
{
    if (odo == NULL) {
        return;
    }

    odo->x = 0.0f;
    odo->y = 0.0f;
    odo->theta = 0.0f;
    odo->last_dx = 0.0f;
    odo->last_dy = 0.0f;
    odo->last_dtheta = 0.0f;
    odo->last_ds = 0.0f;
}

void odometry_set_calibration(Odometry_t *odo, float scaleL, float scaleR)
{
    if (odo == NULL) {
        return;
    }
    /** Clamp to sane range — avoid catastrophic calibration errors */
    if (scaleL < 0.5f) scaleL = 0.5f;
    if (scaleL > 2.0f) scaleL = 2.0f;
    if (scaleR < 0.5f) scaleR = 0.5f;
    if (scaleR > 2.0f) scaleR = 2.0f;
    odo->scale_left  = scaleL;
    odo->scale_right = scaleR;
}
