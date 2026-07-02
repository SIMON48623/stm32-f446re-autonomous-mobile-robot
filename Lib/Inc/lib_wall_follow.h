/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_wall_follow.h
 *
 * @author Yuzhang Wu
 *
 * @brief Lightweight wall-following controller for maze navigation.
 *        Uses LiDAR side-distance readings with a P controller to maintain
 *        a target distance from the right (or left) wall.
 *        Designed for STM32F446RE: ~200 bytes RAM, trivial CPU.
 *
 * @version V1.0 2026-5-12
 *
 *****************************************************************************/

#ifndef LIB_WALL_FOLLOW_H
#define LIB_WALL_FOLLOW_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/

/** @brief Wall following direction */
#define WF_DIR_RIGHT            1
#define WF_DIR_LEFT            -1

#define DEG_TO_RAD 0.017453292519943295f
/** @brief Number of wall-distance look angles */
#define WF_NUM_LOOK_ANGLES      4

/** @brief Number of wall-angle estimation look angles */
#define WF_NUM_ANGLE_LOOK_ANGLES 2

/** @brief Default target distance to wall (mm, corrected scale = physical + offset) */
#define WF_TARGET_DIST_MM       700.0f

/** @brief P controller gain: ω = -gain * (wallDist - targetDist) (rad/s per mm) */
#define WF_P_GAIN               0.008f

/** @brief Wall-angle gain: ω += gain * wallAngleErrorRad */
#define WF_ANGLE_GAIN           0.6f

/** @brief Maximum wall-angle error contribution before gain (rad) */
#define WF_MAX_ANGLE_ERROR_RAD  0.35f

/** @brief Deadband (±mm) — no steering correction when error is within this */
#define WF_DEADBAND_MM          25.0f

/** @brief Forward obstacle danger threshold (mm) — triggers VFH fallback */
#define WF_FORWARD_DANGER_MM    900.0f

/** @brief Forward danger zone half-angle (degrees, checked ±this from 0°) */
#define WF_FORWARD_HALF_ANGLE   12

/** @brief Maximum linear speed during wall following (m/s) */
#define WF_MAX_SPEED_MPS        0.07f

/** @brief Minimum linear speed when cautious (m/s) */
#define WF_MIN_SPEED_MPS        0.03f

/** @brief Maximum angular velocity during wall following (rad/s) */
#define WF_MAX_TURN_RADS        0.3f

/** @brief Wall considered "lost" when all look distances exceed this (mm) */
#define WF_WALL_LOST_DIST_MM    1200.0f

/** @brief Wall search turn rate when wall is lost (rad/s) */
#define WF_WALL_SEARCH_RADS     0.3f

/** @brief In-place rotation speed when stuck (rad/s, CCW positive) */
#define WF_STUCK_ROTATE_RADS    1.5f

/** @brief Speed reduction distance: when forward clearance < this, use minSpeed */
#define WF_CAUTIOUS_DIST_MM     1150.0f

/** @brief Corner trap: front distance below this triggers corner concern (mm) */
#define WF_CORNER_FRONT_NEAR_MM  1200.0f

/** @brief Corner trap: right wall distance above this means "don't chase it" (mm) */
#define WF_CORNER_RIGHT_FAR_MM   900.0f

/** @brief Corner trap: half-angle for front zone scan (degrees) */
#define WF_CORNER_FRONT_HALF_ANGLE 15

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Wall-following controller handle
 */
typedef struct {
    /* Configuration */
    int     direction;                              /**< +1=right wall, -1=left wall */
    float   targetDistMm;                           /**< Target distance to wall (mm) */
    float   pGain;                                  /**< P controller gain */
    float   angleGain;                              /**< Wall-angle error gain */
    float   maxAngleErrorRad;                       /**< Clamp for wall-angle error */
    float   forwardDangerMm;                        /**< Forward danger threshold (mm) */
    int     forwardHalfAngle;                       /**< Forward danger half-angle (deg) */
    float   maxSpeedMps;                            /**< Max linear speed (m/s) */
    float   minSpeedMps;                            /**< Min linear speed (m/s) */
    float   maxTurnRads;                            /**< Max angular velocity (rad/s) */
    float   wallLostDistMm;                         /**< Wall lost threshold (mm) */
    float   stuckRotateRads;                        /**< Stuck rotation speed (rad/s) */
    float   cautiousDistMm;                         /**< Speed reduction threshold (mm) */
    float   deadbandMm;                             /**< Deadband for P controller (±mm) */
    int     lookAngles[WF_NUM_LOOK_ANGLES];         /**< LiDAR indices for wall-distance sensing */
    int     angleLookAngles[WF_NUM_ANGLE_LOOK_ANGLES]; /**< Side-front/side-rear indices for wall-angle estimation */

    /* Debug observability */
    float   lastWallDistMm;
    float   lastForwardMinMm;
    float   lastDistErrorMm;
    float   lastAngleErrorRad;
    float   lastOmegaDist;
    float   lastOmegaAngle;
    bool    lastHasAngleError;
} WallFollow_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize wall-following controller with default parameters
 * @param[in,out] wf        : Wall-following handle
 * @param[in]     direction : WF_DIR_RIGHT or WF_DIR_LEFT
 * @return None
 */
void wall_follow_init(WallFollow_t *wf, int direction);

/**
 * @brief Check if forward obstacle is within danger zone
 * @param[in] wf        : Wall-following handle (for danger threshold/angle)
 * @param[in] lidarDist : Array of 360 LiDAR distances (mm)
 * @return true if a forward obstacle is within danger distance
 */
bool wall_follow_is_forward_danger(const WallFollow_t *wf,
                                    const uint16_t *lidarDist);

/**
 * @brief Compute (v, ω) for wall following from LiDAR data
 * @param[in]  wf        : Wall-following handle
 * @param[in]  lidarDist : Array of 360 LiDAR distances (mm)
 * @param[out] speedMps  : Recommended linear velocity (m/s)
 * @param[out] turnRads  : Recommended angular velocity (rad/s)
 * @return None
 *
 * @note  P controller: ω = -direction * pGain * (wallDist - targetDist)
 *        Speed is reduced when forward clearance is limited.
 *        When wall is lost (all look distances > wallLostDistMm),
 *        outputs ω=0 (go straight) until wall reappears.
 */
void wall_follow_compute(WallFollow_t *wf, const uint16_t *lidarDist,
                          float *speedMps, float *turnRads);

/**
 * @brief Check if robot is in an L-corner trap where wall-follow would steer
 *        toward the front wall instead of away from it.
 *
 * Condition: front clearance < WF_CORNER_FRONT_NEAR_MM AND
 *             right wall distance > WF_CORNER_RIGHT_FAR_MM
 *
 * In this situation normal wall-follow sees a "far right wall" and outputs a
 * strong turn toward it, but a front wall makes that dangerous.  The caller
 * should use VFH or cautious mode instead.
 *
 * @param[in] wf        : Wall-following handle (for look angles and thresholds)
 * @param[in] lidarDist : Array of 360 LiDAR distances (mm, raw)
 * @return true if corner trap detected
 */
bool wall_follow_is_corner_trap(const WallFollow_t *wf,
                                 const uint16_t *lidarDist);

#ifdef __cplusplus
}
#endif

#endif /* LIB_WALL_FOLLOW_H */
