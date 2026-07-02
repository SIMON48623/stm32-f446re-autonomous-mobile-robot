/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_wall_follow.c
 *
 * @author Yuzhang Wu
 *
 * @brief Lightweight wall-following controller — pure math, no HAL/RTOS dependency.
 *        Maintains target distance from wall using P controller on LiDAR side
 *        readings. Detects forward danger, wall loss, and open-area conditions.
 *
 * @version V1.0 2026-5-12
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "lib_wall_follow.h"
#include <string.h>
#include <math.h>
#include "lib_vfh.h"

#ifndef WF_DEBUG
#define WF_DEBUG 0
#endif

#if WF_DEBUG
#include <stdio.h>
#define WF_LOG(...) printf(__VA_ARGS__)
#else
#define WF_LOG(...) ((void)0)
#endif

/* Private function prototypes -----------------------------------------------*/

/**
 * @brief Compute minimum distance among a set of LiDAR look angles
 * @param[in] lidarDist  : Array of 360 LiDAR distances (mm)
 * @param[in] lookAngles : Array of LiDAR indices to check
 * @param[in] numAngles  : Number of look angles
 * @param[in] maxValidMm : Treat 0 or values above this as no-return
 * @return Minimum valid distance, or maxValidMm if none valid
 */
static float wall_min_look_dist(const uint16_t *lidarDist,
                                 const int *lookAngles,
                                 int numAngles,
                                 float maxValidMm);

/**
 * @brief Clamp a float to [min, max]
 */
static float clampf(float val, float min, float max);

/**
 * @brief Compute approximate wall-angle error from side-front / side-rear ranges
 */
static bool wall_compute_angle_error(const WallFollow_t *wf,
                                      const uint16_t *lidarDist,
                                      float *angleErrorRad);

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize wall-following controller with default parameters
 */
void wall_follow_init(WallFollow_t *wf, int direction)
{
    if (wf == NULL) {
        return;
    }

    memset(wf, 0, sizeof(WallFollow_t));

    wf->direction        = direction;
    wf->targetDistMm     = WF_TARGET_DIST_MM;
    wf->pGain            = WF_P_GAIN;
    wf->angleGain        = WF_ANGLE_GAIN;
    wf->maxAngleErrorRad = WF_MAX_ANGLE_ERROR_RAD;
    wf->forwardDangerMm  = WF_FORWARD_DANGER_MM;
    wf->forwardHalfAngle = WF_FORWARD_HALF_ANGLE;
    wf->maxSpeedMps      = WF_MAX_SPEED_MPS;
    wf->minSpeedMps      = WF_MIN_SPEED_MPS;
    wf->maxTurnRads      = WF_MAX_TURN_RADS;
    wf->wallLostDistMm   = WF_WALL_LOST_DIST_MM;
    wf->stuckRotateRads  = WF_STUCK_ROTATE_RADS;
    wf->cautiousDistMm   = WF_CAUTIOUS_DIST_MM;
    wf->deadbandMm       = WF_DEADBAND_MM;

    /**
     * Set look angles based on direction.
     *
     * LiDAR index convention: 0=forward, 90=right, 180=backward, 270=left
     *
     * Right-wall following:
     *   distance look: 55°, 70°, 85°, 100°
     *   angle look:    70° (side-front), 110° (side-rear)
     *
     * Left-wall following: symmetric about the forward axis.
     */
    if (direction == WF_DIR_RIGHT) {
        wf->lookAngles[0] = 55;
        wf->lookAngles[1] = 70;
        wf->lookAngles[2] = 85;
        wf->lookAngles[3] = 100;
        wf->angleLookAngles[0] = 70;
        wf->angleLookAngles[1] = 110;
    } else {
        wf->lookAngles[0] = 275;
        wf->lookAngles[1] = 290;
        wf->lookAngles[2] = 305;
        wf->lookAngles[3] = 320;
        wf->angleLookAngles[0] = 290;
        wf->angleLookAngles[1] = 250;
    }
#if WF_DEBUG
    WF_LOG("[WF_INIT] dir=%d look=%d/%d/%d/%d ang=%d/%d\r\n",
           wf->direction,
           wf->lookAngles[0],
            wf->lookAngles[1], 
            wf->lookAngles[2], 
            wf->lookAngles[3],
           wf->angleLookAngles[0], 
           wf->angleLookAngles[1]);
#endif
}

/**
 * @brief Check if forward obstacle is within danger zone
 *
 * Scans lidarDist[forwardHalfAngle .. 360-forwardHalfAngle] union
 * lidarDist[0 .. forwardHalfAngle] for any distance below forwardDangerMm.
 *
 * Values of 0 (no return) are skipped.
 */
bool wall_follow_is_forward_danger(const WallFollow_t *wf,
                                    const uint16_t *lidarDist)
{
    if (wf == NULL || lidarDist == NULL) {
        return false;
    }

    int i;
    int ha = wf->forwardHalfAngle;
    float danger = wf->forwardDangerMm;

    /** Check right side of forward zone: [0, ha] */
    for (i = 0; i <= ha; i++) {
        uint16_t d = lidarDist[i];
        if (d > 0U && (float)d < danger) {
            return true;
        }
    }

    /** Check left side of forward zone: [360-ha, 359] */
    for (i = 360 - ha; i < 360; i++) {
        uint16_t d = lidarDist[i];
        if (d > 0U && (float)d < danger) {
            return true;
        }
    }

    return false;
}

/**
 * @brief Compute (v, ω) for wall following from LiDAR data
 *
 * Algorithm:
 *   1. Measure distance to wall at configured look angles
 *   2. If wall is lost (all look distances > wallLostDistMm):
 *      go straight (ω=0), full speed — open-area recovery
 *   3. Otherwise: ω = -direction * pGain * (wallDist - targetDist)
 *      Clamp ω to [-maxTurnRads, +maxTurnRads]
 *   4. Speed: check forward clearance (0° ±30°):
 *      - If min forward distance < cautiousDistMm → minSpeedMps
 *      - Else → maxSpeedMps
 */
void wall_follow_compute(WallFollow_t *wf, const uint16_t *lidarDist,
                          float *speedMps, float *turnRads)
{
    if (wf == NULL        || 
        lidarDist == NULL || 
        speedMps == NULL  || 
        turnRads == NULL) {
        return;
    }

    /* === Step 1: Measure wall distance === */
    float wallDist = wall_min_look_dist(lidarDist,
                                         wf->lookAngles,
                                         WF_NUM_LOOK_ANGLES,
                                         wf->wallLostDistMm);
    wf->lastWallDistMm = wallDist;
    wf->lastDistErrorMm = 0.0f;
    wf->lastAngleErrorRad = 0.0f;
    wf->lastOmegaDist = 0.0f;
    wf->lastOmegaAngle = 0.0f;
    wf->lastHasAngleError = false;

    /* === Step 2: Wall lost? Go straight === */
    if (wallDist >= wf->wallLostDistMm) {
        *turnRads = 0.0f;
    } else {
        /* === Step 3: Distance + wall-angle control === */
        float distError = wallDist - wf->targetDistMm;
        float omegaDist = 0.0f;
        float omegaAngle = 0.0f;
        float angleErrorRad = 0.0f;
        bool hasAngleError = wall_compute_angle_error(wf, lidarDist, &angleErrorRad);

        wf->lastDistErrorMm = distError;
        wf->lastHasAngleError = hasAngleError;

        /**
         * Deadband only suppresses the distance term. If the robot is parallel
         * error-free in distance but still skewed relative to the wall, the
         * angle term should remain active to bring it back into alignment.
         */
        if (!(distError > -wf->deadbandMm && distError < wf->deadbandMm)) {
            omegaDist = -(float)wf->direction * wf->pGain * distError;
        }

        if (hasAngleError) {
            angleErrorRad = clampf(angleErrorRad,
                                   -wf->maxAngleErrorRad,
                                   wf->maxAngleErrorRad);
            omegaAngle = -(float)wf->direction * wf->angleGain * angleErrorRad;
            wf->lastAngleErrorRad = angleErrorRad;
        }

        wf->lastOmegaDist = omegaDist;
        wf->lastOmegaAngle = omegaAngle;
        *turnRads = clampf(omegaDist + omegaAngle,
                           -wf->maxTurnRads,
                           wf->maxTurnRads);
#if WF_DEBUG
        WF_LOG("[WF] wall=%d err=%d ang=%d od=%d oa=%d w=%d\r\n",
               (int)wallDist,
               (int)distError,
               (int)(angleErrorRad * 100),
               (int)(omegaDist * 100),
               (int)(omegaAngle * 100),
               (int)(*turnRads * 100));
#endif
    }

    /* === Step 4: Speed control based on forward clearance === */

    /** Find minimum forward distance (±halfAngle) */
    float forwardMin = (float)lidarDist[0];
    int i;
    int ha = wf->forwardHalfAngle;
    for (i = 1; i <= ha; i++) {
        uint16_t dR = lidarDist[i];
        if (dR > 0U && (float)dR < forwardMin) {
            forwardMin = (float)dR;
        }
        uint16_t dL = lidarDist[360 - i];
        if (dL > 0U && (float)dL < forwardMin) {
            forwardMin = (float)dL;
        }
    }

    wf->lastForwardMinMm = forwardMin;

    if (forwardMin == 0.0f) {
        /** No valid forward reading — assume clear, go full speed */
        *speedMps = wf->maxSpeedMps;
    } else if (forwardMin < wf->forwardDangerMm) {
        /**
         * Forward danger — caller should have caught this via
         * wall_follow_is_forward_danger() and used VFH instead.
         * If we end up here anyway, use cautious speed.
         */
        *speedMps = wf->minSpeedMps;
    } else if (forwardMin < wf->cautiousDistMm) {
        *speedMps = wf->minSpeedMps;
    } else {
        *speedMps = wf->maxSpeedMps;
    }
}

/**
 * @brief Check if robot is in an L-corner trap
 *
 * When front clearance is limited AND the right wall is far, normal wall-follow
 * will output a strong right turn (to "close distance to the wall") that drives
 * the robot toward the front wall.  Caller should use VFH instead.
 */
bool wall_follow_is_corner_trap(const WallFollow_t *wf,
                                 const uint16_t *lidarDist)
{
    if (wf == NULL || lidarDist == NULL) {
        return false;
    }

    float frontMin = (float)lidarDist[0];
    int i;
    int ha = WF_CORNER_FRONT_HALF_ANGLE;
    for (i = 1; i <= ha; i++) {
        uint16_t dR = lidarDist[i];
        if (dR > 0U && (float)dR < frontMin) frontMin = (float)dR;
        uint16_t dL = lidarDist[360 - i];
        if (dL > 0U && (float)dL < frontMin) frontMin = (float)dL;
    }

    float rightDist = wall_min_look_dist(lidarDist,
                                          wf->lookAngles,
                                          WF_NUM_LOOK_ANGLES,
                                          wf->wallLostDistMm);

    if (frontMin > 0.0f && frontMin < WF_CORNER_FRONT_NEAR_MM &&
        rightDist > WF_CORNER_RIGHT_FAR_MM) {
#if WF_DEBUG
        WF_LOG("[WF_CORNER] TRAP front=%d right=%d\r\n",
               (int)frontMin, (int)rightDist);
#endif
        return true;
    }
    return false;
}

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Compute minimum distance among a set of LiDAR look angles
 */
static float wall_min_look_dist(const uint16_t *lidarDist,
                                 const int *lookAngles,
                                 int numAngles,
                                 float maxValidMm)
{
    float minDist = maxValidMm;
    int i;

    for (i = 0; i < numAngles; i++) {
        uint16_t d = lidarDist[lookAngles[i]];
        if (d > 0U && (float)d < minDist) {
            minDist = (float)d;
        }
    }

    return minDist;
}

/**
 * @brief Estimate wall-angle error from side-front / side-rear ranges
 */
static bool wall_compute_angle_error(const WallFollow_t *wf,
                                      const uint16_t *lidarDist,
                                      float *angleErrorRad)
{
    int frontIdx;
    int rearIdx;
    uint16_t frontRaw;
    uint16_t rearRaw;
    float frontDist;
    float rearDist;
    float frontRad;
    float rearRad;
    float frontX;
    float frontY;
    float rearX;
    float rearY;
    float wallHeadingRad;
    float normHeadingRad;
    float axisErrorRad;

    if (wf == NULL || lidarDist == NULL || angleErrorRad == NULL) {
        return false;
    }

    frontIdx = wf->angleLookAngles[0];
    rearIdx  = wf->angleLookAngles[1];
    frontRaw = lidarDist[frontIdx];
    rearRaw  = lidarDist[rearIdx];
    if (frontRaw == 0U || rearRaw == 0U) {
        return false;
    }

    frontDist = (float)frontRaw;
    rearDist  = (float)rearRaw;
    frontRad  = (float)frontIdx * DEG_TO_RAD;
    rearRad   = (float)rearIdx * DEG_TO_RAD;

    frontX = frontDist * cosf(frontRad);
    frontY = frontDist * sinf(frontRad);
    rearX  = rearDist * cosf(rearRad);
    rearY  = rearDist * sinf(rearRad);

    if (fabsf(frontX - rearX) < 1.0f && fabsf(frontY - rearY) < 1.0f) {
        return false;
    }

    wallHeadingRad = atan2f(frontY - rearY, frontX - rearX);
    if (wallHeadingRad > (float)M_PI) {
        wallHeadingRad -= 2.0f * (float)M_PI;
    } else if (wallHeadingRad < -(float)M_PI) {
        wallHeadingRad += 2.0f * (float)M_PI;
    }

    /**
     * When robot is parallel to wall:
     *   - wallHeading (rear→front vector) ≈ 0° for both left and right wall following
     *   - No need to subtract π; axisError should be 0° when parallel
     */
    normHeadingRad = wallHeadingRad;

    if (normHeadingRad > (float)M_PI) {
        normHeadingRad -= 2.0f * (float)M_PI;
    } else if (normHeadingRad < -(float)M_PI) {
        normHeadingRad += 2.0f * (float)M_PI;
    }

    axisErrorRad = atan2f(sinf(normHeadingRad), cosf(normHeadingRad));
    *angleErrorRad = axisErrorRad;
#if WF_DEBUG
    WF_LOG("[WF_ANG] dir=%d f=%u r=%u wall=%d norm=%d err=%d\r\n",
           wf->direction,
           (unsigned)frontRaw,
           (unsigned)rearRaw,
           (int)(wallHeadingRad * 100),
           (int)(normHeadingRad * 100),
           (int)(axisErrorRad * 100));
#endif
    return true;
}

/**
 * @brief Clamp a float to [min, max]
 */
static float clampf(float val, float min, float max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}
