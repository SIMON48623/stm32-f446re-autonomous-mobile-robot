/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_vfh.c
 *
 * @author Yuzhang Wu
 *
 * @brief Lightweight VFH implementation — pure math, no HAL/RTOS dependency.
 *        Converts one LiDAR scan frame (360 distances) into (v, ω) in ~200 lines.
 *
 * @version V1.0 2026-5-12
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "lib_vfh.h"
#include <string.h>

/* Private constants ---------------------------------------------------------*/

/** @brief PI constant */
#ifndef M_PI
#define M_PI                3.14159265358979f
#endif

/** @brief Radians-to-degrees conversion */
#define RAD_TO_DEG          57.29577951308232f

/** @brief Degrees-to-radians conversion */
#define DEG_TO_RAD          0.017453292519943295f

/** @brief Maximum valid LiDAR distance (mm) — treat above as no-return */
#define LIDAR_MAX_VALID_MM  8000U

/* Private function prototypes -----------------------------------------------*/

/**
 * @brief Find the longest contiguous gap of unblocked sectors (circular)
 * @param[in]  blocked     : Array of VFH_NUM_SECTORS bools
 * @param[out] gapCenter   : Center sector index of the largest gap
 * @param[out] gapLen      : Length of the largest gap (in sectors)
 * @return None
 */
static void vfh_find_largest_gap(const bool *blocked,
                                  int *gapCenter, int *gapLen);

/**
 * @brief Compute safe linear speed based on forward obstacle distance
 * @param[in]  vfh          : VFH handle (for thresholds)
 * @param[in]  sectorMinDist : Min distance per sector (mm)
 * @return Safe linear speed (m/s)
 */
static float vfh_compute_speed(const Vfh_t *vfh,
                                const float *sectorMinDist);

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize VFH instance with default parameters
 * @param[in,out] vfh : VFH handle
 * @return None
 */
void vfh_init(Vfh_t *vfh)
{
    if (vfh == NULL) {
        return;
    }

    /** Clear entire struct */
    memset(vfh, 0, sizeof(Vfh_t));

    /** Set default configuration */
    vfh->numSectors      = VFH_NUM_SECTORS;
    vfh->sectorWidthDeg  = VFH_SECTOR_WIDTH_DEG;
    vfh->distThresholdMm = VFH_DIST_THRESHOLD_MM;
    vfh->criticalDistMm  = VFH_CRITICAL_DIST_MM;
    vfh->maxSpeedMps     = VFH_MAX_SPEED_MPS;
    vfh->minSpeedMps     = VFH_MIN_SPEED_MPS;
    vfh->turnGain        = VFH_TURN_GAIN;
    vfh->maxTurnRads     = VFH_MAX_TURN_RADS;

    /** Per-cycle state starts at zero */
    vfh->bestSector   = 0;
    vfh->targetDirRad = 0.0f;
    vfh->targetSpeedMps = 0.0f;

    /** Turn direction latch: released on init */
    vfh->latchedDir   = 0;
    vfh->latchCounter = 0;

    /** Output smoothing: initialize to zero (no prior output) */
    vfh->smoothSpeedMps = 0.0f;
    vfh->smoothTurnRads = 0.0f;
    vfh->smoothAlpha    = VFH_SMOOTH_ALPHA;
}

/**
 * @brief Compute safe (v, ω) from one LiDAR scan frame
 * @param[in,out] vfh      : VFH handle
 * @param[in]     lidarDist : Array of 360 distances (mm), index = angle (0=forward)
 * @param[out]    speedMps  : Recommended linear velocity (m/s)
 * @param[out]    turnRads  : Recommended angular velocity (rad/s)
 * @return None
 * @note    Forward = 0°, CCW positive (left = +90°). No-map, no-history, purely reactive.
 */
void vfh_compute(Vfh_t *vfh, const uint16_t *lidarDist,
                 float *speedMps, float *turnRads)
{
    int i;

    /** Guard: null pointers */
    if (vfh == NULL || lidarDist == NULL || speedMps == NULL || turnRads == NULL) {
        return;
    }

    /* === Phase 1: Build sector histogram === */

    /**
     * For each sector, find the minimum distance among all LiDAR bins
     * that fall within the sector's angular range.
     * Uses direction-specific thresholds:
     *   Front (±30°) = 400mm, Side (60-120°,240-300°) = 200mm, Rear = 300mm
     *   Transition zones use 400mm (conservative).
     */
    for (i = 0; i < vfh->numSectors; i++) {
        float minDist = (float)LIDAR_MAX_VALID_MM;
        int   angleStart = (int)((float)i * vfh->sectorWidthDeg);
        int   angleEnd   = (int)((float)(i + 1) * vfh->sectorWidthDeg);
        int   j;

        for (j = angleStart; j < angleEnd; j++) {
            uint16_t dist = lidarDist[j];

            if (dist == 0U || (float)dist < VFH_MIN_VALID_DIST_MM ||
                (float)dist > VFH_MAX_VALID_DIST_MM) {
                continue;
            }
            if ((float)dist < minDist) {
                minDist = (float)dist;
            }
        }

        /* Direction-specific threshold for this sector */
        float centerDeg = ((float)i + 0.5f) * vfh->sectorWidthDeg;
        float sectorThreshold;
        if (centerDeg <= 30.0f || centerDeg >= 330.0f) {
            sectorThreshold = VFH_FRONT_THRESHOLD_MM;
        } else if ((centerDeg >= 60.0f && centerDeg <= 120.0f) ||
                   (centerDeg >= 240.0f && centerDeg <= 300.0f)) {
            sectorThreshold = VFH_SIDE_THRESHOLD_MM;
        } else if (centerDeg >= 150.0f && centerDeg <= 210.0f) {
            sectorThreshold = VFH_REAR_THRESHOLD_MM;
        } else {
            sectorThreshold = VFH_FRONT_THRESHOLD_MM;  /**< Transition: conservative */
        }

        vfh->sectorMinDist[i] = minDist;
        vfh->sectorBlocked[i] = (minDist < sectorThreshold);
    }

    /* === Phase 2: Find largest gap of unblocked sectors === */

    int gapCenter, gapLen;
    int rawGapCenter, rawGapLen;
    vfh_find_largest_gap(vfh->sectorBlocked, &gapCenter, &gapLen);
    rawGapCenter = gapCenter;
    rawGapLen    = gapLen;

    /**
     * If all sectors are blocked, stop in place — no safe direction exists.
     * Robot should wait until path clears.
     */
    if (gapLen == 0) {
        *speedMps = 0.0f;
        *turnRads = 0.0f;
        vfh->targetDirRad = 0.0f;
        vfh->targetSpeedMps = 0.0f;
        vfh->bestSector = 0;
        vfh->lastGapLen = 0;
        vfh->lastLatchCnt = 0;
        return;
    }

    /* === Phase 2.5: Turn direction latch — prevent CW/CCW oscillation === */

    /**
     * Determine current gap direction:
     *   Sectors  0-17 → CCW (left),  targetDirDeg ∈ [  5°, 175°]
     *   Sectors 18-35 → CW  (right), targetDirDeg ∈ [-175°,  -5°]
     */
    int currentDir;
    if (gapCenter < vfh->numSectors / 2) {
        currentDir = -1;  /**< CCW / left */
    } else {
        currentDir = +1;  /**< CW / right */
    }

    if (vfh->latchCounter > 0) {
        int sameHalfStart = (vfh->latchedDir < 0) ? 0 : (vfh->numSectors / 2);
        int sameHalfEnd   = (vfh->latchedDir < 0) ? (vfh->numSectors / 2) : vfh->numSectors;
        bool sameHalfBlocked[VFH_NUM_SECTORS];
        int  sameHalfCenter, sameHalfLen;
        int  rawCrossDelta;
        int  sameCrossDelta;
        int  sameHalfDir;
        int  s;

        for (s = 0; s < vfh->numSectors; s++) {
            sameHalfBlocked[s] = true;
        }
        for (s = sameHalfStart; s < sameHalfEnd; s++) {
            sameHalfBlocked[s] = vfh->sectorBlocked[s];
        }

        vfh_find_largest_gap(sameHalfBlocked, &sameHalfCenter, &sameHalfLen);

        rawCrossDelta = (vfh->latchedDir < 0)
                      ? ((vfh->numSectors / 2) - rawGapCenter)
                      : (rawGapCenter - (vfh->numSectors / 2 - 1));

        if (sameHalfLen > 0) {
            sameHalfDir = (sameHalfCenter < vfh->numSectors / 2) ? -1 : +1;
            sameCrossDelta = (vfh->latchedDir < 0)
                           ? ((vfh->numSectors / 2) - sameHalfCenter)
                           : (sameHalfCenter - (vfh->numSectors / 2 - 1));

            if (sameHalfDir == vfh->latchedDir &&
                (currentDir == vfh->latchedDir || rawCrossDelta < VFH_LATCH_FLIP_MARGIN)) {
                gapCenter = sameHalfCenter;
                gapLen    = sameHalfLen;
                currentDir = vfh->latchedDir;
            } else if (currentDir != vfh->latchedDir && rawCrossDelta < VFH_LATCH_FLIP_MARGIN) {
                gapCenter = sameHalfCenter;
                gapLen    = sameHalfLen;
                currentDir = vfh->latchedDir;
            } else if (currentDir != vfh->latchedDir && sameCrossDelta <= 1 && rawGapLen <= sameHalfLen) {
                gapCenter = sameHalfCenter;
                gapLen    = sameHalfLen;
                currentDir = vfh->latchedDir;
            }
        }

        vfh->latchCounter--;
    } else {
        /**
         * Latch not active — if the chosen gap is wide enough to be a
         * deliberate turn (≥ VFH_LATCH_MIN_GAP_LEN sectors), latch the
         * direction to prevent immediate flip-flop on the next frame.
         */
        if (gapLen >= VFH_LATCH_MIN_GAP_LEN) {
            vfh->latchedDir   = currentDir;
            vfh->latchCounter = VFH_LATCH_HOLD_FRAMES;
        }
    }

    /* Save debug observables */
    vfh->bestSector   = gapCenter;
    vfh->lastGapLen   = gapLen;
    vfh->lastLatchCnt = vfh->latchCounter;

    /* === Phase 3: Convert gap center to steering direction === */

    /**
     * Target direction in degrees: center of the best gap.
     * Convert to [-180, 180] range for angular velocity computation.
     */
    float targetDirDeg = ((float)gapCenter + 0.5f) * vfh->sectorWidthDeg;
    if (targetDirDeg > 180.0f) {
        targetDirDeg -= 360.0f;
    }

    vfh->targetDirRad = targetDirDeg * DEG_TO_RAD;

    /**
     * Angular velocity: proportional to direction error.
     * Positive ω = CCW (turn left), Negative ω = CW (turn right).
     * Clamped to conservative max for stability.
     */
    float omega = vfh->targetDirRad * vfh->turnGain;
    if (omega > vfh->maxTurnRads) {
        omega = vfh->maxTurnRads;
    } else if (omega < -vfh->maxTurnRads) {
        omega = -vfh->maxTurnRads;
    }

    /* === Phase 4: Compute safe linear speed === */

    float speed = vfh_compute_speed(vfh, vfh->sectorMinDist);
    vfh->targetSpeedMps = speed;

    /* === Phase 5: First-order low-pass filter ===
     *
     * Smooths single-frame glitches caused by:
     *   - LiDAR specular reflections
     *   - Transient obstacles (people walking by)
     *   - RPLIDAR measurement noise
     *
     * y[n] = α * x[n] + (1-α) * y[n-1]
     * α = 0.3 → τ ≈ 0.47s at 5 Hz
     */
    omega = vfh->smoothAlpha * omega + (1.0f - vfh->smoothAlpha) * vfh->smoothTurnRads;
    speed = vfh->smoothAlpha * speed + (1.0f - vfh->smoothAlpha) * vfh->smoothSpeedMps;

    vfh->smoothTurnRads = omega;
    vfh->smoothSpeedMps = speed;

    *turnRads = omega;
    *speedMps = speed;
}

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Find the longest contiguous gap of unblocked sectors (circular)
 * @param[in]  blocked     : Array of VFH_NUM_SECTORS bools
 * @param[out] gapCenter   : Center sector index of the largest gap
 * @param[out] gapLen      : Length of the largest gap (in sectors)
 * @return None
 *
 * Handles circular wrap-around by virtually doubling the array:
 * blocked_extended[i] = blocked[i % N] for i in [0, 2*N).
 * Then finds the longest unblocked run in the extended array,
 * maps the center back to [0, N) via modulo.
 */
static void vfh_find_largest_gap(const bool *blocked,
                                  int *gapCenter, int *gapLen)
{
    int n = VFH_NUM_SECTORS;
    int bestStart = 0;
    int bestLen   = 0;
    int runStart  = -1;
    int runLen    = 0;
    int i;

    /**
     * Scan 2*N sectors to handle circular wrap.
     * A run cannot be longer than N (if all unblocked, it wraps to itself),
     * so we cap at N.
     */
    for (i = 0; i < 2 * n; i++) {
        int idx = i % n;

        if (!blocked[idx]) {
            /** Extend current run */
            if (runStart < 0) {
                runStart = i;
                runLen = 1;
            } else {
                runLen++;
            }
        } else {
            /** End of run — record if it's the best so far */
            if (runStart >= 0 && runLen > bestLen) {
                bestLen   = runLen;
                bestStart = runStart;
            }
            runStart = -1;
            runLen   = 0;
        }

        /** Cap run length at N (can't have a gap larger than full circle) */
        if (runLen > n) {
            runLen = n;
        }
    }

    /** Handle run that ends at the boundary of the doubled array */
    if (runStart >= 0 && runLen > bestLen) {
        bestLen   = runLen;
        bestStart = runStart;
    }

    if (bestLen == 0) {
        *gapCenter = 0;
        *gapLen    = 0;
        return;
    }

    /** Center of the best gap, mapped back to [0, N) */
    int center = (bestStart + bestLen / 2) % n;
    *gapCenter = center;
    *gapLen    = bestLen;
}

/**
 * @brief Compute safe linear speed based on forward obstacle distance
 * @param[in]  vfh          : VFH handle (for thresholds)
 * @param[in]  sectorMinDist : Min distance per sector (mm)
 * @return Safe linear speed (m/s)
 *
 * Checks sectors directly ahead: sector 0 (0-10°) and sector N-1 (350-360°).
 * - If obstacle is within criticalDistMm → full stop (0 m/s)
 * - If obstacle is within 2× distThresholdMm → cautious speed (minSpeedMps)
 * - Otherwise → full speed (maxSpeedMps)
 */
static float vfh_compute_speed(const Vfh_t *vfh,
                                const float *sectorMinDist)
{
    int n = vfh->numSectors;

    /** Sectors directly ahead: sector 0 (right of center) and sector N-1 (left of center) */
    float aheadMinDist = sectorMinDist[0];
    if (sectorMinDist[n - 1] < aheadMinDist) {
        aheadMinDist = sectorMinDist[n - 1];
    }

    /**
     * Three-tier speed decision:
     *   Critical: obstacle closer than criticalDistMm → stop
     *   Cautious: obstacle within 2× threshold → slow down
     *   Clear:    no obstacle within 2× threshold → full speed
     */
    if (aheadMinDist < vfh->criticalDistMm) {
        return 0.0f;
    } else if (aheadMinDist < vfh->distThresholdMm * 2.0f) {
        float range = vfh->distThresholdMm * 2.0f - vfh->criticalDistMm;
        float frac = (aheadMinDist - vfh->criticalDistMm) / range;
        return vfh->minSpeedMps + frac * (vfh->maxSpeedMps - vfh->minSpeedMps);
    } else {
        return vfh->maxSpeedMps;
    }
}
