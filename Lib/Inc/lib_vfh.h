/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_vfh.h
 *
 * @author Yuzhang Wu
 *
 * @brief Lightweight Vector Field Histogram (VFH) for reactive obstacle avoidance.
 *        Uses a single LiDAR scan frame to compute safe steering direction and
 *        speed — no map, no A*, no history. Designed for STM32F446RE constraints:
 *        RAM < 1KB, CPU negligible.
 *
 * @version V1.0 2026-5-12
 *
 *****************************************************************************/

#ifndef LIB_VFH_H
#define LIB_VFH_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/

/** @brief Number of angular sectors (10° each → 36 sectors for 360°) */
#define VFH_NUM_SECTORS        36

/** @brief Width of each sector in degrees */
#define VFH_SECTOR_WIDTH_DEG   10.0f

/** @brief Default distance threshold: sector blocked if minDist < this (mm)
 *  @note  Kept as fallback for transition zones; use direction-specific thresholds below */
#define VFH_DIST_THRESHOLD_MM  900.0f

/**
 * @brief Direction-specific sector blocked thresholds (mm)
 *
 * 700mm corridor constraint:
 *   - Side walls at 250-350mm are NORMAL (not obstacles) → low threshold
 *   - Front obstacles need stopping distance (LiDAR→bumper=200mm) → high threshold
 *   - Rear: conservative for slow reverse
 *
 *  Sector layout: 0=0°(front), 9=90°(right), 18=180°(rear), 27=270°(left)
 */
#define VFH_FRONT_THRESHOLD_MM  800.0f  /**< Front ±30°: need ~200mm stop margin */
#define VFH_SIDE_THRESHOLD_MM   600.0f  /**< Side 60-120°/240-300°: walls at 650mm+ OK */
#define VFH_REAR_THRESHOLD_MM   700.0f  /**< Rear 150-210°: conservative for reverse */

/** @brief Critical distance: robot must stop if obstacle ahead is closer (mm)
 *  @note  LiDAR→bumper=200mm, so 700mm leaves ~500mm braking margin */
#define VFH_CRITICAL_DIST_MM   700.0f

/** @brief Minimum valid LiDAR distance — below this is treated as noise (mm) */
#define VFH_MIN_VALID_DIST_MM  250.0f

/** @brief Maximum valid LiDAR distance — above this is treated as noise (mm) */
#define VFH_MAX_VALID_DIST_MM  6000.0f

/** @brief Default maximum linear speed (m/s) */
#define VFH_MAX_SPEED_MPS      0.08f

/** @brief Default minimum linear speed when cautious (m/s) */
#define VFH_MIN_SPEED_MPS      0.04f

/** @brief Turn gain: ω = gain * direction_error (rad/s per rad) */
#define VFH_TURN_GAIN          0.8f

/** @brief Maximum angular velocity (rad/s) — conservative default */
#define VFH_MAX_TURN_RADS      1.0f

/**
 * @brief First-order low-pass filter coefficient for output smoothing.
 *        α_smooth=0.3 means ~30% new + 70% old per cycle.
 *        At 5 Hz (200ms period), τ ≈ 0.47s — smooths single-frame glitches.
 */
#define VFH_SMOOTH_ALPHA       0.3f

/** @brief Turn direction latch hold frames (×200ms planning period = 0.8s) */
#define VFH_LATCH_HOLD_FRAMES  4

/** @brief Minimum gap length (sectors) to trigger direction latch */
#define VFH_LATCH_MIN_GAP_LEN  3

/** @brief Minimum sector delta across centerline before allowing latch flip */
#define VFH_LATCH_FLIP_MARGIN  2

/** @brief Number of LiDAR distance bins (1° resolution) */
#define VFH_LIDAR_BINS         360

/* Exported types ------------------------------------------------------------*/

/**
 * @brief VFH handle — all state for one VFH instance
 */
typedef struct {
    /* Configuration */
    int     numSectors;           /**< Number of angular sectors */
    float   sectorWidthDeg;       /**< Width of each sector (degrees) */
    float   distThresholdMm;      /**< Blocked threshold (mm) */
    float   criticalDistMm;       /**< Emergency stop threshold (mm) */
    float   maxSpeedMps;          /**< Maximum linear speed (m/s) */
    float   minSpeedMps;          /**< Minimum linear speed (m/s) */
    float   turnGain;             /**< Direction error → ω gain */
    float   maxTurnRads;          /**< Maximum angular velocity (rad/s) */

    /* Per-cycle computation state */
    float   sectorMinDist[VFH_NUM_SECTORS]; /**< Min distance per sector (mm) */
    bool    sectorBlocked[VFH_NUM_SECTORS]; /**< Blocked flag per sector */
    int     bestSector;           /**< Center sector of the largest gap */
    float   targetDirRad;         /**< Recommended steering direction (rad) */
    float   targetSpeedMps;       /**< Recommended linear speed (m/s) */

    /* Turn direction latch — prevents oscillation between CW/CCW */
    int     latchedDir;           /**< -1=CCW(left), 0=none, +1=CW(right) */
    int     latchCounter;         /**< Remaining frames to hold latched dir */
    int     lastGapLen;           /**< Last found gap length (sectors) — for debug */
    int     lastLatchCnt;         /**< Latch counter snapshot from last cycle — for debug */

    /* Output smoothing — first-order low-pass filter state */
    float   smoothSpeedMps;       /**< Smoothed linear speed output (m/s) */
    float   smoothTurnRads;       /**< Smoothed angular velocity output (rad/s) */
    float   smoothAlpha;          /**< Smoothing coefficient (0=new only, 1=no smooth) */
} Vfh_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize VFH instance with default parameters
 * @param[in,out] vfh : VFH handle
 * @return None
 */
void vfh_init(Vfh_t *vfh);

/**
 * @brief Compute safe (v, ω) from one LiDAR scan frame
 * @param[in,out] vfh      : VFH handle
 * @param[in]     lidarDist : Array of 360 distances (mm), index = angle (0=forward)
 * @param[out]    speedMps  : Recommended linear velocity (m/s)
 * @param[out]    turnRads  : Recommended angular velocity (rad/s)
 * @return None
 * @note    Forward = 0°, left = 90°, right = 270° (CCW positive)
 */
void vfh_compute(Vfh_t *vfh, const uint16_t *lidarDist,
                 float *speedMps, float *turnRads);

#ifdef __cplusplus
}
#endif

#endif /* LIB_VFH_H */
