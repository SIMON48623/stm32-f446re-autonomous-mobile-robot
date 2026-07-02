/******************************************************************************
 * @file lib_centering.h
 * @author Yuzhang Wu
 * @brief Dual-wall centering controller + robust junction detection for 90-deg
 *        maze navigation. Distances are raw LiDAR-window measurements; planning
 *        applies the 50 mm forward LiDAR offset to front-wall readings.
 * @version V1.0 2026-05-22
 *****************************************************************************/

#ifndef LIB_CENTERING_H
#define LIB_CENTERING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ── Distance measurement ─────────────────────────────────────────────── */

#define CENTER_WINDOW_RIGHT_START   65
#define CENTER_WINDOW_RIGHT_END     85
#define CENTER_WINDOW_LEFT_START    275
#define CENTER_WINDOW_LEFT_END      295
#define CENTER_WINDOW_FRONT_START1  345
#define CENTER_WINDOW_FRONT_END1    359
#define CENTER_WINDOW_FRONT_START2  0
#define CENTER_WINDOW_FRONT_END2    15

#define CENTER_MAX_WINDOW_SIZE      32

typedef struct {
    float distMm;
    int   validCount;
    int   totalCount;
    float spreadMm;
    bool  reliable;
} DistMeasure_t;

/* ── Junction types ───────────────────────────────────────────────────── */

typedef enum {
    JUNCTION_NONE = 0,
    JUNCTION_TURN_LEFT,
    JUNCTION_TURN_RIGHT,
    JUNCTION_T_LR,
    JUNCTION_T_LEFT_STRAIGHT,
    JUNCTION_T_RIGHT_STRAIGHT,
    JUNCTION_CROSS,
    JUNCTION_DEAD_END
} JunctionType_t;

/* ── Turn commands ────────────────────────────────────────────────────── */

typedef enum {
    TURN_NONE = 0,
    TURN_LEFT,
    TURN_RIGHT,
    TURN_UTURN
} TurnCommand_t;

/* ── Centering controller config ──────────────────────────────────────── */

#define CENTER_TARGET_DIST_MM       350.0f
#define CENTER_KP                   0.006f
#define CENTER_KD                   0.002f
#define CENTER_MAX_OMEGA_RADS       0.5f
#define CENTER_MAX_SPEED_MPS        0.16f
#define CENTER_CAUTION_SPEED_MPS    0.08f
#define CENTER_DEADBAND_MM          20.0f

#define CENTER_WALL_PRESENT_MM      500.0f
#define CENTER_WALL_ABSENT_MM       900.0f
#define CENTER_FRONT_BLOCKED_MM     800.0f
#define CENTER_FRONT_CLEAR_MM       700.0f
#define CENTER_FRONT_EMERGENCY_MM   500.0f

#define CENTER_VALID_RATIO_MIN      0.4f
#define CENTER_SPREAD_MAX_MM        400.0f

#define CENTER_JUNCTION_DEBOUNCE    3
#define CENTER_JUNCTION_EXIT_DEBOUNCE 2

/* ── Centering controller handle ──────────────────────────────────────── */

typedef struct {
    float prevError;
    bool  prevErrorValid;

    JunctionType_t lastJunction;
    int   junctionDebounceCount;
    int   junctionExitCount;

    /* Debug observability */
    DistMeasure_t lastLeft;
    DistMeasure_t lastRight;
    DistMeasure_t lastFront;
    float lastError;
    float lastOmega;
} Centering_t;

/* ── Public API ───────────────────────────────────────────────────────── */

void centering_init(Centering_t *ctx);

void centering_extract_distance(const uint16_t *lidarDist,
                                int startIdx, int endIdx,
                                DistMeasure_t *out);

void centering_extract_front(const uint16_t *lidarDist, DistMeasure_t *out);

void centering_compute(Centering_t *ctx, const uint16_t *lidarDist,
                       float *speedMps, float *omegaRads,
                       bool *wallReliable);

JunctionType_t centering_detect_junction(Centering_t *ctx,
                                          const DistMeasure_t *left,
                                          const DistMeasure_t *right,
                                          const DistMeasure_t *front);

TurnCommand_t centering_right_hand_rule(JunctionType_t junction);

bool centering_junction_allows_straight(JunctionType_t junction);

#ifdef __cplusplus
}
#endif

#endif /* LIB_CENTERING_H */
