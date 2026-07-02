/******************************************************************************
 * @file lib_centering.c
 * @author Yuzhang Wu
 * @brief Dual-wall centering controller + robust junction detection.
 * @version V1.0 2026-05-22
 *****************************************************************************/

#include "lib_centering.h"
#include <math.h>

/* ── Private helpers ──────────────────────────────────────────────────── */

static void insertion_sort_float(float *arr, int n)
{
    for (int i = 1; i < n; i++) {
        float key = arr[i];
        int j = i - 1;
        while (j >= 0 && arr[j] > key) {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = key;
    }
}

/* ── Public functions ─────────────────────────────────────────────────── */

void centering_init(Centering_t *ctx)
{
    ctx->prevError = 0.0f;
    ctx->prevErrorValid = false;
    ctx->lastJunction = JUNCTION_NONE;
    ctx->junctionDebounceCount = 0;
    ctx->junctionExitCount = 0;
    ctx->lastError = 0.0f;
    ctx->lastOmega = 0.0f;
    ctx->lastLeft.distMm = 0.0f;
    ctx->lastRight.distMm = 0.0f;
    ctx->lastFront.distMm = 0.0f;
}

void centering_extract_distance(const uint16_t *lidarDist,
                                int startIdx, int endIdx,
                                DistMeasure_t *out)
{
    float vals[CENTER_MAX_WINDOW_SIZE];
    int count = 0;
    int total = 0;

    for (int i = startIdx; i <= endIdx; i++) {
        int idx = ((i % 360) + 360) % 360;
        total++;
        uint16_t d = lidarDist[idx];
        if (d > 0 && d < 6000 && count < CENTER_MAX_WINDOW_SIZE) {
            vals[count++] = (float)d;
        }
    }

    out->totalCount = total;
    out->validCount = count;

    if (count == 0) {
        out->distMm = 0.0f;
        out->spreadMm = 0.0f;
        out->reliable = false;
        return;
    }

    insertion_sort_float(vals, count);
    out->distMm = vals[count / 2];
    out->spreadMm = vals[count - 1] - vals[0];

    float ratio = (float)count / (float)total;
    out->reliable = (ratio >= CENTER_VALID_RATIO_MIN) &&
                    (out->spreadMm < CENTER_SPREAD_MAX_MM);
}

void centering_extract_front(const uint16_t *lidarDist, DistMeasure_t *out)
{
    float vals[CENTER_MAX_WINDOW_SIZE];
    int count = 0;
    int total = 0;

    for (int i = CENTER_WINDOW_FRONT_START1; i <= CENTER_WINDOW_FRONT_END1; i++) {
        total++;
        uint16_t d = lidarDist[i];
        if (count >= CENTER_MAX_WINDOW_SIZE) continue;
        if (d == 0) {
            /* Near-field blind-zone hit: treat as very-close obstacle, not "missing" */
            vals[count++] = 80.0f;
        } else if (d < 6000) {
            vals[count++] = (float)d;
        }
    }
    for (int i = CENTER_WINDOW_FRONT_START2; i <= CENTER_WINDOW_FRONT_END2; i++) {
        total++;
        uint16_t d = lidarDist[i];
        if (count >= CENTER_MAX_WINDOW_SIZE) continue;
        if (d == 0) {
            vals[count++] = 80.0f;
        } else if (d < 6000) {
            vals[count++] = (float)d;
        }
    }

    out->totalCount = total;
    out->validCount = count;

    if (count == 0) {
        out->distMm = 0.0f;
        out->spreadMm = 0.0f;
        out->reliable = false;
        return;
    }

    insertion_sort_float(vals, count);
    out->distMm = vals[count / 2];
    out->spreadMm = vals[count - 1] - vals[0];

    float ratio = (float)count / (float)total;
    out->reliable = (ratio >= CENTER_VALID_RATIO_MIN) &&
                    (out->spreadMm < CENTER_SPREAD_MAX_MM);
}

void centering_compute(Centering_t *ctx, const uint16_t *lidarDist,
                       float *speedMps, float *omegaRads,
                       bool *wallReliable)
{
    DistMeasure_t left, right, front;

    centering_extract_distance(lidarDist,
                               CENTER_WINDOW_LEFT_START,
                               CENTER_WINDOW_LEFT_END, &left);
    centering_extract_distance(lidarDist,
                               CENTER_WINDOW_RIGHT_START,
                               CENTER_WINDOW_RIGHT_END, &right);
    centering_extract_front(lidarDist, &front);

    ctx->lastLeft = left;
    ctx->lastRight = right;
    ctx->lastFront = front;

    float error = 0.0f;
    bool hasWall = false;

    if (left.reliable && right.reliable) {
        error = left.distMm - right.distMm;
        hasWall = true;
    } else if (left.reliable) {
        error = (CENTER_TARGET_DIST_MM - left.distMm) * (-2.0f);
        hasWall = true;
    } else if (right.reliable) {
        error = (right.distMm - CENTER_TARGET_DIST_MM) * 2.0f;
        hasWall = true;
    }

    *wallReliable = hasWall;

    if (!hasWall) {
        *speedMps = CENTER_MAX_SPEED_MPS;
        *omegaRads = 0.0f;
        ctx->prevErrorValid = false;
        ctx->lastError = 0.0f;
        ctx->lastOmega = 0.0f;
        return;
    }

    if (fabsf(error) < CENTER_DEADBAND_MM) {
        error = 0.0f;
    }

    float omega = CENTER_KP * error;
    if (ctx->prevErrorValid) {
        omega += CENTER_KD * (error - ctx->prevError);
    }
    ctx->prevError = error;
    ctx->prevErrorValid = true;

    if (omega > CENTER_MAX_OMEGA_RADS) omega = CENTER_MAX_OMEGA_RADS;
    if (omega < -CENTER_MAX_OMEGA_RADS) omega = -CENTER_MAX_OMEGA_RADS;

    *omegaRads = omega;
    *speedMps = CENTER_MAX_SPEED_MPS;

    ctx->lastError = error;
    ctx->lastOmega = omega;
}

JunctionType_t centering_detect_junction(Centering_t *ctx,
                                          const DistMeasure_t *left,
                                          const DistMeasure_t *right,
                                          const DistMeasure_t *front)
{
    bool leftOpen  = left->reliable  && (left->distMm  > CENTER_WALL_ABSENT_MM);
    bool rightOpen = right->reliable && (right->distMm > CENTER_WALL_ABSENT_MM);
    bool frontReliable = front->reliable;
    bool frontBlocked = frontReliable && (front->distMm < CENTER_FRONT_BLOCKED_MM);
    bool frontClear   = frontReliable && (front->distMm > CENTER_FRONT_CLEAR_MM);

    JunctionType_t raw = JUNCTION_NONE;

    if (frontReliable && frontBlocked && !leftOpen && !rightOpen) {
        raw = JUNCTION_DEAD_END;
    } else if (frontReliable && leftOpen && rightOpen && frontClear) {
        raw = JUNCTION_CROSS;
    } else if (frontReliable && leftOpen && rightOpen && frontBlocked) {
        raw = JUNCTION_T_LR;
    } else if (frontReliable && leftOpen && !rightOpen && frontClear) {
        raw = JUNCTION_T_LEFT_STRAIGHT;
    } else if (frontReliable && !leftOpen && rightOpen && frontClear) {
        raw = JUNCTION_T_RIGHT_STRAIGHT;
    } else if (frontReliable && leftOpen && !rightOpen && frontBlocked) {
        raw = JUNCTION_TURN_LEFT;
    } else if (frontReliable && !leftOpen && rightOpen && frontBlocked) {
        raw = JUNCTION_TURN_RIGHT;
    }

    if (raw != JUNCTION_NONE) {
        ctx->junctionExitCount = 0;
        if (raw == ctx->lastJunction) {
            if (ctx->junctionDebounceCount < CENTER_JUNCTION_DEBOUNCE) {
                ctx->junctionDebounceCount++;
            }
        } else {
            ctx->lastJunction = raw;
            ctx->junctionDebounceCount = 1;
        }
    } else {
        if (ctx->lastJunction != JUNCTION_NONE) {
            ctx->junctionExitCount++;
            if (ctx->junctionExitCount >= CENTER_JUNCTION_EXIT_DEBOUNCE) {
                ctx->lastJunction = JUNCTION_NONE;
                ctx->junctionDebounceCount = 0;
            }
        }
    }

    if (ctx->junctionDebounceCount >= CENTER_JUNCTION_DEBOUNCE) {
        return ctx->lastJunction;
    }
    return JUNCTION_NONE;
}

TurnCommand_t centering_right_hand_rule(JunctionType_t junction)
{
    switch (junction) {
    case JUNCTION_TURN_RIGHT:
    case JUNCTION_T_RIGHT_STRAIGHT:
    case JUNCTION_T_LR:
    case JUNCTION_CROSS:
        return TURN_RIGHT;
    case JUNCTION_T_LEFT_STRAIGHT:
        return TURN_NONE;
    case JUNCTION_TURN_LEFT:
        return TURN_LEFT;
    case JUNCTION_DEAD_END:
        return TURN_UTURN;
    default:
        return TURN_NONE;
    }
}

bool centering_junction_allows_straight(JunctionType_t junction)
{
    switch (junction) {
    case JUNCTION_T_LEFT_STRAIGHT:
    case JUNCTION_T_RIGHT_STRAIGHT:
    case JUNCTION_CROSS:
        return true;
    default:
        return false;
    }
}
