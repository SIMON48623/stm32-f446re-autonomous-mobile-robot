/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_map.c
 *
 * @author Yuzhang Wu
 *
 * @brief Lightweight OGM + A* + Frontier — pure math, no HAL/RTOS dependency.
 *        Exploits 90° maze constraint for trivial pose correction.
 *        OGM = 1225 bytes. A* static work arrays ≈ 7KB.
 *
 * @version V1.0 2026-5-21
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "lib_map.h"
#include <string.h>
#include <math.h>

/* Private constants ---------------------------------------------------------*/

#ifndef M_PI
#define M_PI                3.14159265358979f
#endif

#define DEG2RAD             (M_PI / 180.0f)
#define RAD2DEG             (180.0f / M_PI)

/** @brief Half-cell step for ray casting (meters) — prevents cell skipping */
#define RAY_STEP_M          (MAP_RES_M * 0.5f)

/** @brief Maps LiDAR index to forward angle (CW from heading) */
#define LIDAR_IDX_TO_RAD(i) ((float)(i) * DEG2RAD)

/* A* static work arrays (file-scope, ~7KB total) — single caller, not re-entrant */
static uint16_t astar_g[MAP_CELLS][MAP_CELLS];       /* g-score: cost from start */
static uint16_t astar_parent[MAP_CELLS][MAP_CELLS];  /* packed parent: py*35+px, 0xFFFF=none */
static bool     astar_closed[MAP_CELLS][MAP_CELLS];  /* closed set */
static bool     astar_in_open[MAP_CELLS][MAP_CELLS]; /* open-set membership */

static uint8_t  astar_ox[ASTAR_MAX_OPEN];  /* open list: grid X */
static uint8_t  astar_oy[ASTAR_MAX_OPEN];  /* open list: grid Y */
static uint16_t astar_of[ASTAR_MAX_OPEN];  /* open list: f-score */
static int      astar_open_sz;             /* open list current size */

/* Private function prototypes -----------------------------------------------*/

/** Manhattan distance heuristic (4-connectivity on grid) */
static inline int heuristic(int ax, int ay, int bx, int by)
{
    int dx = (ax > bx) ? (ax - bx) : (bx - ax);
    int dy = (ay > by) ? (ay - by) : (by - ay);
    return dx + dy;
}

/** Add node to open list (no duplicate check — caller ensures) */
static void astar_open_push(int gx, int gy, int f)
{
    if (astar_open_sz >= ASTAR_MAX_OPEN) return;
    astar_ox[astar_open_sz] = (uint8_t)gx;
    astar_oy[astar_open_sz] = (uint8_t)gy;
    astar_of[astar_open_sz] = (uint16_t)f;
    astar_in_open[gy][gx] = true;
    astar_open_sz++;
}

/** Pop node with minimum f-score from open list (linear scan) */
static int astar_open_pop(int *gx, int *gy)
{
    if (astar_open_sz <= 0) return -1;

    int best_i = 0;
    uint16_t best_f = astar_of[0];
    int i;
    for (i = 1; i < astar_open_sz; i++) {
        if (astar_of[i] < best_f) {
            best_f = astar_of[i];
            best_i = i;
        }
    }

    *gx = (int)astar_ox[best_i];
    *gy = (int)astar_oy[best_i];

    /* Remove by swapping with last */
    astar_open_sz--;
    if (best_i < astar_open_sz) {
        astar_ox[best_i] = astar_ox[astar_open_sz];
        astar_oy[best_i] = astar_oy[astar_open_sz];
        astar_of[best_i] = astar_of[astar_open_sz];
    }
    astar_in_open[*gy][*gx] = false;
    return 0;
}

/**
 * @brief Reconstruct path by tracing parent pointers from goal to start
 * @return Path length (always ≤ ASTAR_MAX_PATH), or -1 if overflow
 */
static int astar_reconstruct(int sx, int sy, int gx, int gy,
                              int *px, int *py, int max_path)
{
    int cx = gx, cy = gy;
    int waypoints[ASTAR_MAX_PATH][2];
    int len = 0;

    while (!(cx == sx && cy == sy)) {
        if (len >= ASTAR_MAX_PATH) return -1;
        waypoints[len][0] = cx;
        waypoints[len][1] = cy;
        len++;

        uint16_t p = astar_parent[cy][cx];
        if (p == ASTAR_NULL_PARENT) return -1;
        cx = (int)(p % MAP_CELLS);
        cy = (int)(p / MAP_CELLS);
    }

    /* Add start cell */
    if (len >= max_path) return -1;
    waypoints[len][0] = sx;
    waypoints[len][1] = sy;
    len++;

    /* Reverse: path goes start → goal */
    int i;
    for (i = 0; i < len && i < max_path; i++) {
        px[i] = waypoints[len - 1 - i][0];
        py[i] = waypoints[len - 1 - i][1];
    }

    return (len <= max_path) ? len : -1;
}

/** 4-connected neighbors: E, N, W, S */
static const int8_t neigh_dx[4] = {1, 0, -1, 0};
static const int8_t neigh_dy[4] = {0, 1, 0, -1};

/* Exported functions --------------------------------------------------------*/

/* ── Lifecycle ─────────────────────────────────────────────────────────── */

/**
 * @brief Initialize map to all UNKNOWN
 */
void map_init(Map_t *map, float origin_x_m, float origin_y_m)
{
    if (map == NULL) return;
    memset(map->cells, MAP_UNKNOWN, sizeof(map->cells));
    map->origin_x_m = origin_x_m;
    map->origin_y_m = origin_y_m;
}

/* ── Coordinate conversion ─────────────────────────────────────────────── */

/**
 * @brief Convert world coordinates to grid indices
 */
void map_world_to_grid(const Map_t *map, float wx, float wy, int *gx, int *gy)
{
    int ix = (int)((wx - map->origin_x_m) / MAP_RES_M);
    int iy = (int)((wy - map->origin_y_m) / MAP_RES_M);
    if (ix < 0) ix = 0; else if (ix >= MAP_CELLS) ix = MAP_CELLS - 1;
    if (iy < 0) iy = 0; else if (iy >= MAP_CELLS) iy = MAP_CELLS - 1;
    *gx = ix;
    *gy = iy;
}

/**
 * @brief Convert grid indices to world coordinates (cell center)
 */
void map_grid_to_world(const Map_t *map, int gx, int gy, float *wx, float *wy)
{
    *wx = map->origin_x_m + ((float)gx + 0.5f) * MAP_RES_M;
    *wy = map->origin_y_m + ((float)gy + 0.5f) * MAP_RES_M;
}

/**
 * @brief Check if grid coordinates are within map bounds
 */
bool map_in_bounds(int gx, int gy)
{
    return (gx >= 0 && gx < MAP_CELLS && gy >= 0 && gy < MAP_CELLS);
}

/* ── Map update ────────────────────────────────────────────────────────── */

/**
 * @brief Update OGM from a single LiDAR scan using simplified ray casting
 *
 * For each downsampled beam:
 *   1. Convert beam distance + angle to world endpoint
 *   2. Walk along the ray at half-cell steps, mark traversed cells FREE
 *   3. Mark endpoint cell OCCUPIED (unless at max range / zero)
 *
 * Cell update policy: FREE overwrites UNKNOWN. OCCUPIED overwrites UNKNOWN
 * or FREE. Once OCCUPIED, a cell stays OCCUPIED (conservative for safety).
 */
void map_update_scan(Map_t *map, float rx, float ry, float rtheta,
                     const uint16_t *lidarDist, int downsample)
{
    if (map == NULL || lidarDist == NULL || downsample < 1) return;

    int rgx, rgy;
    map_world_to_grid(map, rx, ry, &rgx, &rgy);
    float max_range_mm = MAP_MAX_RANGE_M * 1000.0f;

    int i;
    for (i = 0; i < 360; i += downsample) {
        uint16_t d_mm = lidarDist[i];
        if (d_mm == 0U || (float)d_mm > max_range_mm) continue;

        float d_m = (float)d_mm * 0.001f;
        float alpha = rtheta - LIDAR_IDX_TO_RAD(i);
        float ex = rx + d_m * cosf(alpha);
        float ey = ry + d_m * sinf(alpha);

        int egx, egy;
        map_world_to_grid(map, ex, ey, &egx, &egy);

        /* Ray trace from (rgx, rgy) to (egx, egy) at half-cell resolution */
        float tdx = (float)(egx - rgx);
        float tdy = (float)(egy - rgy);
        float dist_cells = sqrtf(tdx * tdx + tdy * tdy);
        int steps = (int)(dist_cells / 0.5f);  /* half-cell steps */
        if (steps < 1) steps = 1;
        if (steps > 100) steps = 100;          /* safety cap */

        int j;
        for (j = 0; j < steps; j++) {
            float frac = (float)j / (float)steps;
            int cgx = rgx + (int)(frac * tdx + 0.5f);
            int cgy = rgy + (int)(frac * tdy + 0.5f);
            if (!map_in_bounds(cgx, cgy)) continue;
            if (map->cells[cgy][cgx] == MAP_UNKNOWN) {
                map->cells[cgy][cgx] = MAP_FREE;
            }
        }

        /* Mark endpoint as OCCUPIED (conservative: don't overwrite with FREE) */
        if (map_in_bounds(egx, egy)) {
            if (map->cells[egy][egx] == MAP_UNKNOWN ||
                map->cells[egy][egx] == MAP_FREE) {
                map->cells[egy][egx] = MAP_OCCUPIED;
            }
        }
    }
}

/* ── A* pathfinding ────────────────────────────────────────────────────── */

/**
 * @brief Find shortest path on the OGM grid using A*
 *
 * 4-connectivity, Manhattan heuristic. Treats MAP_OCCUPIED as blocked;
 * MAP_FREE and MAP_UNKNOWN are traversable (UNKNOWN is optimistic).
 *
 * Static work arrays (~7KB) — single caller, not re-entrant.
 */
int map_astar_find(const Map_t *map,
                   int sx, int sy, int gx, int gy,
                   int *path_x, int *path_y, int max_path)
{
    if (map == NULL || path_x == NULL || path_y == NULL || max_path <= 0) {
        return -1;
    }
    if (!map_in_bounds(sx, sy) || !map_in_bounds(gx, gy)) {
        return -1;
    }

    /* Reset static work arrays */
    memset(astar_g, 0xFF, sizeof(astar_g));        /* 0xFFFF = "infinity" */
    memset(astar_parent, 0xFF, sizeof(astar_parent));
    memset(astar_closed, 0, sizeof(astar_closed));
    memset(astar_in_open, 0, sizeof(astar_in_open));
    astar_open_sz = 0;

    /* Track best (closest-to-goal) node for partial path fallback */
    int best_x = sx, best_y = sy;
    int best_h = heuristic(sx, sy, gx, gy);

    /* Initialize start node */
    astar_g[sy][sx] = 0;
    astar_open_push(sx, sy, best_h);

    while (astar_open_sz > 0) {
        int cx, cy;
        if (astar_open_pop(&cx, &cy) != 0) break;

        /* Goal reached */
        if (cx == gx && cy == gy) {
            return astar_reconstruct(sx, sy, gx, gy,
                                      path_x, path_y, max_path);
        }

        if (astar_closed[cy][cx]) continue;
        astar_closed[cy][cx] = true;

        /* Update best node */
        int h_cur = heuristic(cx, cy, gx, gy);
        if (h_cur < best_h) {
            best_h = h_cur;
            best_x = cx;
            best_y = cy;
        }

        int n;
        for (n = 0; n < 4; n++) {
            int nx = cx + (int)neigh_dx[n];
            int ny = cy + (int)neigh_dy[n];

            if (!map_in_bounds(nx, ny)) continue;
            if (astar_closed[ny][nx]) continue;

            /* Blocked by occupied cell (but goal is always reachable if occupied) */
            if (map->cells[ny][nx] == MAP_OCCUPIED && !(nx == gx && ny == gy)) {
                continue;
            }

            uint16_t new_g = astar_g[cy][cx] + 1U;

            if (new_g < astar_g[ny][nx]) {
                astar_g[ny][nx] = new_g;
                astar_parent[ny][nx] = (uint16_t)((uint16_t)cy * MAP_CELLS + (uint16_t)cx);
                int f = (int)new_g + heuristic(nx, ny, gx, gy);
                astar_open_push(nx, ny, f);
            }
        }
    }

    /* Partial path fallback: route to closest-to-goal reachable node */
    if (best_h < heuristic(sx, sy, gx, gy) - 2) {
        return astar_reconstruct(sx, sy, best_x, best_y,
                                  path_x, path_y, max_path);
    }

    return -1;  /* No useful path found */
}

/* ── Frontier exploration ──────────────────────────────────────────────── */

/** Frontier BFS queue */
#define FQ_MAX  512
static int16_t fq_x[FQ_MAX];
static int16_t fq_y[FQ_MAX];
static bool    fq_visited[MAP_CELLS][MAP_CELLS];

static bool map_is_frontier_cell(const Map_t *map, int gx, int gy)
{
    if (map == NULL || !map_in_bounds(gx, gy)) return false;
    if (map->cells[gy][gx] != MAP_FREE) return false;

    int k;
    for (k = 0; k < 4; k++) {
        int ax = gx + (int)neigh_dx[k];
        int ay = gy + (int)neigh_dy[k];
        if (map_in_bounds(ax, ay) && map->cells[ay][ax] == MAP_UNKNOWN) {
            return true;
        }
    }
    return false;
}

static bool map_find_frontier_seed(const Map_t *map,
                                   int robot_gx, int robot_gy,
                                   int *seed_gx, int *seed_gy)
{
    if (map == NULL || seed_gx == NULL || seed_gy == NULL) return false;

    if (map_in_bounds(robot_gx, robot_gy) &&
        map->cells[robot_gy][robot_gx] == MAP_FREE) {
        *seed_gx = robot_gx;
        *seed_gy = robot_gy;
        return true;
    }

    /* Small bounded neighborhood search for a reachable FREE seed. */
    int radius;
    for (radius = 1; radius <= 4; radius++) {
        int dy;
        for (dy = -radius; dy <= radius; dy++) {
            int dx;
            for (dx = -radius; dx <= radius; dx++) {
                int adx = (dx < 0) ? -dx : dx;
                int ady = (dy < 0) ? -dy : dy;
                if ((adx + ady) != radius) continue;

                int gx = robot_gx + dx;
                int gy = robot_gy + dy;
                if (!map_in_bounds(gx, gy)) continue;
                if (map->cells[gy][gx] != MAP_FREE) continue;

                *seed_gx = gx;
                *seed_gy = gy;
                return true;
            }
        }
    }

    return false;
}

/**
 * @brief Find the nearest unexplored frontier from robot position
 *
 * BFS from a reachable seed, considering only FREE cells.
 * A frontier is the first FREE cell found that has a UNKNOWN 4-neighbor.
 */
bool map_find_nearest_frontier(const Map_t *map,
                                int robot_gx, int robot_gy,
                                int *fgx, int *fgy)
{
    if (map == NULL || fgx == NULL || fgy == NULL) return false;

    int seed_gx, seed_gy;
    if (!map_find_frontier_seed(map, robot_gx, robot_gy, &seed_gx, &seed_gy)) {
        return false;
    }

    if (map_is_frontier_cell(map, seed_gx, seed_gy)) {
        *fgx = seed_gx;
        *fgy = seed_gy;
        return true;
    }

    memset(fq_visited, 0, sizeof(fq_visited));

    int head = 0, tail = 0;
    fq_x[tail] = (int16_t)seed_gx;
    fq_y[tail] = (int16_t)seed_gy;
    fq_visited[seed_gy][seed_gx] = true;
    tail++;

    while (head < tail && tail < FQ_MAX) {
        int cx = (int)fq_x[head];
        int cy = (int)fq_y[head];
        head++;

        int n;
        for (n = 0; n < 4; n++) {
            int nx = cx + (int)neigh_dx[n];
            int ny = cy + (int)neigh_dy[n];

            if (!map_in_bounds(nx, ny)) continue;
            if (fq_visited[ny][nx]) continue;
            /* Only traverse FREE cells (not UNKNOWN, not OCCUPIED) */
            if (map->cells[ny][nx] != MAP_FREE) continue;

            fq_visited[ny][nx] = true;

            if (map_is_frontier_cell(map, nx, ny)) {
                *fgx = nx;
                *fgy = ny;
                return true;
            }

            /* Enqueue for further BFS */
            fq_x[tail] = (int16_t)nx;
            fq_y[tail] = (int16_t)ny;
            tail++;
            if (tail >= FQ_MAX) break;
        }
    }

    return false;
}

/* ── Pose correction (90° maze) ────────────────────────────────────────── */

/**
 * @brief Snap heading to the nearest 90° multiple
 */
float map_snap_heading_90(float theta)
{
    /* Normalize to [-π, π] */
    while (theta > M_PI)  theta -= 2.0f * M_PI;
    while (theta < -M_PI) theta += 2.0f * M_PI;

    /* Snap to nearest multiple of π/2 */
    float half_pi = M_PI * 0.5f;
    int quadrant = (int)((theta + half_pi * 0.5f) / half_pi);
    /* Handle negative wrapping */
    if (theta < -half_pi * 0.5f) quadrant--;

    float snapped = (float)quadrant * half_pi;

    /* Clamp to [-π, π] */
    if (snapped > M_PI)       snapped -= 2.0f * M_PI;
    else if (snapped < -M_PI) snapped += 2.0f * M_PI;

    return snapped;
}

/**
 * @brief Correct robot lateral position using wall distance
 *
 * wall_side: +1 = right wall (LiDAR ~90°, CW from forward)
 *           -1 = left wall (LiDAR ~270°)
 *
 * The right-wall direction (in world frame) is θ - 90° = θ - π/2.
 * The left-wall direction is θ + 90° = θ + π/2.
 */
void map_correct_lateral(float *rx, float *ry, float theta,
                          const uint16_t *lidarDist,
                          float wall_dist_m, int wall_side)
{
    if (rx == NULL || ry == NULL || lidarDist == NULL) return;

    /* Select LiDAR index based on wall side */
    int lidar_idx = (wall_side > 0) ? 90 : 270;

    uint16_t d_raw = lidarDist[lidar_idx];
    if (d_raw == 0U || (float)d_raw > 2000.0f || (float)d_raw < 50.0f) {
        return;  /* No valid wall reading */
    }

    float measured_m = (float)d_raw * 0.001f;
    float error_m = wall_dist_m - measured_m;

    /* Clamp correction to prevent large jumps */
    if (error_m > 0.15f)  error_m = 0.15f;
    if (error_m < -0.15f) error_m = -0.15f;

    /*
     * Right wall (LiDAR 90° from forward, CW):
     *   World direction = theta - π/2
     *   Robot needs to move error_m in this direction
     *   (positive error = too close to wall → move away = toward wall_dir)
     *
     *   wall_dir_unit = (cos(θ - π/2), sin(θ - π/2))
     *                 = (sin(θ), -cos(θ))
     *
     * Left wall (LiDAR 270°):
     *   World direction = theta + π/2
     *   wall_dir_unit = (cos(θ + π/2), sin(θ + π/2))
     *                 = (-sin(θ), cos(θ))
     *   But for left wall, positive error means = too close → move away
     *   Away from left wall = toward right = opposite of -sin,cos
     *   Correction = error * (-wall_dir_unit) = error * (sin(θ), -cos(θ))
     *
     * For wall_side=-1 (left), we use the left LiDAR reading but the robot
     * should move to increase distance if too close. The conventional
     * "error" is expected - measured, where positive = need to move toward wall.
     *
     * Simplification: both sides use the same correction formula because:
     *   Right wall: error > 0 → too close → move right (+sin, -cos)
     *   Left wall:  error > 0 → too close → move left (-sin, +cos)
     *               But left wall is the opposite direction, so correction
     *               sign flips. Actually for left, error_m should be
     *               measured - expected (flip sign), which gives:
     *               error_l = measured_m - wall_dist_m = -error
     *               correction = error_l * (-sin, cos) = -error * (-sin, cos)
     *                          = error * (sin, -cos)
     *
     * So both sides reduce to: correction = error * (sin(θ), -cos(θ))
     * where error = wall_dist_m - measured_m
     *
     * Wait — let me re-derive:
     *   Right wall: error_r = wall_dist_m - measured_m
     *     error_r > 0 → too close → robot must move RIGHT (away from wall)
     *     RIGHT direction = (sin(θ), -cos(θ))
     *     correction = error_r * (sin(θ), -cos(θ))
     *
     *   Left wall: error_l = wall_dist_m - measured_m
     *     error_l > 0 → too close → robot must move LEFT (away from wall)
     *     LEFT direction = (-sin(θ), cos(θ))
     *     correction = error_l * (-sin(θ), cos(θ))
     *
     * So for wall_side = +1 (right):
     *   correction = error * (sin(θ), -cos(θ))
     * For wall_side = -1 (left):
     *   correction = error * (-sin(θ), cos(θ))
     */
    /*
     * Correction = -error * wall_direction (right wall dir = (sinθ, -cosθ),
     * left wall dir = (-sinθ, cosθ)).
     *
     * error > 0 (too close) → moves AWAY from wall.
     * error < 0 (too far)  → moves TOWARD wall.
     */
    float corr_x, corr_y;
    if (wall_side > 0) {
        /* Right wall: -error * (sinθ, -cosθ) = (-error*sinθ, error*cosθ) */
        corr_x = -error_m * sinf(theta);
        corr_y =  error_m * cosf(theta);
    } else {
        /* Left wall: -error * (-sinθ, cosθ) = (error*sinθ, -error*cosθ) */
        corr_x =  error_m * sinf(theta);
        corr_y = -error_m * cosf(theta);
    }

    *rx += corr_x;
    *ry += corr_y;
}

/* ── Statistics ────────────────────────────────────────────────────────── */

/**
 * @brief Count cells of a given state in the map
 */
int map_count_cells(const Map_t *map, uint8_t state)
{
    if (map == NULL) return 0;
    int count = 0;
    int gx, gy;
    for (gy = 0; gy < MAP_CELLS; gy++) {
        for (gx = 0; gx < MAP_CELLS; gx++) {
            if (map->cells[gy][gx] == state) count++;
        }
    }
    return count;
}

/**
 * @brief Return percentage of cells that are explored (FREE or OCCUPIED)
 */
float map_explored_percent(const Map_t *map)
{
    if (map == NULL) return 0.0f;
    int total = MAP_CELLS * MAP_CELLS;
    int explored = map_count_cells(map, MAP_FREE) + map_count_cells(map, MAP_OCCUPIED);
    return (float)explored * 100.0f / (float)total;
}
