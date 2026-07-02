/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file lib_map.h
 *
 * @author Yuzhang Wu
 *
 * @brief Lightweight Occupancy Grid Map (OGM) + A* + Frontier Exploration
 *        Exploits the 90° maze constraint for trivial scan matching and
 *        discrete pose correction. Designed for STM32F446RE:
 *        OGM = 1225 bytes, A* work = ~7KB static, negligible CPU.
 *
 * @version V1.0 2026-5-21
 *
 *****************************************************************************/

#ifndef LIB_MAP_H
#define LIB_MAP_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/

/** @brief Maze physical size (meters) — 3.5m × 3.5m */
#define MAP_SIZE_M          3.5f

/** @brief Grid resolution (meters per cell) — 10cm */
#define MAP_RES_M           0.10f

/** @brief Number of cells per side — 35 × 35 = 1225 cells */
#define MAP_CELLS           35

/** @brief Cell state: unexplored */
#define MAP_UNKNOWN         0

/** @brief Cell state: known free space */
#define MAP_FREE            1

/** @brief Cell state: occupied (wall / obstacle) */
#define MAP_OCCUPIED        2

/** @brief Maximum LiDAR range for map update (meters) — ignore beyond */
#define MAP_MAX_RANGE_M     2.5f

/** @brief A* maximum open-list size */
#define ASTAR_MAX_OPEN      1024

/** @brief A* maximum path waypoints */
#define ASTAR_MAX_PATH      128

/** @brief A* sentinel for "no parent" */
#define ASTAR_NULL_PARENT   0xFFFF

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Occupancy Grid Map handle
 * @note  Grid origin: cell[0][0] = (origin_x_m, origin_y_m) in world frame.
 *        X increases east (right), Y increases north (forward).
 */
typedef struct {
    uint8_t cells[MAP_CELLS][MAP_CELLS];  /**< Grid: [gy][gx], row-major (Y then X) */
    float   origin_x_m;                   /**< World X of cell[0][0] (meters) */
    float   origin_y_m;                   /**< World Y of cell[0][0] (meters) */
} Map_t;

/* Exported functions --------------------------------------------------------*/

/* ── Lifecycle ─────────────────────────────────────────────────────────── */

/**
 * @brief Initialize map to all UNKNOWN
 * @param[out] map        : Map handle
 * @param[in]  origin_x_m : World X coordinate of grid cell (0,0)
 * @param[in]  origin_y_m : World Y coordinate of grid cell (0,0)
 */
void map_init(Map_t *map, float origin_x_m, float origin_y_m);

/* ── Coordinate conversion ─────────────────────────────────────────────── */

/**
 * @brief Convert world coordinates to grid indices
 * @return Grid cell (gx, gy). Clamped to map bounds.
 */
void map_world_to_grid(const Map_t *map, float wx, float wy, int *gx, int *gy);

/**
 * @brief Convert grid indices to world coordinates (cell center)
 */
void map_grid_to_world(const Map_t *map, int gx, int gy, float *wx, float *wy);

/** @brief Check if grid coordinates are within map bounds */
bool map_in_bounds(int gx, int gy);

/* ── Map update ────────────────────────────────────────────────────────── */

/**
 * @brief Update OGM from a single LiDAR scan using simplified ray casting
 * @param[in,out] map        : Map to update
 * @param[in]     rx, ry     : Robot position in world frame (meters)
 * @param[in]     rtheta     : Robot heading (radians, CCW from +X)
 * @param[in]     lidarDist  : 360 LiDAR distances (mm, index 0=forward, CW)
 * @param[in]     downsample : Process every Nth beam (4 → 90 beams, 8 → 45)
 * @note  Marks traversed cells as FREE, endpoint as OCCUPIED.
 *        Skips beams with distance > MAP_MAX_RANGE_M or zero.
 */
void map_update_scan(Map_t *map, float rx, float ry, float rtheta,
                     const uint16_t *lidarDist, int downsample);

/* ── A* pathfinding ────────────────────────────────────────────────────── */

/**
 * @brief Find shortest path on the OGM grid using A*
 * @param[in]  map      : Map handle
 * @param[in]  sx, sy   : Start grid coordinates
 * @param[in]  gx, gy   : Goal grid coordinates
 * @param[out] path_x   : Output path X coordinates (grid)
 * @param[out] path_y   : Output path Y coordinates (grid)
 * @param[in]  max_path : Maximum path length (≥ ASTAR_MAX_PATH)
 * @return Number of waypoints (≥0), or -1 if no path found
 * @note  4-connectivity, Manhattan heuristic (consistent for grid maze).
 *        Path includes both start and goal cells.
 *        Static work arrays (~7KB) — not re-entrant, single caller safe.
 */
int map_astar_find(const Map_t *map,
                   int sx, int sy, int gx, int gy,
                   int *path_x, int *path_y, int max_path);

/* ── Frontier exploration ──────────────────────────────────────────────── */

/**
 * @brief Find the nearest unexplored frontier from robot position
 * @param[in]  map        : Map handle
 * @param[in]  robot_gx   : Robot grid X
 * @param[in]  robot_gy   : Robot grid Y
 * @param[out] fgx, fgy   : Frontier cell grid coordinates
 * @return true if a frontier was found
 * @note  A "frontier" is a FREE cell adjacent (4-way) to any UNKNOWN cell.
 *        Uses BFS from robot position, returns the closest one.
 */
bool map_find_nearest_frontier(const Map_t *map,
                                int robot_gx, int robot_gy,
                                int *fgx, int *fgy);

/* ── Pose correction (90° maze) ────────────────────────────────────────── */

/**
 * @brief Snap heading to the nearest 90° multiple
 * @param[in] theta : Heading in radians
 * @return Snapped heading in [-π, π]
 */
float map_snap_heading_90(float theta);

/**
 * @brief Correct robot cross-track (lateral) position using wall distance
 * @param[in,out] rx, ry      : Robot position (meters) — corrected in-place
 * @param[in]     theta       : Robot heading (radians, CCW from +X)
 * @param[in]     lidarDist   : 360 LiDAR distances (mm)
 * @param[in]     wall_dist_m : Expected wall distance in meters
 * @param[in]     wall_side   : +1 = right wall (LiDAR ~90°), -1 = left (~270°)
 * @note  Only corrects when wall is clearly visible (valid distance < 2m).
 *        Uses the right-wall reading (LiDAR 90°) or left-wall (LiDAR 270°).
 */
void map_correct_lateral(float *rx, float *ry, float theta,
                          const uint16_t *lidarDist,
                          float wall_dist_m, int wall_side);

/* ── Statistics ────────────────────────────────────────────────────────── */

/** @brief Count cells of a given state in the map */
int map_count_cells(const Map_t *map, uint8_t state);

/** @brief Return percentage of cells that are explored (FREE or OCCUPIED) */
float map_explored_percent(const Map_t *map);

#ifdef __cplusplus
}
#endif

#endif /* LIB_MAP_H */
