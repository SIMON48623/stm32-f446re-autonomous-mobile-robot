/******************************************************************************
 * @file lib_maze.h
 * @author Yuzhang Wu
 * @brief Fixed 7x7 maze topology + small A* planner.
 *****************************************************************************/

#ifndef LIB_MAZE_H
#define LIB_MAZE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define MAZE_CELLS          7
#define MAZE_CELL_SIZE_M    0.70f

#define MAZE_DIR_N          (1U << 0)
#define MAZE_DIR_E          (1U << 1)
#define MAZE_DIR_S          (1U << 2)
#define MAZE_DIR_W          (1U << 3)

#define MAZE_START_GX       0
#define MAZE_START_GY       0

/* V0 from field photo: center dead-end, entered from the south. */
#define MAZE_EXIT_GX        2
#define MAZE_EXIT_GY        2

#define MAZE_MAX_PATH       (MAZE_CELLS * MAZE_CELLS)

bool maze_in_bounds(int gx, int gy);
uint8_t maze_cell_flags(int gx, int gy);
bool maze_is_open(int gx, int gy, uint8_t dir);

void maze_world_to_grid(float wx, float wy, int *gx, int *gy);
void maze_grid_to_world(int gx, int gy, float *wx, float *wy);

int maze_astar_find(int sx, int sy, int gx, int gy,
                    int *path_x, int *path_y, int max_path);

#ifdef __cplusplus
}
#endif

#endif /* LIB_MAZE_H */
