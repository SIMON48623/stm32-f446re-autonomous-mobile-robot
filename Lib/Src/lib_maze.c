/******************************************************************************
 * @file lib_maze.c
 * @author Yuzhang Wu
 * @brief Fixed 7x7 maze topology + small A* planner.
 *****************************************************************************/

#include "lib_maze.h"
#include <string.h>

#define MAZE_INF_COST       0x7FFF
#define MAZE_NULL_PARENT    0xFF

/*
 * Coordinate convention:
 *   grid(0,0) = start cell
 *   +Y        = north / initial robot heading
 *   +X        = east / robot right at start
 *
 * 7x7 maze topology (verified from field photos 2026-05-27):
 *   Main path (14 steps):
 *   (0,0)->(0,1)->(0,2)->(0,3)->(0,4)->(0,5)->(1,5)->(1,4)
 *        ->(1,3)->(1,2)->(1,1)->(1,0)->(2,0)->(2,1)->(2,2)
 *
 * Exit cell (2,2) is a dead-end: N/E/W are walls, only S is open.
 * Right-side region (x>=3) is redundant branches, not on main path.
 * y=6 row is all walls (unused boundary).
 */
static const uint8_t s_maze[MAZE_CELLS][MAZE_CELLS] = {
    /* y=0 */ { MAZE_DIR_N, MAZE_DIR_N | MAZE_DIR_E, MAZE_DIR_N | MAZE_DIR_W, MAZE_DIR_N | MAZE_DIR_E, MAZE_DIR_N | MAZE_DIR_W | MAZE_DIR_E, MAZE_DIR_N | MAZE_DIR_W | MAZE_DIR_E, MAZE_DIR_N | MAZE_DIR_W },
    /* y=1 */ { MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_N | MAZE_DIR_S | MAZE_DIR_E, MAZE_DIR_S | MAZE_DIR_W | MAZE_DIR_E, MAZE_DIR_N | MAZE_DIR_S | MAZE_DIR_W, MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_N | MAZE_DIR_S },
    /* y=2 */ { MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_S, 0, MAZE_DIR_N | MAZE_DIR_S | MAZE_DIR_E, MAZE_DIR_S | MAZE_DIR_W | MAZE_DIR_E, MAZE_DIR_S | MAZE_DIR_W },
    /* y=3 */ { MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_N | MAZE_DIR_S, 0, MAZE_DIR_N | MAZE_DIR_E, MAZE_DIR_S | MAZE_DIR_W, 0, MAZE_DIR_N | MAZE_DIR_S },
    /* y=4 */ { MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_N, MAZE_DIR_N | MAZE_DIR_S, MAZE_DIR_S, 0, MAZE_DIR_N | MAZE_DIR_S },
    /* y=5 */ { MAZE_DIR_S | MAZE_DIR_E, MAZE_DIR_S | MAZE_DIR_W, MAZE_DIR_S | MAZE_DIR_E, MAZE_DIR_S | MAZE_DIR_W | MAZE_DIR_E, MAZE_DIR_S | MAZE_DIR_W | MAZE_DIR_E, MAZE_DIR_W | MAZE_DIR_E, MAZE_DIR_S | MAZE_DIR_W },
    /* y=6 */ { 0, 0, 0, 0, 0, 0, 0 }
};

static int maze_abs(int v)
{
    return (v < 0) ? -v : v;
}

static int maze_heuristic(int ax, int ay, int bx, int by)
{
    return maze_abs(ax - bx) + maze_abs(ay - by);
}

static uint8_t maze_pack_parent(int gx, int gy)
{
    return (uint8_t)(gy * MAZE_CELLS + gx);
}

static void maze_unpack_parent(uint8_t p, int *gx, int *gy)
{
    *gx = (int)(p % MAZE_CELLS);
    *gy = (int)(p / MAZE_CELLS);
}

static uint8_t maze_opposite_dir(uint8_t dir)
{
    switch (dir) {
    case MAZE_DIR_N: return MAZE_DIR_S;
    case MAZE_DIR_E: return MAZE_DIR_W;
    case MAZE_DIR_S: return MAZE_DIR_N;
    case MAZE_DIR_W: return MAZE_DIR_E;
    default:         return 0;
    }
}

bool maze_in_bounds(int gx, int gy)
{
    return (gx >= 0 && gx < MAZE_CELLS && gy >= 0 && gy < MAZE_CELLS);
}

uint8_t maze_cell_flags(int gx, int gy)
{
    if (!maze_in_bounds(gx, gy)) {
        return 0;
    }
    return s_maze[gy][gx];
}

bool maze_is_open(int gx, int gy, uint8_t dir)
{
    int nx = gx;
    int ny = gy;

    if (!maze_in_bounds(gx, gy)) {
        return false;
    }

    if ((s_maze[gy][gx] & dir) == 0U) {
        return false;
    }

    switch (dir) {
    case MAZE_DIR_N: ny++; break;
    case MAZE_DIR_E: nx++; break;
    case MAZE_DIR_S: ny--; break;
    case MAZE_DIR_W: nx--; break;
    default: return false;
    }

    if (!maze_in_bounds(nx, ny)) {
        return false;
    }
    return ((s_maze[ny][nx] & maze_opposite_dir(dir)) != 0U);
}

void maze_world_to_grid(float wx, float wy, int *gx, int *gy)
{
    int ix = (int)(wx / MAZE_CELL_SIZE_M);
    int iy = (int)(wy / MAZE_CELL_SIZE_M);

    if (ix < 0) ix = 0; else if (ix >= MAZE_CELLS) ix = MAZE_CELLS - 1;
    if (iy < 0) iy = 0; else if (iy >= MAZE_CELLS) iy = MAZE_CELLS - 1;

    if (gx != 0) *gx = ix;
    if (gy != 0) *gy = iy;
}

void maze_grid_to_world(int gx, int gy, float *wx, float *wy)
{
    if (gx < 0) gx = 0; else if (gx >= MAZE_CELLS) gx = MAZE_CELLS - 1;
    if (gy < 0) gy = 0; else if (gy >= MAZE_CELLS) gy = MAZE_CELLS - 1;

    if (wx != 0) *wx = (float)gx * MAZE_CELL_SIZE_M;
    if (wy != 0) *wy = (float)gy * MAZE_CELL_SIZE_M;
}

static int maze_reconstruct_path(const uint8_t parent[MAZE_CELLS][MAZE_CELLS],
                                 int sx, int sy, int gx, int gy,
                                 int *path_x, int *path_y, int max_path)
{
    int tmp_x[MAZE_MAX_PATH];
    int tmp_y[MAZE_MAX_PATH];
    int len = 0;
    int cx = gx;
    int cy = gy;

    while (!(cx == sx && cy == sy)) {
        if (len >= MAZE_MAX_PATH) {
            return -1;
        }
        tmp_x[len] = cx;
        tmp_y[len] = cy;
        len++;

        uint8_t p = parent[cy][cx];
        if (p == MAZE_NULL_PARENT) {
            return -1;
        }
        maze_unpack_parent(p, &cx, &cy);
    }

    if (len >= MAZE_MAX_PATH || len + 1 > max_path) {
        return -1;
    }

    tmp_x[len] = sx;
    tmp_y[len] = sy;
    len++;

    for (int i = 0; i < len; i++) {
        path_x[i] = tmp_x[len - 1 - i];
        path_y[i] = tmp_y[len - 1 - i];
    }
    return len;
}

int maze_astar_find(int sx, int sy, int gx, int gy,
                    int *path_x, int *path_y, int max_path)
{
    uint16_t g_score[MAZE_CELLS][MAZE_CELLS];
    uint8_t parent[MAZE_CELLS][MAZE_CELLS];
    bool closed[MAZE_CELLS][MAZE_CELLS];
    bool open[MAZE_CELLS][MAZE_CELLS];

    if (!maze_in_bounds(sx, sy) || !maze_in_bounds(gx, gy) ||
        path_x == 0 || path_y == 0 || max_path <= 0) {
        return -1;
    }

    for (int y = 0; y < MAZE_CELLS; y++) {
        for (int x = 0; x < MAZE_CELLS; x++) {
            g_score[y][x] = MAZE_INF_COST;
            parent[y][x] = MAZE_NULL_PARENT;
            closed[y][x] = false;
            open[y][x] = false;
        }
    }

    g_score[sy][sx] = 0;
    open[sy][sx] = true;

    for (;;) {
        int best_x = -1;
        int best_y = -1;
        int best_f = MAZE_INF_COST;

        for (int y = 0; y < MAZE_CELLS; y++) {
            for (int x = 0; x < MAZE_CELLS; x++) {
                if (!open[y][x] || closed[y][x]) continue;
                int f = (int)g_score[y][x] + maze_heuristic(x, y, gx, gy);
                if (f < best_f) {
                    best_f = f;
                    best_x = x;
                    best_y = y;
                }
            }
        }

        if (best_x < 0) {
            return -1;
        }

        if (best_x == gx && best_y == gy) {
            return maze_reconstruct_path(parent, sx, sy, gx, gy,
                                         path_x, path_y, max_path);
        }

        open[best_y][best_x] = false;
        closed[best_y][best_x] = true;

        static const int dx[4] = { 0, 1, 0, -1 };
        static const int dy[4] = { 1, 0, -1, 0 };
        static const uint8_t dir[4] = {
            MAZE_DIR_N, MAZE_DIR_E, MAZE_DIR_S, MAZE_DIR_W
        };

        for (int i = 0; i < 4; i++) {
            if (!maze_is_open(best_x, best_y, dir[i])) continue;

            int nx = best_x + dx[i];
            int ny = best_y + dy[i];
            if (!maze_in_bounds(nx, ny) || closed[ny][nx]) continue;

            uint16_t ng = (uint16_t)(g_score[best_y][best_x] + 1U);
            if (ng < g_score[ny][nx]) {
                g_score[ny][nx] = ng;
                parent[ny][nx] = maze_pack_parent(best_x, best_y);
                open[ny][nx] = true;
            }
        }
    }
}
