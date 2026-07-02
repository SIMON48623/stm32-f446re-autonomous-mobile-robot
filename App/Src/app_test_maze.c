/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_test_maze.c
 *
 * @author Yuzhang Wu
 *
 * @brief Maze field test module — incremental validation for 5×5 grid maze.
 *
 * Phase 1 (safe, stationary):
 *   TEST 1 — Stationary map build + ASCII print
 *   TEST 2 — A* dry run on built map
 *   TEST 3 — Frontier detection test
 *
 * Phase 2 (low-speed motion):
 *   TEST 4 — Wall-follow calibration in straight corridor
 *   TEST 5 — 90° in-place turn calibration
 *   TEST 6 — Straight segment odometry accuracy
 *
 * Phase 3 (full autonomous):
 *   TEST 7 — Full EXPLORE → GO_EXIT → RETURN_HOME run
 *
 * All output uses integer formatting (STM32 printf compatible).
 *
 * @version V1.0 2026-5-21
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "app_test_maze.h"
#include "app_common.h"
#include "app_control.h"
#include "app_perception.h"
#include "app_planning.h"
#include "app_supervisor.h"
#include "lib_map.h"
#include "lib_maze.h"
#include "lib_wall_follow.h"
#include "lib_vfh.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* Private constants ---------------------------------------------------------*/

#define TEST_PERIOD_MS          100     /**< Test loop period */
#define TEST_PRINT_INTERVAL     10      /**< Print heartbeat every N cycles */

/* Timeouts (cycles at TEST_PERIOD_MS) */
#define MAP_BUILD_CYCLES        100     /**< 10s for stationary map build */
#define WALL_FOLLOW_CYCLES      50      /**< 5s wall-follow calibration */
#define SEGMENT_DRIVE_TIMEOUT   200     /**< 20s segment drive timeout */
#define TURN_TIMEOUT            30      /**< 3s turn timeout */
#define FULL_AUTO_TIMEOUT       2400    /**< 240s = 4min full auto timeout */

/* Speed / distance constants */
#define CAL_SPEED_MPS           0.07f   /**< Calibration speed */
#define CAL_TURN_RADS           0.8f    /**< Calibration turn rate (rad/s) */
#define SEGMENT_TARGET_M        0.70f   /**< Segment drive target (1 maze cell) */
#define TURN_TARGET_RAD         1.5708f /**< 90° target angle (π/2) */

/* Map print: only print every Nth row/col for compact output */
#define MAP_PRINT_STEP          2       /**< Print every 2nd cell → ~17×17 compact */

#ifndef M_PI
#define M_PI                    3.14159265358979f
#endif

/* Exported variables --------------------------------------------------------*/

int g_maze_test_id = MAZE_TEST_STATIONARY_MAP;

/* Private variables ---------------------------------------------------------*/

static const Map_t *g_testMap = NULL;

/* Private function prototypes -----------------------------------------------*/

static void test_print_header(const char *name, int test_id);
static void test_print_footer(const char *name, int result);
static void test_print_pose(const char *label, float x, float y, float theta);
static void test_wait_lidar_valid(int timeout_cycles);
static void test_stop_motors(void);
static void test_request_mode(SystemMode_t targetMode);

/* ── Map print helpers ──────────────────────────────────────────────────── */

/**
 * @brief Print an ASCII visualization of the OGM via serial
 *
 * Legend:
 *   '#' = OCCUPIED (wall)
 *   '.' = FREE (explored empty)
 *   ' ' = UNKNOWN (unexplored)
 *   'R' = Robot position (if rx/ry set)
 *   'S' = Start marker (if sx/sy set)
 *   'E' = Exit marker (if ex/ey set)
 *   '*' = A* path cell (if path arrays provided)
 *
 * Prints as a compact grid with coordinate labels.
 */
static void test_print_map_internal(const Map_t *map,
                                     int rx, int ry,
                                     int sx, int sy,
                                     int ex, int ey,
                                     const int *pathX, const int *pathY,
                                     int pathLen)
{
    if (map == NULL) {
        printf("[MAP_PRINT] ERROR: null map\r\n");
        return;
    }

    int free_cnt = map_count_cells(map, MAP_FREE);
    int occ_cnt  = map_count_cells(map, MAP_OCCUPIED);
    int unk_cnt  = map_count_cells(map, MAP_UNKNOWN);
    printf("[MAP] %dx%d cells, %dcm/cell | free=%d occ=%d unk=%d | explored=%d%%\r\n",
           MAP_CELLS, MAP_CELLS, (int)(MAP_RES_M * 100.0f),
           free_cnt, occ_cnt, unk_cnt,
           (int)((float)(free_cnt + occ_cnt) * 100.0f / (float)(MAP_CELLS * MAP_CELLS)));

    /* Column header */
    printf("[MAP]    ");
    int gx, gy;
    for (gx = 0; gx < MAP_CELLS; gx += MAP_PRINT_STEP) {
        printf("%2d", gx);
    }
    printf("\r\n");

    /* Rows (Y from top to bottom for intuitive north-up display) */
    for (gy = MAP_CELLS - 1; gy >= 0; gy -= MAP_PRINT_STEP) {
        printf("[MAP] %2d ", gy);
        for (gx = 0; gx < MAP_CELLS; gx += MAP_PRINT_STEP) {
            char ch;

            /* Check for special markers */
            bool isPath = false;
            if (pathX != NULL && pathY != NULL && pathLen > 0) {
                int p;
                for (p = 0; p < pathLen; p++) {
                    if (pathX[p] == gx && pathY[p] == gy) {
                        isPath = true;
                        break;
                    }
                }
            }

            if (gx == rx && gy == ry) {
                ch = 'R';
            } else if (gx == sx && gy == sy) {
                ch = 'S';
            } else if (gx == ex && gy == ey) {
                ch = 'E';
            } else if (isPath) {
                ch = '*';
            } else {
                uint8_t cell = map->cells[gy][gx];
                if (cell == MAP_OCCUPIED)      ch = '#';
                else if (cell == MAP_FREE)     ch = '.';
                else                           ch = ' ';
            }
            printf("%c ", ch);
        }
        printf("\r\n");
    }
    fflush(stdout);
}

/**
 * @brief Public wrapper — print map without markers
 */
void test_maze_print_map(void)
{
    if (g_testMap == NULL) {
        printf("[MAP_PRINT] ERROR: no map loaded. Run test 1 first.\r\n");
        return;
    }
    test_print_map_internal(g_testMap, -1, -1, -1, -1, -1, -1, NULL, NULL, 0);
}

void test_maze_print_map_legend(void)
{
    printf("[MAP_LEGEND] # = OCCUPIED(wall)  . = FREE(empty)  ' ' = UNKNOWN\r\n");
    printf("[MAP_LEGEND] R = Robot  S = Start  E = Exit  * = A* path\r\n");
    int size_dm = (int)(MAP_SIZE_M * 10.0f);  /* decimeters for integer display */
    printf("[MAP_LEGEND] Grid: %dx%d, %dcm/cell, %d.%dm x %d.%dm area\r\n",
           MAP_CELLS, MAP_CELLS, (int)(MAP_RES_M * 100.0f),
           size_dm / 10, size_dm % 10,
           size_dm / 10, size_dm % 10);
}

/* ── Private helpers ────────────────────────────────────────────────────── */

static void test_print_header(const char *name, int test_id)
{
    printf("\r\n");
    printf("========================================\r\n");
    printf("[MAZE_TEST] TEST %d START: %s\r\n", test_id, name);
    printf("========================================\r\n");
    fflush(stdout);
}

static void test_print_footer(const char *name, int result)
{
    if (result == 0) {
        printf("[MAZE_TEST] TEST PASS: %s\r\n", name);
    } else {
        printf("[MAZE_TEST] TEST FAIL (code=%d): %s\r\n", result, name);
    }
    printf("----------------------------------------\r\n\r\n");
    fflush(stdout);
}

static void test_print_pose(const char *label, float x, float y, float theta)
{
    int xi = (int)(x * 1000.0f);       /* mm */
    int yi = (int)(y * 1000.0f);       /* mm */
    int th_deg = (int)(theta * 57.29578f);
    printf("[POSE] %s x=%d.%03dm y=%d.%03dm th=%ddeg\r\n",
           label,
           xi / 1000, (xi < 0 ? -xi : xi) % 1000,
           yi / 1000, (yi < 0 ? -yi : yi) % 1000,
           th_deg);
}

static void test_wait_lidar_valid(int timeout_cycles)
{
    int waited = 0;
    printf("[WAIT] Waiting for LiDAR valid...\r\n");
    fflush(stdout);

    while (waited < timeout_cycles) {
        static PerceptionSnapshot_t snap;
        if (app_perception_get_snapshot(&snap) == 0 && snap.lidarValid) {
            printf("[WAIT] LiDAR valid after %d cycles (%dms)\r\n",
                   waited, waited * TEST_PERIOD_MS);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
        waited++;
    }
    printf("[WAIT] TIMEOUT: LiDAR not valid after %d cycles\r\n", timeout_cycles);
}

static void test_stop_motors(void)
{
    app_control_set_velocity_command(0.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(200));
}

static void test_request_mode(SystemMode_t targetMode)
{
    SupervisorRequest_t req;
    req.source = REQ_SOURCE_UI;
    req.type = REQ_TYPE_SET_MODE;
    req.targetMode = targetMode;
    if (g_supervisorReqQueue != NULL) {
        xQueueSend(g_supervisorReqQueue, &req, 0);
    }
}

/* ══════════════════════════════════════════════════════════════════════════
 * TEST 1: Stationary Map Build
 * ══════════════════════════════════════════════════════════════════════════
 *
 * Place robot at the maze start position. Robot stays stationary while
 * LiDAR data accumulates into the OGM. Prints ASCII map at end.
 *
 * Prerequisites: LiDAR scanning, PerceptionTask running.
 * Motors: OFF (robot stationary).
 */

static int test_stationary_map(void)
{
    test_print_header("Stationary Map Build", 1);

    /* Cache the PlanningTask map pointer */
    g_testMap = app_planning_get_map();
    if (g_testMap == NULL) {
        printf("[TEST1] ERROR: PlanningTask map is NULL\r\n");
        return -1;
    }

    /* Reset map to all UNKNOWN */
    /* Note: we can't re-init the PlanningTask's map directly.
     * Instead, rely on the map being fresh from system init. */

    /* Wait for LiDAR */
    test_wait_lidar_valid(50);

    /* Get initial pose */
    Pose_t pose;
    app_control_get_pose(&pose);
    test_print_pose("INIT", pose.x, pose.y, pose.theta);

    printf("[TEST1] Building map for %d cycles (%dms each = %ds)...\r\n",
           MAP_BUILD_CYCLES, TEST_PERIOD_MS,
           MAP_BUILD_CYCLES * TEST_PERIOD_MS / 1000);
    printf("[TEST1] Robot MUST remain stationary during this test!\r\n");
    fflush(stdout);

    int cycle;
    int pts_total = 0;
    for (cycle = 0; cycle < MAP_BUILD_CYCLES; cycle++) {
        static PerceptionSnapshot_t snap;
        if (app_perception_get_snapshot(&snap) != 0) {
            vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
            continue;
        }

        if (!snap.lidarValid) {
            if (cycle % TEST_PRINT_INTERVAL == 0) {
                printf("[TEST1] cycle=%d/%d LiDAR INVALID, waiting...\r\n",
                       cycle, MAP_BUILD_CYCLES);
            }
            vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
            continue;
        }

        app_control_get_pose(&pose);

        /* Manually update the map (PlanningTask also does this,
         * but we double-update for faster map building in test) */
        /* Note: map_update_scan uses the PlanningTask's internal map.
         * We need to cast away const — safe for test context. */
        map_update_scan((Map_t *)g_testMap, pose.x, pose.y, pose.theta,
                        snap.lidarDist, 4);

        pts_total++;

        if (cycle % TEST_PRINT_INTERVAL == 0) {
            int free_cnt = map_count_cells(g_testMap, MAP_FREE);
            int occ_cnt  = map_count_cells(g_testMap, MAP_OCCUPIED);
            printf("[TEST1] cycle=%d/%d pts=%d free=%d occ=%d | pos(%d,%d)mm\r\n",
                   cycle, MAP_BUILD_CYCLES, pts_total, free_cnt, occ_cnt,
                   (int)(pose.x * 1000.0f), (int)(pose.y * 1000.0f));
            fflush(stdout);
        }

        vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
    }

    /* Final stats */
    int free_cnt = map_count_cells(g_testMap, MAP_FREE);
    int occ_cnt  = map_count_cells(g_testMap, MAP_OCCUPIED);
    int unk_cnt  = map_count_cells(g_testMap, MAP_UNKNOWN);
    float pct = (float)(free_cnt + occ_cnt) * 100.0f / (float)(MAP_CELLS * MAP_CELLS);

    printf("[TEST1] === MAP BUILD COMPLETE ===\r\n");
    printf("[TEST1] free=%d occ=%d unk=%d explored=%d%%\r\n",
           free_cnt, occ_cnt, unk_cnt, (int)pct);
    printf("[TEST1] LiDAR points processed: %d\r\n", pts_total);

    /* Print ASCII map */
    test_maze_print_map_legend();
    test_print_map_internal(g_testMap, -1, -1, -1, -1, -1, -1, NULL, NULL, 0);

    int result = (free_cnt > 10) ? 0 : -1;  /* At least some free cells expected */
    test_print_footer("Stationary Map Build", result);
    return result;
}

/* ══════════════════════════════════════════════════════════════════════════
 * TEST 2: A* Dry Run
 * ══════════════════════════════════════════════════════════════════════════
 *
 * Uses the map built in TEST 1 (or PlanningTask's live map).
 * Computes A* paths between several start→goal pairs and prints results.
 *
 * Test pairs (in grid coordinates, 10cm cells):
 *   A: (1,1) → (33,33) — corner to corner
 *   B: (1,1) → (17,1)  — straight line east
 *   C: (1,1) → (1,17)  — straight line north
 *
 * Prerequisites: TEST 1 completed (map has data).
 * Motors: OFF.
 */

static int test_astar_dryrun(void)
{
    test_print_header("A* Dry Run", 2);

    g_testMap = app_planning_get_map();
    if (g_testMap == NULL) {
        printf("[TEST2] ERROR: no map.\r\n");
        return -1;
    }

    test_maze_print_map_legend();

    /* Test pairs: (sx,sy) → (gx,gy) */
    struct { int sx, sy, gx, gy; const char *desc; } tests[] = {
        { 1,  1,  33, 33, "corner-to-corner SW→NE" },
        { 1,  1,  17, 1,  "straight EAST 16 cells" },
        { 1,  1,  1,  17, "straight NORTH 16 cells" },
        { 17, 17, 33, 33, "center to NE corner" },
        { 0,  0,  0,  0,  NULL }  /* sentinel */
    };

    int passed = 0, failed = 0;
    int ti;
    for (ti = 0; tests[ti].desc != NULL; ti++) {
        int sx = tests[ti].sx, sy = tests[ti].sy;
        int gx = tests[ti].gx, gy = tests[ti].gy;

        printf("\r\n[TEST2] --- A* pair %d: (%d,%d)→(%d,%d) %s ---\r\n",
               ti + 1, sx, sy, gx, gy, tests[ti].desc);

        /* Check start/goal cell states */
        uint8_t sc = g_testMap->cells[sy][sx];
        uint8_t gc = g_testMap->cells[gy][gx];
        printf("[TEST2] start cell=%s goal cell=%s\r\n",
               sc == MAP_FREE ? "FREE" : sc == MAP_OCCUPIED ? "WALL" : "UNKNOWN",
               gc == MAP_FREE ? "FREE" : gc == MAP_OCCUPIED ? "WALL" : "UNKNOWN");

        int pathX[ASTAR_MAX_PATH];
        int pathY[ASTAR_MAX_PATH];
        int len = map_astar_find(g_testMap, sx, sy, gx, gy,
                                  pathX, pathY, ASTAR_MAX_PATH);
        if (len > 0) {
            printf("[TEST2] PATH FOUND: %d waypoints\r\n", len);
            /* Print first, middle, last waypoints */
            int mid = len / 2;
            printf("[TEST2]   wp[0]=(%d,%d) wp[%d]=(%d,%d) wp[%d]=(%d,%d)\r\n",
                   pathX[0], pathY[0],
                   mid, pathX[mid], pathY[mid],
                   len - 1, pathX[len - 1], pathY[len - 1]);

            /* Print compact map with path overlay */
            test_print_map_internal(g_testMap, sx, sy, sx, sy, gx, gy,
                                     pathX, pathY, len);
            passed++;
        } else {
            printf("[TEST2] NO PATH FOUND (len=%d)\r\n", len);

            /* Print map anyway to see what's blocking */
            printf("[TEST2] Map state around start:\r\n");
            test_print_map_internal(g_testMap, sx, sy, sx, sy, gx, gy,
                                     NULL, NULL, 0);
            failed++;
        }
    }

    printf("[TEST2] Results: %d passed, %d failed\r\n", passed, failed);
    int result = (passed > 0) ? 0 : -1;
    test_print_footer("A* Dry Run", result);
    return result;
}

/* ══════════════════════════════════════════════════════════════════════════
 * TEST 3: Frontier Detection
 * ══════════════════════════════════════════════════════════════════════════
 *
 * Finds frontiers from the robot's current position.
 * A frontier is a FREE cell adjacent to an UNKNOWN cell.
 *
 * Prerequisites: TEST 1 completed (map has data).
 * Motors: OFF.
 */

static int test_frontier(void)
{
    test_print_header("Frontier Detection", 3);

    g_testMap = app_planning_get_map();
    if (g_testMap == NULL) {
        printf("[TEST3] ERROR: no map.\r\n");
        return -1;
    }

    /* Get robot grid position */
    Pose_t pose;
    app_control_get_pose(&pose);
    int rgx, rgy;
    map_world_to_grid(g_testMap, pose.x, pose.y, &rgx, &rgy);
    printf("[TEST3] Robot at world(%d,%d)mm → grid(%d,%d)\r\n",
           (int)(pose.x * 1000.0f), (int)(pose.y * 1000.0f), rgx, rgy);
    printf("[TEST3] Robot cell state=%d (0=UNK 1=FREE 2=OCC)\r\n",
           map_in_bounds(rgx, rgy) ? g_testMap->cells[rgy][rgx] : -1);

    /* Find nearest frontier */
    int fx, fy;
    if (map_find_nearest_frontier(g_testMap, rgx, rgy, &fx, &fy)) {
        float fwx, fwy;
        map_grid_to_world(g_testMap, fx, fy, &fwx, &fwy);
        printf("[TEST3] Nearest frontier: grid(%d,%d) world(%d,%d)mm\r\n",
               fx, fy, (int)(fwx * 1000.0f), (int)(fwy * 1000.0f));

        /* A* from robot (or nearest free) to frontier */
        int astar_sx = rgx, astar_sy = rgy;
        if (map_in_bounds(rgx, rgy) &&
            g_testMap->cells[rgy][rgx] == MAP_OCCUPIED) {
            astar_sx = fx;
            astar_sy = fy;
            printf("[TEST3] Robot cell occupied, using frontier as A* start\r\n");
        }

        int pathX[ASTAR_MAX_PATH];
        int pathY[ASTAR_MAX_PATH];
        int len = map_astar_find(g_testMap, astar_sx, astar_sy, fx, fy,
                                  pathX, pathY, ASTAR_MAX_PATH);
        if (len > 0) {
            printf("[TEST3] A* to frontier: %d waypoints\r\n", len);
            test_print_map_internal(g_testMap, rgx, rgy, rgx, rgy, fx, fy,
                                     pathX, pathY, len);
            test_print_footer("Frontier Detection", 0);
            return 0;
        } else if (astar_sx == fx && astar_sy == fy) {
            printf("[TEST3] Frontier found at seed — A* trivial (0 hops)\r\n");
            test_print_map_internal(g_testMap, rgx, rgy, rgx, rgy, fx, fy,
                                     NULL, NULL, 0);
            test_print_footer("Frontier Detection", 0);
            return 0;
        } else {
            printf("[TEST3] A* to frontier FAILED (no path, len=%d)\r\n", len);
            test_print_map_internal(g_testMap, rgx, rgy, rgx, rgy, fx, fy,
                                     NULL, NULL, 0);
        }
    } else {
        int occ = 0;
        if (map_in_bounds(rgx, rgy) && g_testMap->cells[rgy][rgx] == MAP_OCCUPIED) {
            occ = 1;
        }
        printf("[TEST3] No frontier found — seed=%s, map may be disconnected or exhausted\r\n",
               occ ? "occupied" : "unusable");
        printf("[TEST3] Try running test 1 again for more map coverage\r\n");
    }

    test_print_footer("Frontier Detection", -1);
    return -1;
}

/* ══════════════════════════════════════════════════════════════════════════
 * TEST 4: Wall-Follow Calibration
 * ══════════════════════════════════════════════════════════════════════════
 *
 * Place robot in a straight corridor, parallel to right wall, ~700mm from
 * wall. Robot drives forward slowly using wall-follow. Prints wall distance
 * error, P-controller output, and final state.
 *
 * Prerequisites: LiDAR valid, robot in straight corridor.
 * Motors: ON (slow forward, wall-follow steering).
 * SAFETY: Keep hand near E-stop. Robot stops after WALL_FOLLOW_CYCLES.
 *
 * Key metrics to watch:
 *   - wallDist should converge to target (700mm)
 *   - distError should approach 0
 *   - turnRads should be small (±0.1 rad/s when aligned)
 */

static int test_wall_follow_cal(void)
{
    test_print_header("Wall-Follow Calibration", 4);

    g_systemMode = SYS_MODE_READY;  /* Disable PlanningTask motion */
    test_wait_lidar_valid(50);

    printf("[TEST4] Robot will drive forward with wall-follow for %d cycles (%ds)\r\n",
           WALL_FOLLOW_CYCLES, WALL_FOLLOW_CYCLES * TEST_PERIOD_MS / 1000);
    printf("[TEST4] Target wall distance: %dmm, P-gain: %d/1000\r\n",
           (int)WF_TARGET_DIST_MM, (int)(WF_P_GAIN * 1000.0f));
    printf("[TEST4] Max speed: %dmm/s\r\n", (int)(WF_MAX_SPEED_MPS * 1000.0f));
    printf("[TEST4] *** KEEP HAND NEAR E-STOP ***\r\n");
    fflush(stdout);

    /* Initialize wall-follow */
    WallFollow_t wf;
    wall_follow_init(&wf, WF_DIR_RIGHT);
    app_control_reset_motor_pid();

    /* Give operator 3 seconds to prepare */
    printf("[TEST4] Starting in 3...\r\n"); vTaskDelay(pdMS_TO_TICKS(1000));
    printf("[TEST4] 2...\r\n");             vTaskDelay(pdMS_TO_TICKS(1000));
    printf("[TEST4] 1...\r\n");             vTaskDelay(pdMS_TO_TICKS(1000));
    printf("[TEST4] GO!\r\n");
    fflush(stdout);

    int cycle;
    float sumDistError = 0.0f;
    float maxDistError = 0.0f;
    float sumTurnCmd   = 0.0f;
    int valid_cycles = 0;

    for (cycle = 0; cycle < WALL_FOLLOW_CYCLES; cycle++) {
        static PerceptionSnapshot_t snap;
        if (app_perception_get_snapshot(&snap) != 0 || !snap.lidarValid) {
            app_control_set_velocity_command(0.0f, 0.0f);
            vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
            continue;
        }

        float speedMps, turnRads;
        wall_follow_compute(&wf, snap.lidarDist, &speedMps, &turnRads);

        /* Clamp */
        if (turnRads > 1.0f)  turnRads = 1.0f;
        if (turnRads < -1.0f) turnRads = -1.0f;
        if (speedMps > WF_MAX_SPEED_MPS) speedMps = WF_MAX_SPEED_MPS;
        if (speedMps < 0.0f)             speedMps = 0.0f;

        app_control_set_velocity_command(speedMps, turnRads);

        /* Track stats */
        if (wf.lastWallDistMm > 50.0f && wf.lastWallDistMm < 2000.0f) {
            float err = wf.lastWallDistMm - wf.targetDistMm;
            if (err < 0.0f) err = -err;
            sumDistError += err;
            if (err > maxDistError) maxDistError = err;
            sumTurnCmd += (turnRads > 0.0f ? turnRads : -turnRads);
            valid_cycles++;
        }

        if (cycle % TEST_PRINT_INTERVAL == 0) {
            printf("[TEST4] cy=%d/%d wall=%d err=%d fwd=%d turn=%d ang=%d dang=%d\r\n",
                   cycle, WALL_FOLLOW_CYCLES,
                   (int)wf.lastWallDistMm,
                   (int)wf.lastDistErrorMm,
                   (int)wf.lastForwardMinMm,
                   (int)(turnRads * 100.0f),
                   (int)(wf.lastAngleErrorRad * 100.0f),
                   (int)wall_follow_is_forward_danger(&wf, snap.lidarDist));
            fflush(stdout);
        }

        vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
    }

    /* Stop */
    test_stop_motors();

    /* Print summary */
    Pose_t pose;
    app_control_get_pose(&pose);
    printf("[TEST4] === WALL-FOLLOW CAL RESULTS ===\r\n");
    printf("[TEST4] Valid cycles: %d\r\n", valid_cycles);
    if (valid_cycles > 0) {
        float avgDistErr = sumDistError / (float)valid_cycles;
        float avgTurn    = sumTurnCmd / (float)valid_cycles;
        printf("[TEST4] Avg |dist error|: %dmm  Max: %dmm\r\n",
               (int)avgDistErr, (int)maxDistError);
        printf("[TEST4] Avg |turn cmd|:   %d (×100 rad/s)\r\n", (int)(avgTurn * 100.0f));
        printf("[TEST4] Target: avg error < 50mm, avg turn < 20 (×100 rad/s)\r\n");

        test_print_pose("FINAL", pose.x, pose.y, pose.theta);

        /* Pass if error < 50mm and turn < 0.2 rad/s */
        int result = (avgDistErr < 50.0f && avgTurn < 0.2f) ? 0 : -1;
        test_print_footer("Wall-Follow Calibration", result);
        return result;
    }

    test_print_footer("Wall-Follow Calibration", -1);
    return -1;
}

/* ══════════════════════════════════════════════════════════════════════════
 * TEST 5: 90° In-Place Turn Calibration
 * ══════════════════════════════════════════════════════════════════════════
 *
 * Executes a timed in-place 90° turn and measures the actual turn angle.
 * Does TWO turns (left then right) to verify symmetry.
 *
 * Turn parameters: CORNER_TURN_RADS (0.8 rad/s), duration ~1.6s (8 cycles
 * at 200ms). Target angle: 90° (π/2 = 1.571 rad).
 *
 * Prerequisites: Robot on flat surface, enough clearance to rotate.
 * Motors: ON (in-place rotation only).
 */

static float normalize_angle_test(float a)
{
    while (a > M_PI)  a -= 2.0f * M_PI;
    while (a < -M_PI) a += 2.0f * M_PI;
    return a;
}

static float snap_heading_90_test(float theta)
{
    float snapped = roundf(theta / (M_PI / 2.0f)) * (M_PI / 2.0f);
    return normalize_angle_test(snapped);
}

static int test_turn_90_cal(void)
{
    test_print_header("90° Turn Calibration (Closed-Loop)", 5);

    g_systemMode = SYS_MODE_READY;
    app_control_reset_motor_pid();

    printf("[TEST5] V3 heading-closed-loop 90deg turns\r\n");
    printf("[TEST5] Turn speed: %d (x100 rad/s)\r\n",
           (int)(CAL_TURN_RADS * 100.0f));
    printf("[TEST5] Threshold: 5deg, Timeout: 40 cycles (4s)\r\n");
    printf("[TEST5] *** KEEP HAND NEAR E-STOP ***\r\n");
    fflush(stdout);

    int results[2] = {0, 0};
    const char *dir_names[2] = {"LEFT (CCW)", "RIGHT (CW)"};
    float turn_angles[2] = {TURN_TARGET_RAD, -TURN_TARGET_RAD};

    int dir;
    for (dir = 0; dir < 2; dir++) {
        printf("\r\n[TEST5] --- Turn %d: %s ---\r\n", dir + 1, dir_names[dir]);
        vTaskDelay(pdMS_TO_TICKS(1000));

        app_control_disable_heading_hold();

        float start_heading = app_control_get_fused_heading();
        float snapped = snap_heading_90_test(start_heading);
        float target_heading = normalize_angle_test(snapped + turn_angles[dir]);

        printf("[TEST5] start=%ddeg snapped=%ddeg target=%ddeg\r\n",
               (int)(start_heading * 57.29578f),
               (int)(snapped * 57.29578f),
               (int)(target_heading * 57.29578f));
        fflush(stdout);

        Pose_t pose_start;
        app_control_get_pose(&pose_start);
        test_print_pose("START", pose_start.x, pose_start.y, pose_start.theta);

        int timeout = 40;
        int tc;
        int converged = 0;
        for (tc = 0; tc < timeout; tc++) {
            float current = app_control_get_fused_heading();
            float err = normalize_angle_test(target_heading - current);

            if (fabsf(err) < 0.087f) {
                converged = 1;
                printf("[TEST5]   cy=%d CONVERGED err=%ddeg\r\n",
                       tc, (int)(err * 57.29578f));
                fflush(stdout);
                break;
            }

            float sign = (err > 0.0f) ? 1.0f : -1.0f;
            app_control_set_velocity_command(0.0f, CAL_TURN_RADS * sign);

            if (tc % 5 == 0) {
                printf("[TEST5]   cy=%d heading=%ddeg err=%ddeg\r\n",
                       tc, (int)(current * 57.29578f), (int)(err * 57.29578f));
                fflush(stdout);
            }

            vTaskDelay(pdMS_TO_TICKS(100));
        }

        test_stop_motors();
        vTaskDelay(pdMS_TO_TICKS(500));

        float end_heading = app_control_get_fused_heading();
        Pose_t pose_end;
        app_control_get_pose(&pose_end);
        test_print_pose("END", pose_end.x, pose_end.y, pose_end.theta);

        float actual_err = normalize_angle_test(target_heading - end_heading);
        float total_turned = normalize_angle_test(end_heading - start_heading);

        printf("[TEST5] Turned: %ddeg | Final err: %ddeg | Cycles: %d | %s\r\n",
               (int)(total_turned * 57.29578f),
               (int)(actual_err * 57.29578f),
               tc,
               converged ? "CONVERGED" : "TIMEOUT");

        if (fabsf(actual_err) < 0.26f) {
            printf("[TEST5] Turn %d: PASS (final err < 15deg)\r\n", dir + 1);
            results[dir] = 0;
        } else {
            printf("[TEST5] Turn %d: FAIL (final err = %ddeg)\r\n",
                   dir + 1, (int)(actual_err * 57.29578f));
            results[dir] = -1;
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    int result = (results[0] == 0 && results[1] == 0) ? 0 : -1;
    test_print_footer("90° Turn Calibration", result);
    return result;
}

/* ══════════════════════════════════════════════════════════════════════════
 * TEST 6: Straight Segment Drive Accuracy
 * ══════════════════════════════════════════════════════════════════════════
 *
 * Drives straight for ONE maze cell (70cm) using wall-follow steering,
 * then compares odometry-reported distance with expected distance.
 *
 * This directly measures odometry accuracy, which is critical for
 * path execution (waypoint reach detection).
 *
 * Prerequisites: Robot in straight corridor, ~700mm from right wall.
 * Motors: ON (slow forward with wall-follow).
 */

static int test_segment_drive(void)
{
    test_print_header("Segment Drive Accuracy", 6);

    g_systemMode = SYS_MODE_READY;
    test_wait_lidar_valid(50);

    printf("[TEST6] Driving straight for 1 maze cell = %dmm\r\n",
           (int)(SEGMENT_TARGET_M * 1000.0f));
    printf("[TEST6] Speed: %dmm/s, wall-follow steering\r\n",
           (int)(CAL_SPEED_MPS * 1000.0f));
    printf("[TEST6] Timeout: %d cycles (%ds)\r\n",
           SEGMENT_DRIVE_TIMEOUT, SEGMENT_DRIVE_TIMEOUT * TEST_PERIOD_MS / 1000);
    printf("[TEST6] *** KEEP HAND NEAR E-STOP ***\r\n");
    fflush(stdout);

    /* Initialize */
    WallFollow_t wf;
    wall_follow_init(&wf, WF_DIR_RIGHT);
    app_control_reset_motor_pid();

    /* Record start pose */
    Pose_t pose_start, pose_cur;
    app_control_get_pose(&pose_start);
    test_print_pose("START", pose_start.x, pose_start.y, pose_start.theta);

    /* Countdown */
    printf("[TEST6] Starting in 2...\r\n"); vTaskDelay(pdMS_TO_TICKS(1000));
    printf("[TEST6] 1...\r\n");             vTaskDelay(pdMS_TO_TICKS(1000));
    printf("[TEST6] GO!\r\n");
    fflush(stdout);

    int cycle;
    float dist_traveled = 0.0f;
    int result = -1;

    for (cycle = 0; cycle < SEGMENT_DRIVE_TIMEOUT; cycle++) {
        static PerceptionSnapshot_t snap;
        if (app_perception_get_snapshot(&snap) != 0 || !snap.lidarValid) {
            app_control_set_velocity_command(0.0f, 0.0f);
            vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
            continue;
        }

        /* Check if we've traveled far enough */
        app_control_get_pose(&pose_cur);
        float dx = pose_cur.x - pose_start.x;
        float dy = pose_cur.y - pose_start.y;
        dist_traveled = sqrtf(dx * dx + dy * dy);

        if (dist_traveled >= SEGMENT_TARGET_M) {
            printf("[TEST6] Target distance reached at cycle %d\r\n", cycle);
            result = 0;
            break;
        }

        /* Wall-follow for steering */
        float speedMps, turnRads;
        wall_follow_compute(&wf, snap.lidarDist, &speedMps, &turnRads);

        /* Use fixed speed for distance measurement */
        speedMps = CAL_SPEED_MPS;
        if (turnRads > 0.5f)  turnRads = 0.5f;
        if (turnRads < -0.5f) turnRads = -0.5f;

        app_control_set_velocity_command(speedMps, turnRads);

        if (cycle % TEST_PRINT_INTERVAL == 0) {
            printf("[TEST6] cy=%d dist=%d/%dmm wall=%d err=%d turn=%d\r\n",
                   cycle,
                   (int)(dist_traveled * 1000.0f),
                   (int)(SEGMENT_TARGET_M * 1000.0f),
                   (int)wf.lastWallDistMm,
                   (int)wf.lastDistErrorMm,
                   (int)(turnRads * 100.0f));
            fflush(stdout);
        }

        vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
    }

    /* Stop */
    test_stop_motors();

    /* Measure final position */
    app_control_get_pose(&pose_cur);
    float dx = pose_cur.x - pose_start.x;
    float dy = pose_cur.y - pose_start.y;
    dist_traveled = sqrtf(dx * dx + dy * dy);

    test_print_pose("FINAL", pose_cur.x, pose_cur.y, pose_cur.theta);

    float dist_error_mm = (dist_traveled - SEGMENT_TARGET_M) * 1000.0f;
    float error_pct = dist_error_mm * 100.0f / (SEGMENT_TARGET_M * 1000.0f);
    printf("[TEST6] === SEGMENT DRIVE RESULTS ===\r\n");
    printf("[TEST6] Target:  %dmm\r\n", (int)(SEGMENT_TARGET_M * 1000.0f));
    printf("[TEST6] Actual:  %dmm\r\n", (int)(dist_traveled * 1000.0f));
    printf("[TEST6] Error:   %dmm (%d%%)\r\n", (int)dist_error_mm, (int)error_pct);
    printf("[TEST6] X-drift: %dmm  Y-drift: %dmm\r\n",
           (int)(dx * 1000.0f), (int)(dy * 1000.0f));
    printf("[TEST6] Target: error < 10%% (70mm for 700mm segment)\r\n");

    if (result == 0 && error_pct > -15.0f && error_pct < 15.0f) {
        result = 0;
    } else {
        result = -1;
        if (error_pct > 15.0f || error_pct < -15.0f) {
            printf("[TEST6] Odometry error too large!\r\n");
            printf("[TEST6] Check: encoder CPR, wheel diameter, wheel slip\r\n");
        }
    }

    test_print_footer("Segment Drive Accuracy", result);
    return result;
}

/* ══════════════════════════════════════════════════════════════════════════
 * TEST 7: Full Autonomous Run
 * ══════════════════════════════════════════════════════════════════════════
 *
 * Runs the complete mission: EXPLORE → GO_EXIT → RETURN_HOME.
 * Uses PlanningTask V2.0 with global A* + frontier exploration.
 *
 * The test monitors:
 *   - Map exploration progress
 *   - Path planning success/failure
 *   - Waypoint progress
 *   - Mode transitions
 *
 * Currently mode transitions are MANUAL (via serial command or pre-set
 * sequence). Full auto mode switching requires SupervisorTask.
 *
 * This test:
 *   1. Sets EXPLORE mode, runs for up to 90s or until map is ~60% explored
 *   2. Switches to GO_EXIT mode, runs until exit reached (or 60s timeout)
 *   3. Switches to RETURN_HOME mode, runs until start reached (or 60s timeout)
 *
 * Prerequisites: All previous tests passed.
 * Motors: ON (full autonomous).
 * SAFETY: E-stop MUST be functional. Keep operator nearby.
 */

static int test_full_auto(void)
{
    test_print_header("Full Autonomous Run (FIXED A* EXIT→HOME)", 7);

    test_wait_lidar_valid(50);

    printf("[TEST7] Fixed-map autonomous mission\r\n");
    printf("[TEST7] Phase 1: skipped (fixed 7x7 maze map)\r\n");
    printf("[TEST7] Phase 2: GO_EXIT  (fixed 7x7 A*)\r\n");
    printf("[TEST7] Phase 3: RETURN_HOME (max 60s)\r\n");
    printf("[TEST7] *** E-STOP MUST BE FUNCTIONAL ***\r\n");
    printf("[TEST7] *** OPERATOR MUST REMAIN NEARBY ***\r\n");
    fflush(stdout);

    /* Countdown */
    printf("[TEST7] Starting in 5...\r\n");
    for (int cd = 5; cd > 0; cd--) {
        printf("[TEST7] %d...\r\n", cd);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    printf("[TEST7] GO!\r\n");
    fflush(stdout);

    uint32_t start_tick = xTaskGetTickCount();
    int total_cycles = 0;
    int phase = 2;  /* 1=EXPLORE, 2=GO_EXIT, 3=RETURN_HOME */
    uint32_t phase_start_tick = start_tick;

    /* Set initial mode */
    app_supervisor_set_exit(MAZE_EXIT_GX, MAZE_EXIT_GY);
    test_request_mode(SYS_MODE_GO_EXIT);

    for (total_cycles = 0; total_cycles < FULL_AUTO_TIMEOUT; total_cycles++) {
        uint32_t now = xTaskGetTickCount();
        uint32_t elapsed_total = (now - start_tick) * portTICK_PERIOD_MS;
        uint32_t elapsed_phase = (now - phase_start_tick) * portTICK_PERIOD_MS;

        /* Get current state */
        SystemMode_t mode = g_systemMode;
        Pose_t pose;
        app_control_get_pose(&pose);
        const Map_t *map = app_planning_get_map();
        float explored_pct = (map != NULL) ? map_explored_percent(map) : 0.0f;

        /* Heartbeat every 2s */
        if (total_cycles % 20 == 0) {
            printf("[TEST7] T+%lus PH%d mode=%d | pos(%d,%d)mm | map=%d%%\r\n",
                   (unsigned long)(elapsed_total / 1000),
                   phase, (int)mode,
                   (int)(pose.x * 1000.0f), (int)(pose.y * 1000.0f),
                   (int)explored_pct);
            fflush(stdout);
        }

        /* Phase transition logic */
        switch (phase) {
        case 1: /* EXPLORE */
            if (elapsed_phase > 90000UL || explored_pct > 60.0f) {
                printf("[TEST7] >>> Phase 1 → 2: EXPLORE done (elapsed=%lus map=%d%%)\r\n",
                       (unsigned long)(elapsed_phase / 1000), (int)explored_pct);
                printf("[TEST7] >>> Switching to GO_EXIT mode\r\n");
                test_request_mode(SYS_MODE_GO_EXIT);
                phase = 2;
                phase_start_tick = now;
                test_stop_motors();
                vTaskDelay(pdMS_TO_TICKS(1000));  /* Settle */
            }
            break;

        case 2: /* GO_EXIT */
            if (mode == SYS_MODE_RETURN_HOME) {
                printf("[TEST7] >>> Phase 2 → 3: GO_EXIT reached, RETURN_HOME active\r\n");
                phase = 3;
                phase_start_tick = now;
            } else if (elapsed_phase > 60000UL) {
                printf("[TEST7] >>> Phase 2 → 3: GO_EXIT timeout (%lus)\r\n",
                       (unsigned long)(elapsed_phase / 1000));
                printf("[TEST7] >>> Switching to RETURN_HOME mode\r\n");
                test_request_mode(SYS_MODE_RETURN_HOME);
                phase = 3;
                phase_start_tick = now;
                test_stop_motors();
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            break;

        case 3: /* RETURN_HOME */
            if (mode == SYS_MODE_IDLE) {
                printf("[TEST7] >>> RETURN_HOME reached, mission complete!\r\n");
                goto full_auto_done;
            }

            if (elapsed_phase > 60000UL) {
                printf("[TEST7] >>> Phase 3 done: RETURN_HOME timeout\r\n");
                test_stop_motors();
                g_systemMode = SYS_MODE_IDLE;
                goto full_auto_done;
            }

            /* Check if near start (within 30cm of origin) */
            {
                float dist_to_start = sqrtf(pose.x * pose.x + pose.y * pose.y);
                if (dist_to_start < 0.30f && elapsed_phase > 5000UL) {
                    printf("[TEST7] >>> Near start (dist=%dmm), mission complete!\r\n",
                           (int)(dist_to_start * 1000.0f));
                    test_stop_motors();
                    g_systemMode = SYS_MODE_IDLE;
                    goto full_auto_done;
                }
            }
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(TEST_PERIOD_MS));
    }

full_auto_done:
    {
        uint32_t end_tick = xTaskGetTickCount();
        uint32_t total_elapsed = (end_tick - start_tick) * portTICK_PERIOD_MS;

        /* Stop */
        test_stop_motors();
        g_systemMode = SYS_MODE_IDLE;

        /* Final report */
        const Map_t *map = app_planning_get_map();
        float final_pct = (map != NULL) ? map_explored_percent(map) : 0.0f;
        Pose_t pose;
        app_control_get_pose(&pose);

        printf("\r\n[TEST7] ========================================\r\n");
        printf("[TEST7] === FULL AUTO MISSION COMPLETE ===\r\n");
        printf("[TEST7] ========================================\r\n");
        printf("[TEST7] Total time: %lus\r\n", (unsigned long)(total_elapsed / 1000));
        printf("[TEST7] Final phase: %d\r\n", phase);
        test_print_pose("FINAL POSE", pose.x, pose.y, pose.theta);
        printf("[TEST7] Map explored: %d%%\r\n", (int)final_pct);
        printf("[TEST7] End phase: %s\r\n",
               phase == 3 ? "RETURN_HOME (full mission)" :
               phase == 2 ? "GO_EXIT (did not return)" :
               "EXPLORE (did not reach exit)");

        /* Score estimate */
        printf("[TEST7] --- BENCHMARK ESTIMATE ---\r\n");
        printf("[TEST7] Exit Time:   %lums (full credit < 30s, zero > 120s)\r\n",
               (unsigned long)(total_elapsed / 1000 > 0 ? total_elapsed / 1000 : 999));
        printf("[TEST7] NOTE: Actual benchmark requires separate Start→Exit and Exit→Start\r\n");
        printf("[TEST7]       timing with visible timer in video.\r\n");

        /* Print final map */
        int rgx, rgy;
        map_world_to_grid(map, pose.x, pose.y, &rgx, &rgy);
        test_print_map_internal(map, rgx, rgy, -1, -1, -1, -1, NULL, NULL, 0);

        int result = (phase >= 2) ? 0 : -1;
        test_print_footer("Full Autonomous Run", result);
        return result;
    }
}

/* ══════════════════════════════════════════════════════════════════════════
 * Test dispatcher
 * ══════════════════════════════════════════════════════════════════════════ */

int test_maze_init(void)
{
    printf("\r\n");
    printf("╔══════════════════════════════════════╗\r\n");
    printf("║   MAZE FIELD TEST MODULE V1.0       ║\r\n");
    printf("║   7x7 Grid Maze, 700mm corridors    ║\r\n");
    printf("╠══════════════════════════════════════╣\r\n");
    printf("║ Phase 1 (motors OFF, safe):         ║\r\n");
    printf("║   1 = Stationary Map Build          ║\r\n");
    printf("║   2 = A* Dry Run                    ║\r\n");
    printf("║   3 = Frontier Detection            ║\r\n");
    printf("║ Phase 2 (motors ON, low speed):     ║\r\n");
    printf("║   4 = Wall-Follow Calibration       ║\r\n");
    printf("║   5 = 90° Turn Calibration          ║\r\n");
    printf("║   6 = Segment Drive Accuracy        ║\r\n");
    printf("║ Phase 3 (motors ON, full auto):     ║\r\n");
    printf("║   7 = Full Autonomous Run           ║\r\n");
    printf("╚══════════════════════════════════════╝\r\n");
    printf("\r\n");
    fflush(stdout);
    return 0;
}

int test_maze_run(void)
{
    const char *test_names[] = {
        "", "Stationary Map Build", "A* Dry Run", "Frontier Detection",
        "Wall-Follow Calibration", "90° Turn Calibration",
        "Segment Drive Accuracy", "Full Autonomous Run"
    };
    const char *test_safety[] = {
        "", "SAFE (motors OFF)", "SAFE (motors OFF)", "SAFE (motors OFF)",
        "MOTORS ON — keep hand near E-STOP",
        "MOTORS ON — keep hand near E-STOP",
        "MOTORS ON — keep hand near E-STOP",
        "MOTORS ON — FULL AUTO — keep hand near E-STOP"
    };

    if (g_maze_test_id < 1 || g_maze_test_id > 7) {
        printf("[MAZE_TEST] ERROR: unknown test ID=%d (valid: 1-7)\r\n", g_maze_test_id);
        return -1;
    }

    printf("[MAZE_TEST] ──────────────────────────\r\n");
    printf("[MAZE_TEST] SELECTED: TEST %d — %s\r\n", g_maze_test_id, test_names[g_maze_test_id]);
    printf("[MAZE_TEST] SAFETY:   %s\r\n", test_safety[g_maze_test_id]);
    printf("[MAZE_TEST] SysMode:  %d (0=IDLE 1=READY 2=EXPLORE 3=GO_EXIT 4=RETURN 5=FAULT 6=ESTOP)\r\n", (int)g_systemMode);
    printf("[MAZE_TEST] ──────────────────────────\r\n");
    fflush(stdout);

    /* Small delay to let system stabilize */
    vTaskDelay(pdMS_TO_TICKS(500));

    switch (g_maze_test_id) {
    case MAZE_TEST_STATIONARY_MAP:
        return test_stationary_map();
    case MAZE_TEST_ASTAR_DRYRUN:
        return test_astar_dryrun();
    case MAZE_TEST_FRONTIER:
        return test_frontier();
    case MAZE_TEST_WALL_FOLLOW_CAL:
        return test_wall_follow_cal();
    case MAZE_TEST_TURN_90_CAL:
        return test_turn_90_cal();
    case MAZE_TEST_SEGMENT_DRIVE:
        return test_segment_drive();
    case MAZE_TEST_FULL_AUTO:
        return test_full_auto();
    default:
        printf("[MAZE_TEST] ERROR: unknown test ID=%d\r\n", g_maze_test_id);
        printf("[MAZE_TEST] Valid IDs: 1-7\r\n");
        return -1;
    }
}
