/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_planning.c
 *
 * @author Yuzhang Wu
 *
 * @brief PlanningTask V4 -- discrete stop-scan-move segment navigation for
 *        the fixed 7x7 maze. Global layer retains OGM, A*, Frontier fallback.
 *
 * @version V4.0 2026-5-26
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "app_planning.h"
#include "app_common.h"
#include "app_perception.h"
#include "app_control.h"
#include "lib_centering.h"
#include "lib_map.h"
#include "lib_maze.h"
#include <math.h>

/* Private constants ---------------------------------------------------------*/

#define PLANNING_TASK_STACK_DEPTH       (1024U)
#define PLANNING_TASK_PRIORITY          (3)

#define PLANNING_PERIOD_MS              100
#define SLOW_DIVIDER_MAX                2

#define MAP_UPDATE_DOWNSAMPLE           4

#define LIDAR_OFFSET_FORWARD_MM         50.0f
#define SEGMENT_CELL_SIZE_M             MAZE_CELL_SIZE_M
#define SEGMENT_FORWARD_SPEED_MPS       CENTER_MAX_SPEED_MPS
#define SEGMENT_TURN_SPEED_RADS         0.8f
#define SEGMENT_TURN_TIMEOUT_CYCLES     30
#define SEGMENT_ARRIVE_TOL_M            0.10f
#define SEGMENT_FRONT_STOP_MM           300.0f
#define SEGMENT_HEADING_TOL_RAD         0.087f
#define SEGMENT_TURN_ACCEPT_RAD         0.30f

#define STALL_REVERSE_CYCLES            5
#define STALL_TURN_CYCLES               10
#define STALL_TURN_RADS                 0.8f
#define REVERSE_SPEED_MPS               (-0.05f)

#define FRONTIER_COOLDOWN_CYCLES        50
#define NO_FRONTIER_TIMEOUT_CYCLES      300
#define EXPLORE_TIMEOUT_CYCLES          3000

#define ARRIVE_GRID_TOL                 1
#define FIXED_MAZE_ENABLED              1
#define MAZE_REVERSE_EXIT_DIST_M        MAZE_CELL_SIZE_M
#define MAZE_REVERSE_EXIT_TIMEOUT_CYCLES 200

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* Navigation state machine --------------------------------------------------*/

typedef enum {
    SEG_STOP = 0,
    SEG_FORWARD,
    SEG_TURN,
    SEG_ARRIVED,
    SEG_STALL_RECOVER
} SegmentState_t;

typedef enum {
    MAZE_HEADING_E = 0,
    MAZE_HEADING_N = 1,
    MAZE_HEADING_W = 2,
    MAZE_HEADING_S = 3
} MazeHeading_t;

/* Private variables ---------------------------------------------------------*/

static TaskHandle_t g_planningTaskHandle;
static PlanningOutput_t g_planningOutput;

static Centering_t g_centering;
static Map_t g_map;

static SegmentState_t g_segState = SEG_STOP;

/* A* path */
static int g_pathX[ASTAR_MAX_PATH];
static int g_pathY[ASTAR_MAX_PATH];
static int g_pathLen = 0;
static int g_pathIdx = 0;

/* Goal */
static int  g_goalGx = 0;
static int  g_goalGy = 0;
static bool g_goalValid = false;

/* Segment execution */
static float g_segmentStartX = 0.0f;
static float g_segmentStartY = 0.0f;
static float g_turnTargetHeading = 0.0f;
static int   g_turnTimeoutCnt = 0;

/* Stall recovery */
static int g_stallPhase = 0;
static int g_stallCnt = 0;

/* Dead-end exit reverse */
static float g_reverseExitStartX = 0.0f;
static float g_reverseExitStartY = 0.0f;
static int   g_reverseExitCnt = 0;
static bool  g_exitReverseActive = false;

/* Frontier / explore */
static int g_frontierCooldown = 0;
static int g_noFrontierCycles = 0;
static int g_exploreTotalCycles = 0;

/* Slow path divider */
static int g_slowDivider = 0;

/* Heartbeat */
static int g_heartbeatDiv = 0;

/* PWM saturation */
static volatile int32_t g_pwmSatTimeout = 0;

/* Private function prototypes ----------------------------------------------*/

static void planning_task_entry(void *argument);
static void planning_fast_path(PerceptionSnapshot_t *snap, Pose_t *pose);
static void planning_slow_path(PerceptionSnapshot_t *snap, Pose_t *pose);
static void planning_notify_supervisor(PlanningEvent_t evt);
static void planning_pose_to_grid(const Pose_t *pose, int *gx, int *gy);

/* Helpers -------------------------------------------------------------------*/

static float normalize_angle(float a)
{
    while (a > M_PI)  a -= 2.0f * M_PI;
    while (a < -M_PI) a += 2.0f * M_PI;
    return a;
}

static int grid_manhattan(int x1, int y1, int x2, int y2)
{
    int dx = x1 - x2; if (dx < 0) dx = -dx;
    int dy = y1 - y2; if (dy < 0) dy = -dy;
    return dx + dy;
}

static float segment_distance_from_start(const Pose_t *pose)
{
    float dx = pose->x - g_segmentStartX;
    float dy = pose->y - g_segmentStartY;
    return sqrtf(dx * dx + dy * dy);
}

static void planning_pose_to_grid(const Pose_t *pose, int *gx, int *gy)
{
#if FIXED_MAZE_ENABLED
    maze_world_to_grid(pose->x, pose->y, gx, gy);
#else
    map_world_to_grid(&g_map, pose->x, pose->y, gx, gy);
#endif
}

static MazeHeading_t heading_to_maze_dir(float heading)
{
    float h = normalize_angle(heading);

    if (h >= -M_PI / 4.0f && h < M_PI / 4.0f) {
        return MAZE_HEADING_E;
    }
    if (h >= M_PI / 4.0f && h < 3.0f * M_PI / 4.0f) {
        return MAZE_HEADING_N;
    }
    if (h < -M_PI / 4.0f && h >= -3.0f * M_PI / 4.0f) {
        return MAZE_HEADING_S;
    }
    return MAZE_HEADING_W;
}

static float maze_dir_to_heading(MazeHeading_t dir)
{
    switch (dir) {
    case MAZE_HEADING_E: return 0.0f;
    case MAZE_HEADING_N: return M_PI / 2.0f;
    case MAZE_HEADING_W: return M_PI;
    case MAZE_HEADING_S: return -M_PI / 2.0f;
    default:             return 0.0f;
    }
}

static uint8_t maze_dir_to_flag(MazeHeading_t dir)
{
    switch (dir) {
    case MAZE_HEADING_E: return MAZE_DIR_E;
    case MAZE_HEADING_N: return MAZE_DIR_N;
    case MAZE_HEADING_W: return MAZE_DIR_W;
    case MAZE_HEADING_S: return MAZE_DIR_S;
    default:             return 0U;
    }
}

static MazeHeading_t maze_dir_left(MazeHeading_t dir)
{
    return (MazeHeading_t)(((int)dir + 1) & 3);
}

static MazeHeading_t maze_dir_right(MazeHeading_t dir)
{
    return (MazeHeading_t)(((int)dir + 3) & 3);
}

static bool direction_between_cells(int fromX, int fromY, int toX, int toY,
                                    MazeHeading_t *dirOut)
{
    int dx = toX - fromX;
    int dy = toY - fromY;

    if (dx == 1 && dy == 0) {
        *dirOut = MAZE_HEADING_E;
        return true;
    }
    if (dx == -1 && dy == 0) {
        *dirOut = MAZE_HEADING_W;
        return true;
    }
    if (dx == 0 && dy == 1) {
        *dirOut = MAZE_HEADING_N;
        return true;
    }
    if (dx == 0 && dy == -1) {
        *dirOut = MAZE_HEADING_S;
        return true;
    }
    return false;
}

static void planning_extract_segment_walls(const PerceptionSnapshot_t *snap)
{
    centering_extract_distance(snap->lidarDist,
                               CENTER_WINDOW_LEFT_START,
                               CENTER_WINDOW_LEFT_END,
                               &g_centering.lastLeft);
    centering_extract_distance(snap->lidarDist,
                               CENTER_WINDOW_RIGHT_START,
                               CENTER_WINDOW_RIGHT_END,
                               &g_centering.lastRight);
    centering_extract_front(snap->lidarDist, &g_centering.lastFront);
    if (g_centering.lastFront.reliable) {
        g_centering.lastFront.distMm += LIDAR_OFFSET_FORWARD_MM;
    }

    g_centering.lastError = 0.0f;
    g_centering.lastOmega = 0.0f;
}

static bool lidar_wall_present(const DistMeasure_t *m)
{
    return m->reliable && (m->distMm < CENTER_WALL_PRESENT_MM);
}

static bool planning_dead_end_signature(void)
{
    const DistMeasure_t *left  = &g_centering.lastLeft;
    const DistMeasure_t *right = &g_centering.lastRight;
    const DistMeasure_t *front = &g_centering.lastFront;

    return lidar_wall_present(left) &&
           lidar_wall_present(right) &&
           front->reliable &&
           front->distMm < CENTER_WALL_PRESENT_MM;
}

static bool planning_goal_cell_reached(const Pose_t *pose)
{
    if (!g_goalValid) {
        return false;
    }

    int rgx, rgy;
    planning_pose_to_grid(pose, &rgx, &rgy);

#if FIXED_MAZE_ENABLED
    uint8_t flags = maze_cell_flags(rgx, rgy);
    if (flags == 0U && !(rgx == MAZE_START_GX && rgy == MAZE_START_GY)) {
        return false;
    }
    return (rgx == g_goalGx && rgy == g_goalGy);
#else
    return (grid_manhattan(rgx, rgy, g_goalGx, g_goalGy) <= ARRIVE_GRID_TOL);
#endif
}

static bool planning_goal_confirmed(const Pose_t *pose)
{
    if (!planning_goal_cell_reached(pose)) {
        return false;
    }

#if FIXED_MAZE_ENABLED
    if (g_goalGx == MAZE_EXIT_GX && g_goalGy == MAZE_EXIT_GY) {
        return planning_dead_end_signature();
    }
#endif

    return true;
}

static void planning_complete_goal(const Pose_t *pose)
{
    APP_DEBUG("[PLAN] Goal reached (%d,%d)\r\n", g_goalGx, g_goalGy);
    g_goalValid = false;
    g_pathLen = 0;
    g_pathIdx = 0;

#if FIXED_MAZE_ENABLED
    if (g_systemMode == SYS_MODE_GO_EXIT &&
        g_goalGx == MAZE_EXIT_GX && g_goalGy == MAZE_EXIT_GY &&
        pose != NULL && planning_dead_end_signature()) {
        g_reverseExitStartX = pose->x;
        g_reverseExitStartY = pose->y;
        g_reverseExitCnt = 0;
        g_exitReverseActive = true;
        g_segState = SEG_ARRIVED;
        app_control_set_velocity_command(REVERSE_SPEED_MPS, 0.0f);
        APP_DEBUG("[PLAN] Exit dead-end confirmed, reversing out\r\n");
        return;
    }
#else
    (void)pose;
#endif

    g_exitReverseActive = false;
    g_segState = SEG_ARRIVED;
    app_control_set_velocity_command(0.0f, 0.0f);
    planning_notify_supervisor(PLAN_EVT_GOAL_REACHED);
}

static void planning_snap_path_index_to_cell(int rgx, int rgy)
{
    if (g_pathLen <= 0) {
        return;
    }

    int bestIdx = -1;
    int bestDist = 0x7FFF;

    for (int i = 0; i < g_pathLen; i++) {
        int dist = grid_manhattan(rgx, rgy, g_pathX[i], g_pathY[i]);
        if (dist < bestDist) {
            bestDist = dist;
            bestIdx = i;
        }
    }

    if (bestIdx >= 0 && bestDist == 0 && bestIdx > g_pathIdx) {
        g_pathIdx = bestIdx;
    }
}

static bool planning_cell_on_current_path(int rgx, int rgy)
{
    for (int i = g_pathIdx; i < g_pathLen; i++) {
        if (g_pathX[i] == rgx && g_pathY[i] == rgy) {
            return true;
        }
    }
    return false;
}

static void planning_correct_pose_from_walls(const Pose_t *pose,
                                             int rgx, int rgy)
{
#if FIXED_MAZE_ENABLED
    float centerX, centerY;
    float corrX = 0.0f;
    float corrY = 0.0f;
    int corrCount = 0;
    MazeHeading_t heading = heading_to_maze_dir(app_control_get_fused_heading());
    MazeHeading_t leftDir = maze_dir_left(heading);
    MazeHeading_t rightDir = maze_dir_right(heading);

    maze_grid_to_world(rgx, rgy, &centerX, &centerY);

    if (g_centering.lastFront.reliable &&
        !maze_is_open(rgx, rgy, maze_dir_to_flag(heading))) {
        float errM = (SEGMENT_CELL_SIZE_M * 0.5f) -
                     (g_centering.lastFront.distMm * 0.001f);
        corrX += cosf(maze_dir_to_heading(heading)) * errM;
        corrY += sinf(maze_dir_to_heading(heading)) * errM;
        corrCount++;
    }
    if (g_centering.lastLeft.reliable &&
        !maze_is_open(rgx, rgy, maze_dir_to_flag(leftDir))) {
        float errM = (SEGMENT_CELL_SIZE_M * 0.5f) -
                     (g_centering.lastLeft.distMm * 0.001f);
        corrX += cosf(maze_dir_to_heading(leftDir)) * errM;
        corrY += sinf(maze_dir_to_heading(leftDir)) * errM;
        corrCount++;
    }
    if (g_centering.lastRight.reliable &&
        !maze_is_open(rgx, rgy, maze_dir_to_flag(rightDir))) {
        float errM = (SEGMENT_CELL_SIZE_M * 0.5f) -
                     (g_centering.lastRight.distMm * 0.001f);
        corrX += cosf(maze_dir_to_heading(rightDir)) * errM;
        corrY += sinf(maze_dir_to_heading(rightDir)) * errM;
        corrCount++;
    }

    if (corrCount > 0) {
        float correctedX = centerX + (corrX / (float)corrCount);
        float correctedY = centerY + (corrY / (float)corrCount);
        float dx = correctedX - pose->x;
        float dy = correctedY - pose->y;

        if (sqrtf(dx * dx + dy * dy) <= SEGMENT_ARRIVE_TOL_M) {
            app_control_set_pose(correctedX, correctedY,
                                 app_control_get_fused_heading());
        }
    }
#else
    (void)pose;
    (void)rgx;
    (void)rgy;
#endif
}

static void planning_verify_known_walls(const Pose_t *pose, int rgx, int rgy)
{
#if FIXED_MAZE_ENABLED
    MazeHeading_t heading = heading_to_maze_dir(app_control_get_fused_heading());
    MazeHeading_t leftDir = maze_dir_left(heading);
    MazeHeading_t rightDir = maze_dir_right(heading);
    bool expFrontWall = !maze_is_open(rgx, rgy, maze_dir_to_flag(heading));
    bool expLeftWall = !maze_is_open(rgx, rgy, maze_dir_to_flag(leftDir));
    bool expRightWall = !maze_is_open(rgx, rgy, maze_dir_to_flag(rightDir));
    bool gotFrontWall = lidar_wall_present(&g_centering.lastFront);
    bool gotLeftWall = lidar_wall_present(&g_centering.lastLeft);
    bool gotRightWall = lidar_wall_present(&g_centering.lastRight);

    if ((g_centering.lastFront.reliable && expFrontWall != gotFrontWall) ||
        (g_centering.lastLeft.reliable && expLeftWall != gotLeftWall) ||
        (g_centering.lastRight.reliable && expRightWall != gotRightWall)) {
        APP_DEBUG("[PLAN] Wall mismatch cell=(%d,%d) exp LFR=%d%d%d got=%d%d%d\r\n",
                  rgx, rgy,
                  expLeftWall ? 1 : 0,
                  expFrontWall ? 1 : 0,
                  expRightWall ? 1 : 0,
                  gotLeftWall ? 1 : 0,
                  gotFrontWall ? 1 : 0,
                  gotRightWall ? 1 : 0);
        planning_correct_pose_from_walls(pose, rgx, rgy);
    }
#else
    (void)pose;
    (void)rgx;
    (void)rgy;
#endif
}

static bool planning_lidar_confirms_open(MazeHeading_t currentDir,
                                         MazeHeading_t desiredDir)
{
    int rel = ((int)desiredDir - (int)currentDir) & 3;
    float distMm = 0.0f;

    if (rel == 0) {
        distMm = g_centering.lastFront.distMm;
    } else if (rel == 1) {
        distMm = g_centering.lastLeft.distMm;
    } else if (rel == 3) {
        distMm = g_centering.lastRight.distMm;
    } else {
        /* A U-turn target is behind the robot; the current 360-window checks do
         * not keep a rear distance, so rely on the hardcoded maze topology. */
        return true;
    }

    if (distMm <= 0.0f) {
        return false;
    }
    return distMm > 600.0f;
}

static void planning_notify_supervisor(PlanningEvent_t evt)
{
    SupervisorRequest_t req;
    req.source = REQ_SOURCE_PLANNING;
    req.type = REQ_TYPE_SET_MODE;

    switch (evt) {
    case PLAN_EVT_EXPLORE_DONE:
        req.targetMode = SYS_MODE_GO_EXIT;
        break;
    case PLAN_EVT_GOAL_REACHED:
        req.targetMode = SYS_MODE_IDLE;
        break;
    default:
        return;
    }

    if (g_supervisorReqQueue != NULL) {
        xQueueSend(g_supervisorReqQueue, &req, 0);
    }
}

/* Task entry ----------------------------------------------------------------*/

static void planning_task_entry(void *argument)
{
    (void)argument;
    TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(PLANNING_PERIOD_MS));

        SystemMode_t mode = g_systemMode;
        if (mode != SYS_MODE_EXPLORE &&
            mode != SYS_MODE_GO_EXIT &&
            mode != SYS_MODE_RETURN_HOME) {
            continue;
        }

        PerceptionSnapshot_t snap;
        if (app_perception_get_snapshot(&snap) != 0 || !snap.lidarValid) {
            app_control_set_velocity_command(0.0f, 0.0f);
            continue;
        }

        Pose_t pose;
        if (app_control_get_pose(&pose) != 0) {
            pose.x = 0.0f;
            pose.y = 0.0f;
            pose.theta = 0.0f;
        }

        planning_fast_path(&snap, &pose);

        if (++g_slowDivider >= SLOW_DIVIDER_MAX) {
            g_slowDivider = 0;
            planning_slow_path(&snap, &pose);
        }

        if (++g_heartbeatDiv >= 50) {
            g_heartbeatDiv = 0;
            APP_DEBUG("[PLAN] seg=%d cellPath=%d/%d L=%d R=%d F=%d goal=%d,%d\r\n",
                      (int)g_segState,
                      g_pathIdx, g_pathLen,
                      (int)g_centering.lastLeft.distMm,
                      (int)g_centering.lastRight.distMm,
                      (int)g_centering.lastFront.distMm,
                      g_goalGx, g_goalGy);
        }
    }
}

/* Fast path: discrete segment executor -------------------------------------*/

static void planning_fast_path(PerceptionSnapshot_t *snap, Pose_t *pose)
{
    planning_extract_segment_walls(snap);

    if (g_pwmSatTimeout > 0) {
        g_pwmSatTimeout--;
    }

    if (planning_goal_confirmed(pose)) {
        planning_complete_goal(pose);
        return;
    }

    switch (g_segState) {
    case SEG_STOP: {
        app_control_set_velocity_command(0.0f, 0.0f);

        int rgx, rgy;
        planning_pose_to_grid(pose, &rgx, &rgy);
        planning_verify_known_walls(pose, rgx, rgy);
        planning_snap_path_index_to_cell(rgx, rgy);

        if (planning_goal_confirmed(pose)) {
            planning_complete_goal(pose);
            return;
        }

        if (!g_goalValid || g_pathLen <= 0 || g_pathIdx >= g_pathLen - 1) {
            return;
        }

        if (g_pathX[g_pathIdx] != rgx || g_pathY[g_pathIdx] != rgy) {
            planning_snap_path_index_to_cell(rgx, rgy);
            if (g_pathX[g_pathIdx] != rgx || g_pathY[g_pathIdx] != rgy) {
                g_pathLen = 0;
                APP_DEBUG("[PLAN] Robot cell (%d,%d) off path, request replan\r\n",
                          rgx, rgy);
                return;
            }
        }

        MazeHeading_t desiredDir;
        if (!direction_between_cells(g_pathX[g_pathIdx], g_pathY[g_pathIdx],
                                     g_pathX[g_pathIdx + 1], g_pathY[g_pathIdx + 1],
                                     &desiredDir)) {
            g_pathLen = 0;
            APP_DEBUG("[PLAN] Invalid path step at idx=%d\r\n", g_pathIdx);
            return;
        }

        if (!maze_is_open(g_pathX[g_pathIdx], g_pathY[g_pathIdx],
                          maze_dir_to_flag(desiredDir))) {
            g_pathLen = 0;
            APP_DEBUG("[PLAN] Path expects turn through wall at (%d,%d)\r\n",
                      g_pathX[g_pathIdx], g_pathY[g_pathIdx]);
            return;
        }

        MazeHeading_t currentDir = heading_to_maze_dir(app_control_get_fused_heading());
        if (currentDir != desiredDir) {
            if (!planning_lidar_confirms_open(currentDir, desiredDir)) {
                g_pathLen = 0;
                APP_DEBUG("[PLAN] SEG_STOP turn opening blocked L=%d R=%d F=%d\r\n",
                          (int)g_centering.lastLeft.distMm,
                          (int)g_centering.lastRight.distMm,
                          (int)g_centering.lastFront.distMm);
                return;
            }

            float current = app_control_get_fused_heading();
            float desired = maze_dir_to_heading(desiredDir);
            g_turnTargetHeading = normalize_angle(current +
                                  normalize_angle(desired - current));
            g_turnTimeoutCnt = 0;
            g_segState = SEG_TURN;
            app_control_disable_heading_hold();
            APP_DEBUG("[PLAN] SEG_TURN idx=%d target=%ddeg\r\n",
                      g_pathIdx, (int)(g_turnTargetHeading * 57.2958f));
        } else {
            /*
             * Check whether the path ahead is clear.
             *
             * Use the raw median distance (distMm) directly rather than the
             * centering "reliable" flag, because front-window LiDAR points
             * often have high spread (blind-zone 80mm + far readings >3m)
             * that falsely clears the reliable bit through the spread check.
             *
             * If distMm == 0 (no valid points at all) the comparison fails
             * safely (0 < CENTER_WALL_PRESENT_MM → blocked).
             */
            bool frontClear = (g_centering.lastFront.distMm >
                               CENTER_WALL_PRESENT_MM);
            if (maze_is_open(g_pathX[g_pathIdx], g_pathY[g_pathIdx],
                             maze_dir_to_flag(currentDir)) &&
                !frontClear) {
                APP_DEBUG("[PLAN] SEG_STOP front blocked (%dmm), replan\r\n",
                          (int)g_centering.lastFront.distMm);
                g_pathLen = 0;
                return;
            }

            g_segmentStartX = pose->x;
            g_segmentStartY = pose->y;
            g_segState = SEG_FORWARD;
            app_control_set_velocity(SEGMENT_FORWARD_SPEED_MPS);
            APP_DEBUG("[PLAN] SEG_FORWARD idx=%d (%d,%d)->(%d,%d)\r\n",
                      g_pathIdx,
                      g_pathX[g_pathIdx], g_pathY[g_pathIdx],
                      g_pathX[g_pathIdx + 1], g_pathY[g_pathIdx + 1]);
        }
        break;
    }

    case SEG_FORWARD: {
        float dist = segment_distance_from_start(pose);
        bool frontClose = g_centering.lastFront.reliable &&
                          g_centering.lastFront.distMm < SEGMENT_FRONT_STOP_MM;

        if (dist >= SEGMENT_CELL_SIZE_M || frontClose) {
            app_control_set_velocity_command(0.0f, 0.0f);
            if (g_pathIdx < g_pathLen - 1) {
                g_pathIdx++;
            }
            if (g_pathIdx >= 0 && g_pathIdx < g_pathLen) {
                float cx, cy;
                maze_grid_to_world(g_pathX[g_pathIdx], g_pathY[g_pathIdx],
                                   &cx, &cy);
                app_control_set_pose(cx, cy, app_control_get_fused_heading());
            }
            g_segState = SEG_STOP;
            g_pathLen = 0;
            centering_init(&g_centering);
            APP_DEBUG("[PLAN] SEG_FORWARD done d=%dmm front=%d idx=%d\r\n",
                      (int)(dist * 1000.0f),
                      (int)g_centering.lastFront.distMm,
                      g_pathIdx);
        } else {
            app_control_set_velocity(SEGMENT_FORWARD_SPEED_MPS);
        }
        break;
    }

    case SEG_TURN: {
        float current = app_control_get_fused_heading();
        float err = normalize_angle(g_turnTargetHeading - current);
        float errAbs = fabsf(err);

        if (errAbs < SEGMENT_HEADING_TOL_RAD) {
            app_control_set_velocity_command(0.0f, 0.0f);
            app_control_enable_heading_hold();
            g_segState = SEG_STOP;
            g_pathLen = 0;
            centering_init(&g_centering);
            APP_DEBUG("[PLAN] SEG_TURN done err=%ddeg\r\n",
                      (int)(errAbs * 57.2958f));
        } else if (++g_turnTimeoutCnt >= SEGMENT_TURN_TIMEOUT_CYCLES) {
            app_control_set_velocity_command(0.0f, 0.0f);
            if (errAbs < SEGMENT_TURN_ACCEPT_RAD) {
                app_control_enable_heading_hold();
                g_segState = SEG_STOP;
                g_pathLen = 0;
                centering_init(&g_centering);
                APP_DEBUG("[PLAN] SEG_TURN accepted timeout err=%ddeg\r\n",
                          (int)(errAbs * 57.2958f));
            } else {
                g_segState = SEG_STALL_RECOVER;
                g_stallPhase = 1;
                g_stallCnt = STALL_REVERSE_CYCLES;
                APP_DEBUG("[PLAN] SEG_TURN timeout err=%ddeg -> STALL\r\n",
                          (int)(errAbs * 57.2958f));
            }
        } else {
            float sign = (err > 0.0f) ? 1.0f : -1.0f;
            app_control_set_velocity_command(0.0f,
                                             SEGMENT_TURN_SPEED_RADS * sign);
        }
        break;
    }

    case SEG_ARRIVED: {
        if (!g_exitReverseActive) {
            app_control_set_velocity_command(0.0f, 0.0f);
            break;
        }

        float dx = pose->x - g_reverseExitStartX;
        float dy = pose->y - g_reverseExitStartY;
        float dist = sqrtf(dx * dx + dy * dy);

        g_reverseExitCnt++;
        if (dist >= MAZE_REVERSE_EXIT_DIST_M ||
            g_reverseExitCnt >= MAZE_REVERSE_EXIT_TIMEOUT_CYCLES) {
            app_control_set_velocity_command(0.0f, 0.0f);
            g_exitReverseActive = false;
            APP_DEBUG("[PLAN] Reverse exit done: d=%dmm cycles=%d\r\n",
                      (int)(dist * 1000.0f), g_reverseExitCnt);
            planning_notify_supervisor(PLAN_EVT_GOAL_REACHED);
        } else {
            app_control_set_velocity_command(REVERSE_SPEED_MPS, 0.0f);
        }
        break;
    }

    case SEG_STALL_RECOVER: {
        g_stallCnt--;
        if (g_stallPhase == 1) {
            app_control_set_velocity_command(REVERSE_SPEED_MPS, 0.0f);
            if (g_stallCnt <= 0) {
                g_stallPhase = 2;
                g_stallCnt = STALL_TURN_CYCLES;
            }
        } else {
            app_control_set_velocity_command(0.0f, STALL_TURN_RADS);
            if (g_stallCnt <= 0) {
                g_stallPhase = 0;
                g_segState = SEG_STOP;
                g_pathLen = 0;
                centering_init(&g_centering);
            }
        }
        break;
    }
    }
}

/* Slow path: OGM + A* + Frontier -------------------------------------------*/

static void planning_slow_path(PerceptionSnapshot_t *snap, Pose_t *pose)
{
#if FIXED_MAZE_ENABLED
    (void)snap;

    int rgx, rgy;
    planning_pose_to_grid(pose, &rgx, &rgy);

    /* heartbeat merged into fast-path seg= log */
#else
    map_update_scan(&g_map, pose->x, pose->y, pose->theta,
                    snap->lidarDist, MAP_UPDATE_DOWNSAMPLE);

    int rgx, rgy;
    map_world_to_grid(&g_map, pose->x, pose->y, &rgx, &rgy);

    {
        static int ogmHbc = 0;
        if (++ogmHbc >= 40) {
            ogmHbc = 0;
            int freeCnt = 0, occCnt = 0, unkCnt = 0;
            for (int gy = 0; gy < MAP_CELLS; gy++) {
                for (int gx = 0; gx < MAP_CELLS; gx++) {
                    uint8_t c = g_map.cells[gy][gx];
                    if (c == MAP_FREE) freeCnt++;
                    else if (c == MAP_OCCUPIED) occCnt++;
                    else unkCnt++;
                }
            }
            int total = freeCnt + occCnt + unkCnt;
            int pct = (total > 0) ? ((freeCnt + occCnt) * 100 / total) : 0;
            APP_DEBUG("[PLAN] OGM: free=%d occ=%d unk=%d explored=%d%% robot=(%d,%d)\r\n",
                      freeCnt, occCnt, unkCnt, pct, rgx, rgy);
        }
    }
#endif

    if (planning_goal_confirmed(pose)) {
        planning_complete_goal(pose);
        return;
    }

    SystemMode_t mode = g_systemMode;

#if FIXED_MAZE_ENABLED
    if (mode == SYS_MODE_EXPLORE) {
        planning_notify_supervisor(PLAN_EVT_EXPLORE_DONE);
        return;
    }

    if ((mode == SYS_MODE_GO_EXIT || mode == SYS_MODE_RETURN_HOME) &&
        g_goalValid) {
        bool needReplan = false;

        if (g_pathLen <= 0 || g_pathIdx >= g_pathLen) {
            needReplan = true;
        } else {
            planning_snap_path_index_to_cell(rgx, rgy);
            if (!planning_cell_on_current_path(rgx, rgy)) {
                needReplan = true;
            }
        }

        if (needReplan && g_segState == SEG_STOP) {
            int len = maze_astar_find(rgx, rgy, g_goalGx, g_goalGy,
                                      g_pathX, g_pathY, ASTAR_MAX_PATH);
            if (len > 0) {
                g_pathLen = len;
                g_pathIdx = 0;
                APP_DEBUG("[PLAN] Maze A* start=(%d,%d) goal=(%d,%d) len=%d\r\n",
                          rgx, rgy, g_goalGx, g_goalGy, len);
            } else {
                g_pathLen = 0;
                APP_DEBUG("[PLAN] Maze A* failed start=(%d,%d) goal=(%d,%d)\r\n",
                          rgx, rgy, g_goalGx, g_goalGy);
            }
        }
    }
#else
    if (g_pathLen > 0 && g_pathIdx < g_pathLen) {
        int oldIdx = g_pathIdx;
        while (g_pathIdx < g_pathLen - 1) {
            int dist = grid_manhattan(rgx, rgy, g_pathX[g_pathIdx], g_pathY[g_pathIdx]);
            if (dist <= 2) {
                g_pathIdx++;
            } else {
                break;
            }
        }
        if (g_pathIdx != oldIdx) {
            APP_DEBUG("[PLAN] Waypoint advance: idx %d -> %d len=%d\r\n",
                      oldIdx, g_pathIdx, g_pathLen);
        }
    }

    if (mode == SYS_MODE_EXPLORE) {
        g_exploreTotalCycles++;
        if (g_exploreTotalCycles >= EXPLORE_TIMEOUT_CYCLES) {
            APP_DEBUG("[PLAN] Explore timeout\r\n");
            planning_notify_supervisor(PLAN_EVT_EXPLORE_DONE);
            g_exploreTotalCycles = 0;
            return;
        }
    }

    switch (mode) {
    case SYS_MODE_EXPLORE: {
        if (g_frontierCooldown > 0) {
            g_frontierCooldown--;
            break;
        }

        int fx, fy;
        if (map_find_nearest_frontier(&g_map, rgx, rgy, &fx, &fy)) {
            g_noFrontierCycles = 0;
            int len = map_astar_find(&g_map, rgx, rgy, fx, fy,
                                     g_pathX, g_pathY, ASTAR_MAX_PATH);
            if (len > 0) {
                g_pathLen = len;
                g_pathIdx = 0;
            }
            g_frontierCooldown = FRONTIER_COOLDOWN_CYCLES;
        } else {
            g_noFrontierCycles++;
            if (g_noFrontierCycles >= NO_FRONTIER_TIMEOUT_CYCLES) {
                APP_DEBUG("[PLAN] No frontier for %d cycles\r\n",
                          g_noFrontierCycles);
                planning_notify_supervisor(PLAN_EVT_EXPLORE_DONE);
                g_noFrontierCycles = 0;
            }
        }
        break;
    }

    case SYS_MODE_GO_EXIT:
    case SYS_MODE_RETURN_HOME: {
        if (!g_goalValid) break;
        if (g_pathLen > 0 && g_pathIdx < g_pathLen) break;

        int len = map_astar_find(&g_map, rgx, rgy, g_goalGx, g_goalGy,
                                 g_pathX, g_pathY, ASTAR_MAX_PATH);
        if (len > 0) {
            g_pathLen = len;
            g_pathIdx = 0;
            APP_DEBUG("[PLAN] OGM A* start=(%d,%d) goal=(%d,%d) len=%d\r\n",
                      rgx, rgy, g_goalGx, g_goalGy, len);
        } else {
            g_pathLen = 0;
            APP_DEBUG("[PLAN] OGM A* failed start=(%d,%d) goal=(%d,%d)\r\n",
                      rgx, rgy, g_goalGx, g_goalGy);
        }
        break;
    }

    default:
        break;
    }
#endif
}

/* Exported functions --------------------------------------------------------*/

int app_planning_init(void)
{
    centering_init(&g_centering);
    map_init(&g_map, 0.0f, 0.0f);

    g_segState = SEG_STOP;
    g_pathLen = 0;
    g_pathIdx = 0;
    g_goalValid = false;
    g_frontierCooldown = 0;
    g_noFrontierCycles = 0;
    g_exploreTotalCycles = 0;
    g_slowDivider = 0;
    g_exitReverseActive = false;

    g_planningOutput.targetLinearVel = 0.0f;
    g_planningOutput.targetAngularVel = 0.0f;
    g_planningOutput.hasTarget = false;
    g_planningOutput.goalReached = false;

    APP_DEBUG("[APP_PLAN] V4.1 segment nav + fixed maze %dx%d exit=(%d,%d) path=14steps\r\n",
              MAZE_CELLS, MAZE_CELLS, MAZE_EXIT_GX, MAZE_EXIT_GY);

    BaseType_t xRet = xTaskCreate(planning_task_entry,
                                  "PlanningTask",
                                  PLANNING_TASK_STACK_DEPTH,
                                  NULL,
                                  PLANNING_TASK_PRIORITY,
                                  &g_planningTaskHandle);
    if (xRet != pdPASS) {
        APP_DEBUG("[APP_PLAN] Failed to create PlanningTask\r\n");
        return -1;
    }
    return 0;
}

const Map_t *app_planning_get_map(void)
{
    return &g_map;
}

void app_planning_set_goal(int gx, int gy)
{
#if FIXED_MAZE_ENABLED
    if (!maze_in_bounds(gx, gy)) {
        APP_DEBUG("[APP_PLAN] Invalid maze goal (%d,%d), using exit (%d,%d)\r\n",
                  gx, gy, MAZE_EXIT_GX, MAZE_EXIT_GY);
        gx = MAZE_EXIT_GX;
        gy = MAZE_EXIT_GY;
    }
#endif
    g_goalGx = gx;
    g_goalGy = gy;
    g_goalValid = true;
    g_pathLen = 0;
    g_pathIdx = 0;
    g_segState = SEG_STOP;
    g_exitReverseActive = false;
    g_frontierCooldown = 0;
    centering_init(&g_centering);
    APP_DEBUG("[APP_PLAN] Goal set: (%d,%d)\r\n", gx, gy);
}

void app_planning_notify_pwm_saturated(void)
{
    g_pwmSatTimeout = 25;
}

void app_planning_notify_stall(void)
{
    g_segState = SEG_STALL_RECOVER;
    g_stallPhase = 1;
    g_stallCnt = STALL_REVERSE_CYCLES;
}
