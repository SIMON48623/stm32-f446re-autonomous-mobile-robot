/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_test_maze.h
 *
 * @author Yuzhang Wu
 *
 * @brief Maze field test module — structured incremental testing for the
 *        5×5 grid maze with 90° corners.
 *
 * Test philosophy: incrementally validate each layer before full autonomous run.
 *   Phase 1 (safe, stationary): Map build → A* dry run → Frontier detection
 *   Phase 2 (low-speed motion): Wall-follow cal → 90° turn cal → Segment drive
 *   Phase 3 (full auto): EXPLORE → GO_EXIT → RETURN_HOME
 *
 * All tests use integer-only printf (STM32 compatible) with structured tags.
 *
 * @version V1.0 2026-5-21
 *
 *****************************************************************************/

#ifndef APP_TEST_MAZE_H
#define APP_TEST_MAZE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Exported constants --------------------------------------------------------*/

/** @brief Test selection — set g_maze_test_id before calling test_maze_run() */
#define MAZE_TEST_STATIONARY_MAP   1   /**< Phase 1: stationary map build + print */
#define MAZE_TEST_ASTAR_DRYRUN     2   /**< Phase 1: A* path find + print map */
#define MAZE_TEST_FRONTIER         3   /**< Phase 1: frontier detection test */
#define MAZE_TEST_WALL_FOLLOW_CAL  4   /**< Phase 2: wall-follow in straight corridor */
#define MAZE_TEST_TURN_90_CAL      5   /**< Phase 2: timed 90° in-place turn test */
#define MAZE_TEST_SEGMENT_DRIVE    6   /**< Phase 2: straight segment odometry check */
#define MAZE_TEST_FULL_AUTO        7   /**< Phase 3: full EXPLORE→EXIT→HOME run */

/* Exported variables --------------------------------------------------------*/

/** @brief Active test ID — set before calling test_maze_run() */
extern int g_maze_test_id;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize maze test module
 * @return 0 on success
 */
int test_maze_init(void);

/**
 * @brief Run the currently selected maze test (g_maze_test_id)
 * @return 0 on success/pass, negative on failure
 * @note  Call this from StartTask1 or a dedicated test task.
 *        Prints detailed structured logs via APP_DEBUG.
 */
int test_maze_run(void);

/**
 * @brief Print ASCII visualization of the current OGM via serial
 * @note  Legend: '#'=wall '.'=free ' '=unknown 'R'=robot 'S'=start 'E'=exit
 *        Prints the full 35×35 grid row by row with coordinate labels.
 */
void test_maze_print_map(void);

/**
 * @brief Print a simplified OGM legend and corner markers
 */
void test_maze_print_map_legend(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_TEST_MAZE_H */
