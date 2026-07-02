/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file test_unit.h
 *
 * @author Yuzhang Wu
 *
 * @brief Unit test module — motor PID, OLED, MPU6500
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

#ifndef TEST_UNIT_H
#define TEST_UNIT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/** @brief Number of float channels in telemetry frame */
#define TEST_CH_COUNT       3

/** @brief Telemetry frame tail bytes (Vofa+ compatible) */
#define TEST_FRAME_TAIL_0   0x00
#define TEST_FRAME_TAIL_1   0x00
#define TEST_FRAME_TAIL_2   0x80
#define TEST_FRAME_TAIL_3   0x7f

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Telemetry frame structure for Vofa+ / serial debug
 * @note  Binary format: [float * CH_COUNT] [tail 4 bytes]
 */
typedef struct {
    float fdata[TEST_CH_COUNT];
    uint8_t tail[4];
} TestFrame_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize unit test module
 * @return 0 on success, negative error code on failure
 */
int test_unit_init(void);

/**
 * @brief Run motor PID speed closed-loop test
 * @param[in] targetRpm : Target speed in rpm
 * @return 0 on success, negative error code on failure
 */
int test_motor_pid(float targetRpm);

/**
 * @brief Run OLED display test
 * @return 0 on success, negative error code on failure
 */
int test_oled_display(void);

/**
 * @brief Odometry verification test — reads encoders and prints pose
 * @return 0 on success (never returns in current implementation)
 * @note    Manually rotate wheels or drive robot to verify odometry tracking
 */
int test_odometry(void);

/**
 * @brief Run square path test
 * @note  Uses odometry distance and IMU-fused heading to drive a 40 cm square
 */
void square_path_test(void);

/**
 * @brief Run MPU6500 Euler angle read test
 * @param[out] pitch : Pitch angle output (degrees)
 * @param[out] roll  : Roll angle output (degrees)
 * @param[out] yaw   : Yaw angle output (degrees)
 * @return 0 on success, negative error code on failure
 */
int test_mpu6500_read(float *pitch, float *roll, float *yaw);

/**
 * @brief Send telemetry frame via USART1 (binary format)
 * @param[in] frame : Pointer to frame structure
 * @return 0 on success, negative error code on failure
 */
int test_send_frame(const TestFrame_t *frame);
/**
 * @brief Run stationary LiDAR diagnostics for the L-corner test setup
 * @note  Prints key ranges and wall-follow/VFH decisions for the current scene
 */
int test_lcorner_lidar_diag(void);

/**
 * @brief Wall-follow pure output test — motor power OFF
 * @note  Place robot parallel to right wall at ~300mm. Prints raw wall-follow
 *        P-controller internals: wallDist, distError, omega (before/after clamp),
 *        angleError, look-angle raw values, forward danger, and final (v,ω).
 *        VFH and corner-trap are also computed for reference.
 */
int test_wall_follow_diag(void);


    /**
     * @brief Send MPU6500 Euler angles as telemetry frame
     * @param[in] pitch : Pitch angle (degrees)
     * @param[in] roll  : Roll angle (degrees)
     * @param[in] yaw   : Yaw angle (degrees)
     * @return 0 on success, negative error code on failure
     */
    int test_send_mpu6500_frame(float pitch, float roll, float yaw);

/**
 * @brief OGM stationary build test — verify ray-casting from live LiDAR
 * @note  Needs LiDAR + PerceptionTask. Robot must stay stationary.
 */
void test_ogm_build(void);

/**
 * @brief A* pathfinding test on synthetic map (no LiDAR needed)
 */
void test_astar_plan(void);

/**
 * @brief Frontier BFS search test on synthetic map (no LiDAR needed)
 */
void test_frontier_search(void);

#ifdef __cplusplus
}
#endif

#endif /* TEST_UNIT_H */
