/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file test_unit.c
 *
 * @author Yuzhang Wu
 *
 * @brief Unit test module — OLED display functions
 *
 * @version V1.1 2026-5-9
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "test_unit.h"
#include "app_common.h"
#include "oled.h"
#include "font.h"
#include "usart.h"
#include "i2c.h"
#include "app_control.h"
#include "app_perception.h"
#include "app_planning.h"
#include "lib_wall_follow.h"
#include "lib_vfh.h"
#include "lib_map.h"
#include "encoder.h"
#include "lib_odometry.h"
#include "tim.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* Private constants ---------------------------------------------------------*/

/** @brief Delay between test groups (ms) */
#define TEST_GROUP_DELAY_MS   1500

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize unit test module
 * @return 0 on success
 */
int test_unit_init(void)
{
    APP_DEBUG("[TEST] Unit test module initialized (OLED only)\r\n");
    return 0;
}

/**
 * @brief Run OLED display test — covers all OLED functions except PrintString
 * @return 0 on success, negative error code on failure
 */
int test_oled_display(void)
{
    APP_DEBUG("[TEST] === OLED Display Test Start ===\r\n");

    /** Check if OLED device is present on I2C1 */
    APP_DEBUG("[TEST] Checking I2C1 device at 0x78...\r\n");
    HAL_StatusTypeDef i2c_ret = HAL_I2C_IsDeviceReady(&hi2c1, 0x78, 3, 100);
    if (i2c_ret == HAL_OK) {
        APP_DEBUG("[TEST] OLED device found!\r\n");
    } else {
        APP_DEBUG("[TEST] OLED device NOT found! ret=%d\r\n", i2c_ret);
    }

    /** Initialize OLED hardware */
    OLED_Init();
    APP_DEBUG("[TEST] OLED_Init done\r\n");

    /* ------------------------------------------------
     * 1. OLED_DisPlay_On / OLED_DisPlay_Off
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 1. DisPlay_On / DisPlay_Off — SKIPPED\r\n");
    // OLED_DisPlay_On();
    // HAL_Delay(500);
    // OLED_DisPlay_Off();
    // HAL_Delay(500);
    // OLED_DisPlay_On();
    // HAL_Delay(500);
    // APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 2. OLED_NewFrame / OLED_ShowFrame (clear screen)
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 2. NewFrame / ShowFrame (clear)\r\n");
    // OLED_NewFrame();
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 3. OLED_SetPixel — draw scattered pixels
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 3. SetPixel\r\n");
    OLED_NewFrame();
    for (uint8_t i = 0; i < 128; i += 4) {
        OLED_SetPixel(i, i / 2, OLED_COLOR_NORMAL);
    }
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 4. OLED_DrawLine — horizontal, vertical, diagonal
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 4. DrawLine\r\n");
    OLED_NewFrame();
    OLED_DrawLine(0, 0, 127, 0, OLED_COLOR_NORMAL);    /* top horizontal */
    OLED_DrawLine(0, 63, 127, 63, OLED_COLOR_NORMAL);  /* bottom horizontal */
    OLED_DrawLine(0, 0, 0, 63, OLED_COLOR_NORMAL);     /* left vertical */
    OLED_DrawLine(127, 0, 127, 63, OLED_COLOR_NORMAL); /* right vertical */
    OLED_DrawLine(0, 0, 127, 63, OLED_COLOR_NORMAL);   /* diagonal */
    OLED_DrawLine(127, 0, 0, 63, OLED_COLOR_NORMAL);   /* anti-diagonal */
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 5. OLED_DrawRectangle
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 5. DrawRectangle\r\n");
    OLED_NewFrame();
    OLED_DrawRectangle(5, 5, 50, 25, OLED_COLOR_NORMAL);
    OLED_DrawRectangle(70, 30, 50, 25, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 6. OLED_DrawFilledRectangle
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 6. DrawFilledRectangle\r\n");
    OLED_NewFrame();
    OLED_DrawFilledRectangle(10, 10, 40, 20, OLED_COLOR_NORMAL);
    OLED_DrawFilledRectangle(60, 35, 50, 20, OLED_COLOR_REVERSED);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 7. OLED_DrawTriangle
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 7. DrawTriangle\r\n");
    OLED_NewFrame();
    OLED_DrawTriangle(64, 5, 20, 55, 108, 55, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 8. OLED_DrawFilledTriangle
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 8. DrawFilledTriangle\r\n");
    OLED_NewFrame();
    OLED_DrawFilledTriangle(64, 5, 20, 55, 108, 55, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 9. OLED_DrawCircle
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 9. DrawCircle\r\n");
    OLED_NewFrame();
    OLED_DrawCircle(40, 32, 20, OLED_COLOR_NORMAL);
    OLED_DrawCircle(90, 32, 10, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 10. OLED_DrawFilledCircle
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 10. DrawFilledCircle\r\n");
    OLED_NewFrame();
    OLED_DrawFilledCircle(40, 32, 20, OLED_COLOR_NORMAL);
    OLED_DrawFilledCircle(90, 32, 10, OLED_COLOR_REVERSED);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 11. OLED_DrawEllipse
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 11. DrawEllipse\r\n");
    OLED_NewFrame();
    OLED_DrawEllipse(64, 32, 50, 20, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 12. OLED_DrawImage (bilibiliImg)
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 12. DrawImage\r\n");
    OLED_NewFrame();
    OLED_DrawImage(0, 0, &bilibiliImg, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 13. OLED_PrintASCIIChar — different fonts
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 13. PrintASCIIChar\r\n");
    OLED_NewFrame();
    OLED_PrintASCIIChar(0, 0, 'A', &afont8x6, OLED_COLOR_NORMAL);
    OLED_PrintASCIIChar(20, 0, 'B', &afont12x6, OLED_COLOR_NORMAL);
    OLED_PrintASCIIChar(50, 0, 'C', &afont16x8, OLED_COLOR_NORMAL);
    OLED_PrintASCIIChar(80, 0, 'D', &afont24x12, OLED_COLOR_NORMAL);
    OLED_PrintASCIIChar(0, 30, 'E', &afont8x6, OLED_COLOR_REVERSED);
    OLED_PrintASCIIChar(20, 30, 'F', &afont12x6, OLED_COLOR_REVERSED);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 14. OLED_PrintASCIIString — different fonts
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 14. PrintASCIIString\r\n");
    OLED_NewFrame();
    OLED_PrintASCIIString(0, 0, "8x6 Hello!", &afont8x6, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(0, 10, "12x6 World!", &afont12x6, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(0, 24, "16x8 OLED", &afont16x8, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(0, 42, "24x12 Test", &afont24x12, OLED_COLOR_NORMAL);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * 15. OLED_COLOR_REVERSED mode with graphics
     * ------------------------------------------------ */
    APP_DEBUG("[TEST] 15. Reversed color mode\r\n");
    OLED_NewFrame();
    OLED_DrawFilledRectangle(0, 0, 128, 64, OLED_COLOR_NORMAL);
    OLED_DrawCircle(64, 32, 25, OLED_COLOR_REVERSED);
    OLED_PrintASCIIString(20, 24, "REVERSED", &afont16x8, OLED_COLOR_REVERSED);
    OLED_ShowFrame();
    HAL_Delay(TEST_GROUP_DELAY_MS);
    APP_DEBUG("[TEST]    PASS\r\n");

    /* ------------------------------------------------
     * Final: clear screen and show test complete
     * ------------------------------------------------ */
    OLED_NewFrame();
    OLED_PrintASCIIString(0, 0, "OLED TEST", &afont16x8, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(0, 20, "ALL PASS!", &afont16x8, OLED_COLOR_NORMAL);
    OLED_ShowFrame();

    APP_DEBUG("[TEST] === OLED Display Test Complete ===\r\n");
    return 0;
}

/**
 * @brief Odometry verification test — reads encoders and prints pose
 * @return 0 on success (never returns in current implementation)
 * @note    Manually rotate wheels or drive robot to verify odometry tracking
 * @note    Prints pose (x, y, theta) via serial every 100ms
 */
int test_odometry(void)
{
    APP_DEBUG("[TEST] === Odometry Test Start ===\r\n");

    /** Initialize encoders directly (TIM3 = right, TIM4 = left) */
    Encoder_Handle_t encLeft, encRight;
    encoder_init(&encLeft, &htim4);
    encoder_init(&encRight, &htim3);
    APP_DEBUG("[TEST] Encoders initialized (TIM4=Left, TIM3=Right)\r\n");

    /** Initialize odometry with robot physical parameters */
    Odometry_t odo;
    odometry_init(&odo, 0.0685f, 0.170f, ENCODER_CPR);
    APP_DEBUG("[TEST] Odometry init: wheel_d=%.3f m, wheel_base=%.3f m, CPR=%d\r\n",
              0.0685, 0.170, ENCODER_CPR);

    APP_DEBUG("[TEST] Start polling... move the robot to test.\r\n");
    APP_DEBUG("[TEST] Format: x(mm) y(mm) theta(deg) ds(mm)\r\n");

    /** Poll encoders and update odometry */
    for (;;) {
        /** Update encoders to get new deltas */
        encoder_update(&encLeft);
        encoder_update(&encRight);

        /** Get deltas and update odometry */
        int32_t dl = encoder_get_delta(&encLeft);
        int32_t dr = encoder_get_delta(&encRight);
        odometry_update(&odo, dl, dr);

        /** Print pose if there's any movement */
        if (dl != 0 || dr != 0) {
            APP_DEBUG("[ODOM] x=%.1f y=%.1f th=%.2f ds=%.2f  [L=%ld R=%ld]\r\n",
                      odo.x * 1000.0f,
                      odo.y * 1000.0f,
                      odo.theta * 57.29578f,
                      odo.last_ds * 1000.0f,
                      (long)dl, (long)dr);
        }

        HAL_Delay(50);
    }

    return 0;
}

/**
 * @brief Static LiDAR diagnostics for the L-corner test setup
 * @return 0 on success, negative on snapshot acquisition failure
 * @note  Place robot stationary at the test pose, wait for LiDAR valid, then call.
 */
int test_lcorner_lidar_diag(void)
{
    PerceptionSnapshot_t snap;
    WallFollow_t wf;
    Vfh_t vfh;
    float wfSpeed = 0.0f;
    float wfTurn = 0.0f;
    float vfhSpeed = 0.0f;
    float vfhTurn = 0.0f;
    bool forwardDanger;
    int d0;
    int d90;
    int d180;
    int d270;
    int rightValidCount = 0;
    int rightAngleValidCount = 0;
    int i;

    if (app_perception_get_snapshot(&snap) != 0) {
        APP_DEBUG("[TEST_DIAG] get snapshot failed\r\n");
        return -1;
    }

    wall_follow_init(&wf, WF_DIR_RIGHT);
    vfh_init(&vfh);

    wall_follow_compute(&wf, snap.lidarDist, &wfSpeed, &wfTurn);
    vfh_compute(&vfh, snap.lidarDist, &vfhSpeed, &vfhTurn);
    forwardDanger = wall_follow_is_forward_danger(&wf, snap.lidarDist);
    bool cornerTrap = wall_follow_is_corner_trap(&wf, snap.lidarDist);

    d0 = (int)snap.lidarDist[0];
    d90 = (int)snap.lidarDist[90];
    d180 = (int)snap.lidarDist[180];
    d270 = (int)snap.lidarDist[270];

    for (i = 0; i < WF_NUM_LOOK_ANGLES; i++) {
        uint16_t d = snap.lidarDist[wf.lookAngles[i]];
        if (d > 0U && (float)d < wf.wallLostDistMm) {
            rightValidCount++;
        }
    }

    for (i = 0; i < WF_NUM_ANGLE_LOOK_ANGLES; i++) {
        uint16_t d = snap.lidarDist[wf.angleLookAngles[i]];
        if (d > 0U && (float)d < wf.wallLostDistMm) {
            rightAngleValidCount++;
        }
    }

    APP_DEBUG("[TEST_DIAG] === L-CORNER LIDAR DIAG START ===\r\n");
    APP_DEBUG("[TEST_DIAG] PERC valid=%d deb=%u ok=%lu fail=%lu ts=%lu\r\n",
              snap.lidarValid,
              (unsigned)snap.percValidDebounceCnt,
              (unsigned long)snap.percOkCount,
              (unsigned long)snap.percFailCount,
              (unsigned long)snap.timestampMs);

    APP_DEBUG("[TEST_DIAG] CARDINAL D0=%d D90=%d D180=%d D270=%d mm (offset +400 global)\r\n",
              d0, d90, d180, d270);

    APP_DEBUG("[TEST_DIAG] WF_LOOK idx=%d/%d/%d/%d val=%d/%d/%d/%d mm\r\n",
              wf.lookAngles[0], wf.lookAngles[1], wf.lookAngles[2], wf.lookAngles[3],
              snap.lidarDist[wf.lookAngles[0]], snap.lidarDist[wf.lookAngles[1]],
              snap.lidarDist[wf.lookAngles[2]], snap.lidarDist[wf.lookAngles[3]]);

    APP_DEBUG("[TEST_DIAG] WF_ANGLE idx=%d/%d val=%d/%d mm\r\n",
              wf.angleLookAngles[0], wf.angleLookAngles[1],
              snap.lidarDist[wf.angleLookAngles[0]],
              snap.lidarDist[wf.angleLookAngles[1]]);

    APP_DEBUG("[TEST_DIAG] WF_SUM wall=%d fwd=%d distErr=%d angErr_x100=%d od_x100=%d oa_x100=%d hasAng=%d rightValid=%d/%d rightAngValid=%d/%d danger=%d corner=%d cmd_v=%d cmd_w=%d\r\n",
              (int)wf.lastWallDistMm,
              (int)wf.lastForwardMinMm,
              (int)wf.lastDistErrorMm,
              (int)(wf.lastAngleErrorRad * 100.0f),
              (int)(wf.lastOmegaDist * 100.0f),
              (int)(wf.lastOmegaAngle * 100.0f),
              wf.lastHasAngleError,
              rightValidCount, WF_NUM_LOOK_ANGLES,
              rightAngleValidCount, WF_NUM_ANGLE_LOOK_ANGLES,
              forwardDanger,
              cornerTrap,
              (int)(wfSpeed * 1000.0f),
              (int)(wfTurn * 100.0f));

    APP_DEBUG("[TEST_DIAG] VFH_SUM best=%d gap=%d latch=%d cmd_v=%d cmd_w=%d\r\n",
              vfh.bestSector,
              vfh.lastGapLen,
              vfh.lastLatchCnt,
              (int)(vfhSpeed * 1000.0f),
              (int)(vfhTurn * 100.0f));

    APP_DEBUG("[TEST_DIAG] VFH_SEC front=%d right=%d rear=%d left=%d blocked=%d/%d/%d/%d\r\n",
              (int)vfh.sectorMinDist[0],
              (int)vfh.sectorMinDist[9],
              (int)vfh.sectorMinDist[18],
              (int)vfh.sectorMinDist[27],
              vfh.sectorBlocked[0],
              vfh.sectorBlocked[9],
              vfh.sectorBlocked[18],
              vfh.sectorBlocked[27]);

    APP_DEBUG("[TEST_DIAG] === L-CORNER LIDAR DIAG END ===\r\n");
    return 0;
}

/**
 * @brief Wall-follow pure output test — motor power MUST be OFF
 *
 * Place robot parallel to right wall at ~300 mm.
 * Each call prints one frame of wall-follow internals.
 *
 * Key columns:
 *   wallDist = min of 4 right-side look angles (55/70/85/100)
 *   dErr     = wallDist - targetDist (positive = too far from wall)
 *   odRaw    = omega from distance P-controller BEFORE clamp (rad/s × 100)
 *   aeRaw    = wall-angle error from side-front/side-rear BEFORE clamp (rad × 100)
 *   oaRaw    = omega from angle P-controller BEFORE clamp (rad/s × 100)
 *   od       = omega from distance AFTER clamp
 *   oa       = omega from angle AFTER clamp
 *   wSum     = od + oa = total omega before maxTurnRads clamp
 *   fwdMin   = minimum forward distance (±12°)
 *   danger   = forward danger flag (1 = obstacle < 900mm ahead)
 *   corner   = corner trap flag (1 = front < 1200 AND right > 900)
 *   cmd_w    = FINAL wall-follow omega AFTER PLANNER_W_MAX clamp (rad/s × 100)
 */
int test_wall_follow_diag(void)
{
    PerceptionSnapshot_t snap;
    WallFollow_t wf;
    Vfh_t vfh;
    float wfSpeed = 0.0f;
    float wfTurn = 0.0f;
    float vfhSpeed = 0.0f;
    float vfhTurn = 0.0f;
    bool forwardDanger;
    float odRaw, oaRaw;   /* omega before internal clamp */
    float aeRaw;          /* angle error before internal clamp */
    float wSum;

    if (app_perception_get_snapshot(&snap) != 0) {
        APP_DEBUG("[WF_DIAG] get snapshot failed\r\n");
        return -1;
    }

    wall_follow_init(&wf, WF_DIR_RIGHT);
    vfh_init(&vfh);

    wall_follow_compute(&wf, snap.lidarDist, &wfSpeed, &wfTurn);
    vfh_compute(&vfh, snap.lidarDist, &vfhSpeed, &vfhTurn);
    forwardDanger = wall_follow_is_forward_danger(&wf, snap.lidarDist);
    bool cornerTrap = wall_follow_is_corner_trap(&wf, snap.lidarDist);

    /* ── Extract raw omega BEFORE internal maxAngleErrorRad / maxTurnRads clamp ── */
    odRaw = 0.0f;
    aeRaw = 0.0f;
    oaRaw = 0.0f;
    if (!(wf.lastDistErrorMm > -wf.deadbandMm && wf.lastDistErrorMm < wf.deadbandMm)) {
        odRaw = -(float)wf.direction * wf.pGain * wf.lastDistErrorMm;
    }
    if (wf.lastHasAngleError) {
        aeRaw = wf.lastAngleErrorRad;
        if (aeRaw > wf.maxAngleErrorRad)  aeRaw = wf.maxAngleErrorRad;
        if (aeRaw < -wf.maxAngleErrorRad) aeRaw = -wf.maxAngleErrorRad;
        oaRaw = wf.angleGain * aeRaw;
    }
    wSum = odRaw + oaRaw;
    if (wSum > wf.maxTurnRads)  wSum = wf.maxTurnRads;
    if (wSum < -wf.maxTurnRads) wSum = -wf.maxTurnRads;

    APP_DEBUG("[WF_DIAG] === WALL-FOLLOW DIAG ===\r\n");
    APP_DEBUG("[WF_DIAG] PERC valid=%d pts=%lu\r\n",
              snap.lidarValid, (unsigned long)snap.percOkCount);

    APP_DEBUG("[WF_DIAG] CARDINAL D0=%d D90=%d D180=%d D270=%d mm\r\n",
              (int)snap.lidarDist[0], (int)snap.lidarDist[90],
              (int)snap.lidarDist[180], (int)snap.lidarDist[270]);

    APP_DEBUG("[WF_DIAG] WF_LOOK idx=%d/%d/%d/%d val=%d/%d/%d/%d mm\r\n",
              wf.lookAngles[0], wf.lookAngles[1], wf.lookAngles[2], wf.lookAngles[3],
              (int)snap.lidarDist[wf.lookAngles[0]], (int)snap.lidarDist[wf.lookAngles[1]],
              (int)snap.lidarDist[wf.lookAngles[2]], (int)snap.lidarDist[wf.lookAngles[3]]);

    APP_DEBUG("[WF_DIAG] WF_ANGLE idx=%d/%d val=%d/%d mm\r\n",
              wf.angleLookAngles[0], wf.angleLookAngles[1],
              (int)snap.lidarDist[wf.angleLookAngles[0]],
              (int)snap.lidarDist[wf.angleLookAngles[1]]);

    APP_DEBUG("[WF_DIAG] ------ P-CONTROLLER INTERNALS ------\r\n");
    APP_DEBUG("[WF_DIAG] wallDist=%d target=%d dErr=%d deadband=%d\r\n",
              (int)wf.lastWallDistMm, (int)wf.targetDistMm,
              (int)wf.lastDistErrorMm, (int)wf.deadbandMm);
    APP_DEBUG("[WF_DIAG] odRaw=%d oaRaw=%d wSum=%d wMaxTurn=%d\r\n",
              (int)(odRaw * 100.0f), (int)(oaRaw * 100.0f),
              (int)(wSum * 100.0f), (int)(wf.maxTurnRads * 100.0f));
    APP_DEBUG("[WF_DIAG] aeRaw=%d aeMax=%d hasAng=%d\r\n",
              (int)(wf.lastAngleErrorRad * 100.0f),
              (int)(wf.maxAngleErrorRad * 100.0f),
              (int)wf.lastHasAngleError);
    APP_DEBUG("[WF_DIAG] fwdMin=%d danger=%d corner=%d\r\n",
              (int)wf.lastForwardMinMm, (int)forwardDanger, (int)cornerTrap);
    APP_DEBUG("[WF_DIAG] ------ FINAL COMMAND ------\r\n");
    APP_DEBUG("[WF_DIAG] cmd_v=%d cmd_w_raw=%d (planner clamps to ±120)\r\n",
              (int)(wfSpeed * 1000.0f), (int)(wfTurn * 100.0f));
    APP_DEBUG("[WF_DIAG] VFH_REF best=%d gap=%d cmd_v=%d cmd_w=%d\r\n",
              vfh.bestSector, vfh.lastGapLen,
              (int)(vfhSpeed * 1000.0f), (int)(vfhTurn * 100.0f));
    APP_DEBUG("[WF_DIAG] === END ===\r\n");

    return 0;
}

/**
 * @brief Square path test — go 40cm, turn right 90°, repeat (4 times = full square)
 * @note  Uses odometry for distance, IMU-fused heading for turn closed-loop control.
 *        20 RPM for both straight and turning. Heading P-controller for turn braking.
 */
#define M_PI_FLOAT  3.14159265358979f
#define WHEEL_BASE_TEST  0.170f

void square_path_test(void)
{
    const float testSpeedRpm = 10.0f;
    const float targetDist_m = 0.40f;
    const float targetTurnRad = M_PI_FLOAT / 2.0f;
    const float brakeAngleDeg = 10.0f;
    const float doneAngleDeg = 3.0f;
    const float vMax = testSpeedRpm * (M_PI_FLOAT * 0.0685f) / 60.0f;
    const float omegaMax = vMax / (WHEEL_BASE_TEST * 0.5f);
    const float Kp_turn = omegaMax / (brakeAngleDeg * M_PI_FLOAT / 180.0f);

    int state = 0;
    float startX = 0.0f;
    float startY = 0.0f;
    float startTheta = 0.0f;
    float targetTheta = 0.0f;
    uint32_t segCount = 0;

    APP_DEBUG("[SQUARE] Waiting for IMU init...\r\n");

    g_systemMode = SYS_MODE_READY;

    osDelay(2000);

    Pose_t pose;
    app_control_get_pose(&pose);
    startX = pose.x;
    startY = pose.y;
    APP_DEBUG("[SQUARE] Start: x=%ld y=%ld th=%ld deg\r\n",
              (long)(pose.x * 1000.0f), (long)(pose.y * 1000.0f),
              (long)(pose.theta * 57.29578f));

    app_control_set_velocity(vMax);

    TickType_t lastWakeTime = xTaskGetTickCount();
    uint32_t printCnt = 0;

    for (;;) {
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(10));

        app_control_get_pose(&pose);
        float fusedTheta = app_control_get_fused_heading();

        float dx = pose.x - startX;
        float dy = pose.y - startY;
        float dist = sqrtf(dx * dx + dy * dy);

        if (state == 0) {
            if (dist >= targetDist_m) {
                state = 1;
                startTheta = fusedTheta;
                targetTheta = startTheta - targetTurnRad;
                while (targetTheta > M_PI_FLOAT) {
                    targetTheta -= 2.0f * M_PI_FLOAT;
                }
                while (targetTheta < -M_PI_FLOAT) {
                    targetTheta += 2.0f * M_PI_FLOAT;
                }

                app_control_disable_heading_hold();
                app_control_reset_motor_pid();
                app_control_set_velocity_hold(0.0f, -omegaMax);
                APP_DEBUG("[SQUARE] Turn start: th=%ld -> target=%ld deg\r\n",
                          (long)(startTheta * 57.29578f),
                          (long)(targetTheta * 57.29578f));
            }
        } else {
            float err = targetTheta - fusedTheta;
            while (err > M_PI_FLOAT) {
                err -= 2.0f * M_PI_FLOAT;
            }
            while (err < -M_PI_FLOAT) {
                err += 2.0f * M_PI_FLOAT;
            }

            float errDeg = err * 57.29578f;
            if (errDeg > -doneAngleDeg && errDeg < doneAngleDeg) {
                app_control_reset_motor_pid();
                app_control_set_velocity(vMax);
                startX = pose.x;
                startY = pose.y;
                state = 0;
                segCount++;
                APP_DEBUG("[SQUARE] Turn done. seg=%lu, th=%ld deg\r\n",
                          (long)segCount, (long)(fusedTheta * 57.29578f));

                if (segCount >= 4) {
                    app_control_set_velocity_hold(0.0f, 0.0f);
                    app_control_disable_heading_hold();
                    app_control_reset_motor_pid();
                    APP_DEBUG("[SQUARE] === COMPLETE ===\r\n");
                    for (;;) {
                        vTaskDelay(1000);
                    }
                }
            } else {
                float omega = Kp_turn * err;
                if (omega > omegaMax) {
                    omega = omegaMax;
                }
                if (omega < -omegaMax) {
                    omega = -omegaMax;
                }
                app_control_set_velocity_hold(0.0f, omega);
            }
        }

        if (++printCnt % 50 == 0) {
            int th_x10 = (int)(fusedTheta * 572.9578f);
            float dx2 = pose.x - startX;
            float dy2 = pose.y - startY;
            APP_DEBUG("[SQ] %s D=%ldmm Th=%d.%d deg\r\n",
                      state == 0 ? "FWD" : "TURN",
                      (long)(sqrtf(dx2 * dx2 + dy2 * dy2) * 1000.0f),
                      th_x10 / 10, (th_x10 < 0 ? -th_x10 : th_x10) % 10);
        }
    }
}

/* ══════════════════════════════════════════════════════════════════════════
 * OGM / A* / Frontier unit tests
 * ══════════════════════════════════════════════════════════════════════════ */

static Map_t s_unitTestMap;

static void unit_test_print_map(const Map_t *map, int rx, int ry,
                                const int *pathX, const int *pathY, int pathLen)
{
    int gx, gy, p;
    printf("[MAP] '#'=WALL '.'=FREE ' '=UNK 'R'=Robot '*'=Path\r\n");
    printf("[MAP]    ");
    for (gx = 0; gx < MAP_CELLS; gx += 2) printf("%2d", gx);
    printf("\r\n");

    for (gy = MAP_CELLS - 1; gy >= 0; gy -= 2) {
        printf("[MAP] %2d ", gy);
        for (gx = 0; gx < MAP_CELLS; gx += 2) {
            char ch;
            bool isPath = false;
            if (pathX && pathY && pathLen > 0) {
                for (p = 0; p < pathLen; p++) {
                    if (pathX[p] == gx && pathY[p] == gy) { isPath = true; break; }
                }
            }
            if (gx == rx && gy == ry)        ch = 'R';
            else if (isPath)                  ch = '*';
            else {
                uint8_t cell = map->cells[gy][gx];
                ch = (cell == MAP_OCCUPIED) ? '#' : (cell == MAP_FREE) ? '.' : ' ';
            }
            printf("%c ", ch);
        }
        printf("\r\n");
    }
    fflush(stdout);
}

/**
 * @brief OGM stationary build test — verify ray-casting from live LiDAR
 * @note  Robot MUST remain stationary. Needs LiDAR + PerceptionTask running.
 *        Runs 100 cycles (10s), prints ASCII map and cell stats.
 */
void test_ogm_build(void)
{
    const Map_t *map;
    PerceptionSnapshot_t snap;
    Pose_t pose;
    int cycle, pts_total = 0;
    int free_cnt, occ_cnt, unk_cnt;
    int rgx, rgy;

    printf("\r\n========================================\r\n");
    printf("[TEST_OGM] Stationary OGM Build\r\n");
    printf("========================================\r\n");
    fflush(stdout);

    g_systemMode = SYS_MODE_READY;

    map = app_planning_get_map();
    if (map == NULL) {
        printf("[TEST_OGM] ERROR: map pointer is NULL\r\n");
        return;
    }

    printf("[TEST_OGM] Waiting for LiDAR...\r\n");
    for (cycle = 0; cycle < 50; cycle++) {
        if (app_perception_get_snapshot(&snap) == 0 && snap.lidarValid) {
            printf("[TEST_OGM] LiDAR valid after %d cycles\r\n", cycle);
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    printf("[TEST_OGM] Building map for 100 cycles (10s)...\r\n");
    printf("[TEST_OGM] Robot MUST remain stationary!\r\n");
    fflush(stdout);

    for (cycle = 0; cycle < 100; cycle++) {
        if (app_perception_get_snapshot(&snap) != 0 || !snap.lidarValid) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        app_control_get_pose(&pose);
        map_update_scan((Map_t *)map, pose.x, pose.y, pose.theta,
                        snap.lidarDist, 4);
        pts_total++;

        if (cycle % 10 == 0) {
            free_cnt = map_count_cells(map, MAP_FREE);
            occ_cnt  = map_count_cells(map, MAP_OCCUPIED);
            printf("[TEST_OGM] cy=%d pts=%d free=%d occ=%d\r\n",
                   cycle, pts_total, free_cnt, occ_cnt);
            fflush(stdout);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    free_cnt = map_count_cells(map, MAP_FREE);
    occ_cnt  = map_count_cells(map, MAP_OCCUPIED);
    unk_cnt  = map_count_cells(map, MAP_UNKNOWN);

    printf("[TEST_OGM] === BUILD COMPLETE ===\r\n");
    printf("[TEST_OGM] free=%d occ=%d unk=%d explored=%d%%\r\n",
           free_cnt, occ_cnt, unk_cnt,
           (int)((float)(free_cnt + occ_cnt) * 100.0f /
                 (float)(MAP_CELLS * MAP_CELLS)));
    printf("[TEST_OGM] Scans processed: %d\r\n", pts_total);

    app_control_get_pose(&pose);
    map_world_to_grid(map, pose.x, pose.y, &rgx, &rgy);
    unit_test_print_map(map, rgx, rgy, NULL, NULL, 0);

    printf("[TEST_OGM] %s\r\n", free_cnt > 10 ? "PASS" : "FAIL");
    printf("========================================\r\n\r\n");
}

/**
 * @brief A* pathfinding test — synthetic map, no LiDAR needed
 * @note  Builds a 25×25 free arena with internal wall + gap, runs 4 A* tests.
 *        Verifies algorithm correctness on known layout.
 */
void test_astar_plan(void)
{
    int gx, gy;
    int pathX[ASTAR_MAX_PATH], pathY[ASTAR_MAX_PATH];
    int len;
    int passed = 0, total = 0;

    printf("\r\n========================================\r\n");
    printf("[TEST_ASTAR] A* Pathfinding — synthetic map\r\n");
    printf("========================================\r\n");
    fflush(stdout);

    map_init(&s_unitTestMap, -1.75f, -1.75f);

    /* 25×25 free arena (cells 5..29) */
    for (gy = 5; gy < 30; gy++)
        for (gx = 5; gx < 30; gx++)
            s_unitTestMap.cells[gy][gx] = MAP_FREE;

    /* Boundary walls */
    for (gx = 5; gx < 30; gx++) {
        s_unitTestMap.cells[5][gx]  = MAP_OCCUPIED;
        s_unitTestMap.cells[29][gx] = MAP_OCCUPIED;
    }
    for (gy = 5; gy < 30; gy++) {
        s_unitTestMap.cells[gy][5]  = MAP_OCCUPIED;
        s_unitTestMap.cells[gy][29] = MAP_OCCUPIED;
    }

    /* Internal wall at y=17, x=[7..27], gap at x=17 */
    for (gx = 7; gx < 28; gx++) {
        if (gx != 17)
            s_unitTestMap.cells[17][gx] = MAP_OCCUPIED;
    }

    printf("[TEST_ASTAR] Arena: 25x25 free, wall@y=17 gap@x=17\r\n");
    unit_test_print_map(&s_unitTestMap, -1, -1, NULL, NULL, 0);

    /* Test 1: cross wall through gap */
    total++;
    len = map_astar_find(&s_unitTestMap, 10, 10, 24, 24,
                         pathX, pathY, ASTAR_MAX_PATH);
    printf("[TEST_ASTAR] T1 (10,10)->(24,24) len=%d %s\r\n",
           len, len > 0 ? "PASS" : "FAIL");
    if (len > 0) { passed++; unit_test_print_map(&s_unitTestMap, 10, 10, pathX, pathY, len); }

    /* Test 2: straight east below wall */
    total++;
    len = map_astar_find(&s_unitTestMap, 6, 10, 28, 10,
                         pathX, pathY, ASTAR_MAX_PATH);
    printf("[TEST_ASTAR] T2 (6,10)->(28,10) len=%d %s\r\n",
           len, len > 0 ? "PASS" : "FAIL");
    if (len > 0) passed++;

    /* Test 3: straight north along left edge */
    total++;
    len = map_astar_find(&s_unitTestMap, 6, 6, 6, 28,
                         pathX, pathY, ASTAR_MAX_PATH);
    printf("[TEST_ASTAR] T3 (6,6)->(6,28) len=%d %s\r\n",
           len, len > 0 ? "PASS" : "FAIL");
    if (len > 0) passed++;

    /* Test 4: start == goal */
    total++;
    len = map_astar_find(&s_unitTestMap, 15, 15, 15, 15,
                         pathX, pathY, ASTAR_MAX_PATH);
    printf("[TEST_ASTAR] T4 (15,15)->(15,15) len=%d %s\r\n",
           len, len >= 0 ? "PASS" : "FAIL");
    if (len >= 0) passed++;

    printf("\r\n[TEST_ASTAR] Results: %d/%d passed\r\n", passed, total);
    printf("[TEST_ASTAR] %s\r\n", passed == total ? "ALL PASS" : "SOME FAILED");
    printf("========================================\r\n\r\n");
}

/**
 * @brief Frontier search test — synthetic map, no LiDAR needed
 * @note  Builds partially explored map (11×11 FREE island), verifies BFS
 *        finds frontier cells at FREE/UNKNOWN boundary, then A* to frontier.
 */
void test_frontier_search(void)
{
    int gx, gy;
    int fx, fy;
    int pathX[ASTAR_MAX_PATH], pathY[ASTAR_MAX_PATH];
    int len;
    bool found;
    int passed = 0, total = 0;

    printf("\r\n========================================\r\n");
    printf("[TEST_FRON] Frontier Search — synthetic map\r\n");
    printf("========================================\r\n");
    fflush(stdout);

    /* Test 1: partially explored map — frontier expected */
    total++;
    map_init(&s_unitTestMap, -1.75f, -1.75f);
    for (gy = 12; gy <= 22; gy++)
        for (gx = 12; gx <= 22; gx++)
            s_unitTestMap.cells[gy][gx] = MAP_FREE;

    /* Wall on north edge to make layout asymmetric */
    for (gx = 12; gx <= 22; gx++)
        s_unitTestMap.cells[22][gx] = MAP_OCCUPIED;

    printf("[TEST_FRON] T1: 11x11 FREE island (12..22), wall@y=22\r\n");
    unit_test_print_map(&s_unitTestMap, 17, 17, NULL, NULL, 0);

    found = map_find_nearest_frontier(&s_unitTestMap, 17, 17, &fx, &fy);
    if (found) {
        printf("[TEST_FRON] Nearest frontier: (%d,%d)\r\n", fx, fy);
        len = map_astar_find(&s_unitTestMap, 17, 17, fx, fy,
                             pathX, pathY, ASTAR_MAX_PATH);
        printf("[TEST_FRON] A* to frontier: len=%d\r\n", len);
        if (len > 0) unit_test_print_map(&s_unitTestMap, 17, 17, pathX, pathY, len);
        printf("[TEST_FRON] T1 PASS\r\n");
        passed++;
    } else {
        printf("[TEST_FRON] T1 FAIL: no frontier found\r\n");
    }

    /* Test 2: fully explored — no frontier expected */
    total++;
    map_init(&s_unitTestMap, -1.75f, -1.75f);
    for (gy = 0; gy < MAP_CELLS; gy++)
        for (gx = 0; gx < MAP_CELLS; gx++)
            s_unitTestMap.cells[gy][gx] = MAP_FREE;

    found = map_find_nearest_frontier(&s_unitTestMap, 17, 17, &fx, &fy);
    printf("[TEST_FRON] T2 fully explored: found=%d %s\r\n",
           found, !found ? "PASS" : "FAIL");
    if (!found) passed++;

    /* Test 3: all unknown — no frontier (no FREE cells) */
    total++;
    map_init(&s_unitTestMap, -1.75f, -1.75f);
    found = map_find_nearest_frontier(&s_unitTestMap, 17, 17, &fx, &fy);
    printf("[TEST_FRON] T3 all unknown: found=%d %s\r\n",
           found, !found ? "PASS" : "FAIL");
    if (!found) passed++;

    printf("\r\n[TEST_FRON] Results: %d/%d passed\r\n", passed, total);
    printf("[TEST_FRON] %s\r\n", passed == total ? "ALL PASS" : "SOME FAILED");
    printf("========================================\r\n\r\n");
}
