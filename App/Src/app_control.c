/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file app_control.c
 *
 * @author Yuzhang Wu
 *
 * @brief ControlTask — motor closed-loop control, PID update, PWM output
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "app_control.h"
#include "app_common.h"
#include "app_planning.h"
#include "bsp_tim.h"
#include "motor.h"
#include "lib_odometry.h"
#include "encoder.h"
#include "MPU6050.h"
#include "tim.h"
#include <math.h>

/* Private constants ---------------------------------------------------------*/

/** @brief ControlTask stack depth (words) */
#define CONTROL_TASK_STACK_DEPTH    (512U)

/** @brief ControlTask priority (highest among application tasks) */
#define CONTROL_TASK_PRIORITY       (30)

/** @brief Wheel diameter in meters */
#define WHEEL_DIAMETER_M    0.0685f

/** @brief Wheel base (center-to-center) in meters */
#define WHEEL_BASE_M        0.180f

/** @brief Debug print divider — print every N cycles */
#define DEBUG_PRINT_DIVIDER 200

/** @brief Linear velocity to wheel RPM conversion: RPM = vel * RPS_TO_RPM / (pi*d) */
#define RPS_TO_RPM          (60.0f)

/** @brief Heading P controller gain */
#define HEADING_KP          1.0f

/** @brief IMU/odometry complementary filter coefficient (0=full odom, 1=full IMU)
 *  @note  Keep low (<0.05) — IMU yaw has no magnetometer, drifts over time. */
#define IMU_FUSION_ALPHA    0.03f

/** @brief IMU startup guard: ignore IMU for this many ControlTask cycles (1s) */
#define IMU_STARTUP_CYCLES  100

/** @brief Max angular velocity correction from heading controller (rad/s) */
#define HEADING_OMEGA_MAX   2.0f

/** @brief Static heading freeze thresholds */
#define STATIC_LINEAR_EPS_MPS   0.005f
#define STATIC_ANGULAR_EPS_RADS 0.02f
#define STATIC_RPM_EPS          2.0f

/** @brief PI constant */
#ifndef M_PI
#define M_PI                3.14159265358979f
#endif

/* Private variables ---------------------------------------------------------*/

/** @brief Left motor handle */
static Motor_Handle_t g_motorLeft;

/** @brief Right motor handle */
static Motor_Handle_t g_motorRight;

/** @brief Control target from planning/supervisor */
static ControlTarget_t g_controlTarget;

/** @brief Heading hold enabled flag — false when VFH/reactive steering is active */
static bool g_headingHoldEnabled = true;

/** @brief ControlTask handle */
static TaskHandle_t g_controlTaskHandle;

/** @brief Odometry instance */
static Odometry_t g_odometry;

/** @brief Current robot pose (updated by ControlTask) */
static Pose_t g_pose;

/** @brief Debug print cycle counter */
static uint32_t g_debugCycleCount;

/** @brief PWM saturation counters (for diagnostics) */
static uint32_t g_pwmSatCountLeft = 0;
static uint32_t g_pwmSatCountRight = 0;
static uint32_t g_pwmSatNotifyCount = 0;

/** @brief Heading control target angle (radians), default 0 (straight) */
static float g_targetHeading;

/** @brief Fused heading from IMU + odometry (radians) */
static float g_fusedTheta;

/** @brief IMU yaw offset at startup (for zero-referencing) */
static float g_imuYawOffset;
static bool  g_imuInitialized;

/** @brief Previous IMU yaw for unwrapping (radians) */
static float g_imuYawPrev;

/** @brief Accumulated unwrapped IMU yaw (radians) */
static float g_imuYawUnwrapped;

/** @brief IMU update cycle counter (for startup guard) */
static uint32_t g_imuCycleCount;

/* IMU data read within the control task */
static float g_imu_isr_pitch = 0.0f;
static float g_imu_isr_roll  = 0.0f;
static float g_imu_isr_yaw   = 0.0f;
static bool  g_imu_isr_valid = false;

/* Private function prototypes -----------------------------------------------*/

/**
 * @brief ControlTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void control_task_entry(void *argument);

/**
 * @brief Motor subsystem init
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int control_hw_init(void);

/**
 * @brief Periodic control update — called every APP_CONTROL_PERIOD_MS
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void control_update(void);

/**
 * @brief Convert (linearVel, angularVel) to differential wheel RPMs
 * @param[in]  linearVel  : Linear velocity command (m/s)
 * @param[in]  angularVel : Angular velocity command (rad/s)
 * @param[out] leftRpm    : Left wheel speed output (rpm)
 * @param[out] rightRpm   : Right wheel speed output (rpm)
 * @return None
 */
static void control_vel_to_wheel_rpm(float linearVel, float angularVel,
                                      float *leftRpm, float *rightRpm);

/**
 * @brief Update heading controller: compute angularVel correction from theta error
 * @param[in,out] angularVel : In/out — adds heading correction to existing angularVel
 * @return None
 */
static void control_heading_update(float *angularVel);

/**
 * @brief Read IMU yaw and fuse with odometry theta via complementary filter
 * @return None
 */
static void control_imu_update(void);

/**
 * @brief True when robot is commanded stopped and wheels are physically still
 * @return true if fused heading should be held constant
 */
static bool control_should_freeze_heading(void);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Motor subsystem init (migrated from freertos.c)
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
static int control_hw_init(void)
{
    int ret;

    /** Left motor: TIM8_CH2 + TIM4 (encoder) */
    ret = motor_init(&g_motorLeft, &htim8, TIM_CHANNEL_2, &htim4);
    if (ret != 0) {
        return ret;
    }
    APP_DEBUG("[APP_CTRL] Left motor initialized (TIM8_CH2 + TIM4)\r\n");

    /** Right motor: TIM8_CH1 + TIM3 (encoder) */
    ret = motor_init(&g_motorRight, &htim8, TIM_CHANNEL_1, &htim3);
    if (ret != 0) {
        return ret;
    }
    APP_DEBUG("[APP_CTRL] Right motor initialized (TIM8_CH1 + TIM3)\r\n");

    /** Start TIM8 complementary PWM outputs */
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2);
    APP_DEBUG("[APP_CTRL] TIM8 PWM started\r\n");

    /** Initialize odometry with robot physical parameters */
    ret = odometry_init(&g_odometry, WHEEL_DIAMETER_M, WHEEL_BASE_M, ENCODER_CPR);
    if (ret != 0) {
        APP_DEBUG("[APP_CTRL] Odometry init failed: %d\r\n", ret);
        return ret;
    }
    g_pose.x = 0.0f;
    g_pose.y = 0.0f;
    g_pose.theta = 0.0f;
    APP_DEBUG("[APP_CTRL] Odometry initialized (d=%dmm, B=%dmm, CPR=%d)\r\n",
              (int)(WHEEL_DIAMETER_M * 1000), (int)(WHEEL_BASE_M * 1000),
              ENCODER_CPR);

    /** Initialize heading control state */
    g_targetHeading = 0.0f;
    g_fusedTheta = 0.0f;
    g_imuYawOffset = 0.0f;
    g_imuInitialized = false;
    g_imuYawPrev = 0.0f;
    g_imuYawUnwrapped = 0.0f;
    g_imuCycleCount = 0;
    APP_DEBUG("[APP_CTRL] Heading controller: Kp=%d, IMU alpha=%d/100, guard=%d cycles\r\n",
              (int)HEADING_KP, (int)(IMU_FUSION_ALPHA * 100.0f), IMU_STARTUP_CYCLES);

    return 0;
}

/**
 * @brief ControlTask entry function
 * @param[in]  argument : Not used
 * @param[out] : None
 * @return None
 */
static void control_task_entry(void *argument)
{
    (void)argument;
    TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        /** Wait for next cycle — precise periodic timing */
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(APP_CONTROL_PERIOD_MS));

        /** Read IMU via I2C in task context (100Hz) */
        float pitch, roll, yaw;
        if (MPU6050_DMP_Get_Data(&pitch, &roll, &yaw) == 0) {
            g_imu_isr_pitch = pitch;
            g_imu_isr_roll  = roll;
            g_imu_isr_yaw   = yaw;
            g_imu_isr_valid = true;
        } else {
            g_imu_isr_valid = false;
        }

        control_imu_update();

        /** In IDLE/FAULT/E_STOP: stop motors but still read encoders */
        SystemMode_t mode = g_systemMode;
        if (mode == SYS_MODE_IDLE || mode == SYS_MODE_FAULT || mode == SYS_MODE_E_STOP) {
            motor_stop(&g_motorLeft);
            motor_stop(&g_motorRight);
        } else {
            control_update();
        }

        /** Always update odometry — motor_update() in control_update() refreshes
         *  encoder deltas; in stopped modes we call encoder_update() directly */
        if (mode == SYS_MODE_IDLE || mode == SYS_MODE_FAULT || mode == SYS_MODE_E_STOP) {
            encoder_update(&g_motorLeft.encoder);
            encoder_update(&g_motorRight.encoder);
        }

        /** Negate deltas: encoder hardware counts negative for forward motion */
        int32_t dl = -encoder_get_delta(&g_motorLeft.encoder);
        int32_t dr = -encoder_get_delta(&g_motorRight.encoder);
        odometry_update(&g_odometry, dl, dr);
        g_pose.x     = g_odometry.x;
        g_pose.y     = g_odometry.y;
        g_pose.theta = g_odometry.theta;
    }
}

/**
 * @brief Periodic control update — called every APP_CONTROL_PERIOD_MS
 * @param[in]  : None
 * @param[out] : None
 * @return None
 */
static void control_update(void)
{
    if (g_controlTarget.active) {
        /** Start with commanded angular velocity */
        float angularVel = g_controlTarget.angularVel;

        /**
         * Only apply heading closed-loop correction when in heading-hold mode.
         * When VFH/reactive steering is active, heading hold is disabled so
         * the external velocity command (v, ω) passes through unchanged.
         */
        if (g_headingHoldEnabled) {
            control_heading_update(&angularVel);
        }

        /** Convert velocity commands to wheel speeds via differential kinematics */
        float leftRpm, rightRpm;
        control_vel_to_wheel_rpm(g_controlTarget.linearVel,
                                  angularVel,
                                  &leftRpm, &rightRpm);
        motor_set_target_speed(&g_motorLeft, leftRpm);
        motor_set_target_speed(&g_motorRight, rightRpm);
    } else {
        /** No active command — zero target (motor_update still runs for encoder) */
        motor_set_target_speed(&g_motorLeft, 0.0f);
        motor_set_target_speed(&g_motorRight, 0.0f);
    }

    /** Always run motor_update: reads encoder + PID + sets PWM */
    motor_update(&g_motorLeft);
    motor_update(&g_motorRight);

    /**
     * PWM saturation detection: if either motor's PID output hit ±max,
     * track count and notify Planner for safety speed reduction.
     * Notify at most once per second to avoid flooding Planner.
     */
    bool leftSat = motor_is_pwm_saturated(&g_motorLeft);
    bool rightSat = motor_is_pwm_saturated(&g_motorRight);
    if (leftSat)  g_pwmSatCountLeft++;
    if (rightSat) g_pwmSatCountRight++;

    if ((leftSat || rightSat) && g_pwmSatNotifyCount == 0) {
        app_planning_notify_pwm_saturated();
        g_pwmSatNotifyCount = 250; /**< Re-arm notification after 2.5s (250 × 10ms) */
    }
    if (g_pwmSatNotifyCount > 0) {
        g_pwmSatNotifyCount--;
    }

    /**
     * Motor stall detection: high PWM + near-zero RPM = wheel physically blocked.
     * Persist for MOTOR_STALL_PERSIST_CYCLES before triggering recovery.
     * Skip this path during static LiDAR diagnostics when the motor leads are unplugged.
     */
    if (g_systemMode != SYS_MODE_READY) {
        static uint32_t stallCountLeft  = 0;
        static uint32_t stallCountRight = 0;
        float rpmL = motor_get_speed(&g_motorLeft);
        float rpmR = motor_get_speed(&g_motorRight);
        int32_t pwl = g_motorLeft.pwmOffset;
        int32_t pwr = g_motorRight.pwmOffset;

        int32_t pwlAbs = (pwl < 0) ? -pwl : pwl;
        int32_t pwrAbs = (pwr < 0) ? -pwr : pwr;
        bool leftStalling  = (pwlAbs > MOTOR_STALL_PWM_THRESHOLD &&
                              fabsf(rpmL) < MOTOR_STALL_RPM_THRESHOLD);
        bool rightStalling = (pwrAbs > MOTOR_STALL_PWM_THRESHOLD &&
                              fabsf(rpmR) < MOTOR_STALL_RPM_THRESHOLD);

        if (leftStalling)  stallCountLeft++;
        else               stallCountLeft  = 0;
        if (rightStalling) stallCountRight++;
        else               stallCountRight = 0;

        if (stallCountLeft >= MOTOR_STALL_PERSIST_CYCLES ||
            stallCountRight >= MOTOR_STALL_PERSIST_CYCLES) {
            stallCountLeft  = 0;
            stallCountRight = 0;
            app_planning_notify_stall();
        }
    }

    /** Debug print */
    g_debugCycleCount++;
    if (g_debugCycleCount % DEBUG_PRINT_DIVIDER == 0) {
        float rpmL = motor_get_speed(&g_motorLeft);
        float rpmR = motor_get_speed(&g_motorRight);
        int rpmL_x10 = (int)(rpmL * 10.0f);
        int rpmR_x10 = (int)(rpmR * 10.0f);
        int th_x10 = (int)(g_fusedTheta * 572.9578f);
        int tgtL_x10 = (int)(g_motorLeft.targetSpeedRpm * 10.0f);
        int tgtR_x10 = (int)(g_motorRight.targetSpeedRpm * 10.0f);
        APP_DEBUG("[CTRL] x=%ld y=%ld th=%s%d.%ddeg | cur=%s%d.%d/%s%d.%d rpm tgt=%s%d.%d/%s%d.%d pwm=%ld/%ld sat=%lu/%lu act=%d\r\n",
                  (long)(g_pose.x * 1000.0f),
                  (long)(g_pose.y * 1000.0f),
                  (th_x10 < 0 && th_x10 > -10) ? "-" : "", th_x10 / 10, (th_x10 < 0 ? -th_x10 : th_x10) % 10,
                  (rpmL_x10 < 0 && rpmL_x10 > -10) ? "-" : "", rpmL_x10 / 10, (rpmL_x10 < 0 ? -rpmL_x10 : rpmL_x10) % 10,
                  (rpmR_x10 < 0 && rpmR_x10 > -10) ? "-" : "", rpmR_x10 / 10, (rpmR_x10 < 0 ? -rpmR_x10 : rpmR_x10) % 10,
                  (tgtL_x10 < 0 && tgtL_x10 > -10) ? "-" : "", tgtL_x10 / 10, (tgtL_x10 < 0 ? -tgtL_x10 : tgtL_x10) % 10,
                  (tgtR_x10 < 0 && tgtR_x10 > -10) ? "-" : "", tgtR_x10 / 10, (tgtR_x10 < 0 ? -tgtR_x10 : tgtR_x10) % 10,
                  (long)g_motorLeft.pwmOffset, (long)g_motorRight.pwmOffset,
                  (unsigned long)g_pwmSatCountLeft,
                  (unsigned long)g_pwmSatCountRight,
                  (int)g_controlTarget.active);
    }
}

/**
 * @brief Convert (linearVel, angularVel) to differential wheel RPMs
 * @param[in]  linearVel  : Linear velocity command (m/s)
 * @param[in]  angularVel : Angular velocity command (rad/s)
 * @param[out] leftRpm    : Left wheel speed output (rpm)
 * @param[out] rightRpm   : Right wheel speed output (rpm)
 * @return None
 *
 * Differential drive kinematics:
 *   v_L = linearVel - angularVel * WHEEL_BASE / 2
 *   v_R = linearVel + angularVel * WHEEL_BASE / 2
 *   RPM = v / (pi * D) * 60
 */
static void control_vel_to_wheel_rpm(float linearVel, float angularVel,
                                      float *leftRpm, float *rightRpm)
{
    float halfBase = WHEEL_BASE_M * 0.5f;
    float vLeft  = linearVel - angularVel * halfBase;
    float vRight = linearVel + angularVel * halfBase;

    float mpsToRpm = RPS_TO_RPM / (M_PI * WHEEL_DIAMETER_M);
    *leftRpm  = vLeft  * mpsToRpm;
    *rightRpm = vRight * mpsToRpm;
}

/**
 * @brief Update heading controller: compute angularVel correction from theta error
 * @param[in,out] angularVel : In/out — adds heading correction to existing angularVel
 * @return None
 *
 * Uses P-controller: omega = Kp * (target_heading - fused_theta)
 * Fused theta comes from complementary filter of odometry + IMU.
 */
static void control_heading_update(float *angularVel)
{
    /** Compute theta error with wrap-around handling */
    float error = g_targetHeading - g_fusedTheta;
    while (error > M_PI)  error -= 2.0f * M_PI;
    while (error < -M_PI) error += 2.0f * M_PI;

    /** P-controller: angular velocity correction */
    float correction = HEADING_KP * error;

    /** Clamp correction */
    if (correction > HEADING_OMEGA_MAX)  correction = HEADING_OMEGA_MAX;
    if (correction < -HEADING_OMEGA_MAX) correction = -HEADING_OMEGA_MAX;

    *angularVel += correction;
}

static bool control_should_freeze_heading(void)
{
    float cmdV = g_controlTarget.active ? g_controlTarget.linearVel : 0.0f;
    float cmdW = g_controlTarget.active ? g_controlTarget.angularVel : 0.0f;
    float rpmL = motor_get_speed(&g_motorLeft);
    float rpmR = motor_get_speed(&g_motorRight);

    return fabsf(cmdV) < STATIC_LINEAR_EPS_MPS &&
           fabsf(cmdW) < STATIC_ANGULAR_EPS_RADS &&
           fabsf(rpmL) < STATIC_RPM_EPS &&
           fabsf(rpmR) < STATIC_RPM_EPS;
}

/**
 * @brief Read IMU yaw and fuse with odometry theta via complementary filter
 * @return None
 *
 * IMU yaw (degrees, [0,360)) is unwrapped to continuous radians,
 * then fused with odometry theta using: fused = (1-α)*odom + α*imu
 * α=0.02 means odometry dominates short-term, IMU corrects drift.
 */
static void control_imu_update(void)
{
    /* Read IMU data from TIM7 ISR shared variables (no I2C in task context) */
    if (!g_imu_isr_valid) {
        if (control_should_freeze_heading()) {
            return;
        }
        g_fusedTheta = g_pose.theta;
        return;
    }
    float yaw = g_imu_isr_yaw;

    g_imuCycleCount++;

    /** Startup guard: skip first IMU_STARTUP_CYCLES to let Mahony filter converge.
     *  Re-capture yaw offset at end of guard period for clean zero reference. */
    if (g_imuCycleCount < IMU_STARTUP_CYCLES) {
        g_imuYawOffset = yaw * (M_PI / 180.0f);
        return;
    }
    if (g_imuCycleCount == IMU_STARTUP_CYCLES) {
        g_imuYawOffset = yaw * (M_PI / 180.0f);
        g_imuYawPrev = 0.0f;
        g_imuYawUnwrapped = 0.0f;
        g_imuInitialized = true;
        return;
    }

    /** Convert degrees to radians */
    float yawRad = yaw * (M_PI / 180.0f);

    /** Remove offset and unwrap to continuous angle */
    float yawZeroed = yawRad - g_imuYawOffset;
    if (g_imuInitialized && control_should_freeze_heading()) {
        g_imuYawPrev = yawZeroed;
        return;
    }

    float delta = yawZeroed - g_imuYawPrev;
    if (delta > M_PI)       delta -= 2.0f * M_PI;
    else if (delta < -M_PI) delta += 2.0f * M_PI;
    g_imuYawUnwrapped += delta;
    g_imuYawPrev = yawZeroed;

    /** Complementary filter: fuse IMU with odometry */
    float odomTheta = g_pose.theta;
    g_fusedTheta = (1.0f - IMU_FUSION_ALPHA) * odomTheta
                 + IMU_FUSION_ALPHA * g_imuYawUnwrapped;

    /** Wrap fused theta to [-π, π] */
    while (g_fusedTheta > M_PI)       g_fusedTheta -= 2.0f * M_PI;
    while (g_fusedTheta < -M_PI)      g_fusedTheta += 2.0f * M_PI;
}

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize ControlTask: motor subsystem init + task creation
 * @param[in]  : None
 * @param[out] : None
 * @return 0 on success, negative error code on failure
 */
int app_control_init(void)
{
    int ret = control_hw_init();
    if (ret != 0) {
        APP_DEBUG("[APP_CTRL] Motor subsystem init failed: %d\r\n", ret);
        return ret;
    }

    /** Initialize control target */
    g_controlTarget.linearVel = 0.0f;
    g_controlTarget.angularVel = 0.0f;
    g_controlTarget.active = false;

    /** Create ControlTask (FreeRTOS native API) */
    BaseType_t xRet = xTaskCreate(control_task_entry,
                                   "ControlTask",
                                   CONTROL_TASK_STACK_DEPTH,
                                   NULL,
                                   CONTROL_TASK_PRIORITY,
                                   &g_controlTaskHandle);
    if (xRet != pdPASS) {
        APP_DEBUG("[APP_CTRL] Failed to create ControlTask\r\n");
        return -1;
    }

    APP_DEBUG("[APP_CTRL] ControlTask created\r\n");
    return 0;
}

/**
 * @brief Get encoder pulse deltas from both motors
 * @param[out] left_delta  : Left wheel encoder delta (counts since last ControlTask cycle)
 * @param[out] right_delta : Right wheel encoder delta (counts since last ControlTask cycle)
 * @return 0 on success, -1 on invalid parameters
 * @note    Values are from the most recent motor_update() call
 */
int app_control_get_encoder_deltas(int32_t *left_delta, int32_t *right_delta)
{
    if (left_delta == NULL || right_delta == NULL) {
        return -1;
    }

    /** Negate: encoder hardware counts negative for forward motion */
    *left_delta  = -encoder_get_delta(&g_motorLeft.encoder);
    *right_delta = -encoder_get_delta(&g_motorRight.encoder);

    return 0;
}

/**
 * @brief Get current robot pose estimate from odometry
 * @param[out] pose : Pointer to Pose_t to receive the current estimate
 * @return 0 on success, -1 on invalid parameter
 */
int app_control_get_pose(Pose_t *pose)
{
    if (pose == NULL) {
        return -1;
    }
    pose->x     = g_pose.x;
    pose->y     = g_pose.y;
    pose->theta = g_pose.theta;
    return 0;
}

/**
 * @brief Set current robot pose estimate directly
 * @param[in] x_m     : X position in meters
 * @param[in] y_m     : Y position in meters
 * @param[in] theta_r : Heading in radians, CCW from +X
 * @return None
 */
void app_control_set_pose(float x_m, float y_m, float theta_r)
{
    g_pose.x = x_m;
    g_pose.y = y_m;
    g_pose.theta = theta_r;

    g_odometry.x = x_m;
    g_odometry.y = y_m;
    g_odometry.theta = theta_r;
    g_odometry.last_dx = 0.0f;
    g_odometry.last_dy = 0.0f;
    g_odometry.last_dtheta = 0.0f;
    g_odometry.last_ds = 0.0f;

    g_fusedTheta = theta_r;
    g_targetHeading = theta_r;
    g_headingHoldEnabled = true;
}

/**
 * @brief Set linear velocity target with heading hold (straight-line test)
 * @param[in] linearVelMps : Target linear velocity in m/s
 * @return None
 * @note  Sets angularVel=0 and resets heading target to current fused theta.
 *        Heading controller will maintain the robot's current heading.
 */
void app_control_set_velocity(float linearVelMps)
{
    g_controlTarget.linearVel  = linearVelMps;
    g_controlTarget.angularVel = 0.0f;
    g_controlTarget.active = true;

    /** Lock heading to current fused theta and re-enable heading hold */
    g_targetHeading = g_fusedTheta;
    g_headingHoldEnabled = true;

    int v_x1000 = (int)(linearVelMps * 1000.0f);
    APP_DEBUG("[APP_CTRL] Velocity set: v=%d.%03d m/s, heading locked at %ld deg\r\n",
              v_x1000 / 1000, (v_x1000 < 0 ? -v_x1000 : v_x1000) % 1000,
              (long)(g_targetHeading * 57.29578f));
}

/**
 * @brief Set fixed wheel RPM targets for closed-loop testing
 * @param[in] leftRpm  : Left wheel target speed (rpm)
 * @param[in] rightRpm : Right wheel target speed (rpm)
 * @return None
 * @note  Converts RPM to m/s via differential kinematics, sets angularVel=0
 *        so heading controller maintains straight-line heading.
 */
void app_control_set_test_target(float leftRpm, float rightRpm)
{
    float rpmToMps = (M_PI * WHEEL_DIAMETER_M) / RPS_TO_RPM;
    float vLeft  = leftRpm  * rpmToMps;
    float vRight = rightRpm * rpmToMps;

    g_controlTarget.linearVel  = (vLeft + vRight) * 0.5f;
    g_controlTarget.angularVel = (vRight - vLeft) / WHEEL_BASE_M;
    g_controlTarget.active = true;

    /** Reset heading target to current fused theta and re-enable heading hold */
    g_targetHeading = g_fusedTheta;
    g_headingHoldEnabled = true;

    int v_x1000 = (int)(g_controlTarget.linearVel * 1000.0f);
    int w_x100  = (int)(g_controlTarget.angularVel * 100.0f);
    APP_DEBUG("[APP_CTRL] Test target: L=%ld R=%ld rpm -> v=%d.%03d m/s, w=%d.%02d rad/s\r\n",
              (long)leftRpm, (long)rightRpm,
              v_x1000 / 1000, (v_x1000 < 0 ? -v_x1000 : v_x1000) % 1000,
              w_x100 / 100, (w_x100 < 0 ? -w_x100 : w_x100) % 100);
}

/**
 * @brief Set (v, ω) velocity command from planning layer (VFH / path tracker)
 * @param[in] linearVel  : Linear velocity command (m/s)
 * @param[in] angularVel : Angular velocity command (rad/s, CCW positive)
 * @return None
 * @note    Disables heading hold — the caller (VFH) is the steering authority.
 *          To re-enable heading hold, use app_control_set_velocity() or
 *          app_control_set_test_target() which re-enable it implicitly.
 */
void app_control_set_velocity_command(float linearVel, float angularVel)
{
    g_controlTarget.linearVel  = linearVel;
    g_controlTarget.angularVel = angularVel;
    g_controlTarget.active     = true;

    /**
     * Disable heading hold: VFH/reactive planner owns steering.
     * The commanded (v, ω) passes through control_update() unchanged.
     */
    g_headingHoldEnabled = false;

    int v_x1000 = (int)(linearVel * 1000.0f);
    int w_x100  = (int)(angularVel * 100.0f);
    APP_DEBUG("[APP_CTRL] VFH cmd: v=%d.%03d m/s, w=%d.%02d rad/s\r\n",
              v_x1000 / 1000, (v_x1000 < 0 ? -v_x1000 : v_x1000) % 1000,
              w_x100 / 100, (w_x100 < 0 ? -w_x100 : w_x100) % 100);
}

/**
 * @brief Set (v, ω) velocity command while keeping heading hold state unchanged
 * @param[in] linearVel  : Linear velocity command (m/s)
 * @param[in] angularVel : Angular velocity command (rad/s, CCW positive)
 * @return None
 */
void app_control_set_velocity_hold(float linearVel, float angularVel)
{
    g_controlTarget.linearVel  = linearVel;
    g_controlTarget.angularVel = angularVel;
    g_controlTarget.active     = true;
}

/**
 * @brief Get current fused heading angle (IMU + odometry complementary filter)
 * @return Fused theta in radians, range [-π, π]
 */
float app_control_get_fused_heading(void)
{
    return g_fusedTheta;
}

/**
 * @brief Disable heading hold controller (for external turn control)
 * @return None
 */
void app_control_disable_heading_hold(void)
{
    g_headingHoldEnabled = false;
}

/**
 * @brief Re-enable heading hold without changing velocity targets
 * @return None
 * @note    Locks heading to current fused theta so the heading P controller
 *          uses it as setpoint. Does NOT modify g_controlTarget.linearVel
 *          or .angularVel — the current velocity command passes through
 *          with heading correction added on top.
 */
void app_control_enable_heading_hold(void)
{
    g_targetHeading = g_fusedTheta;
    g_headingHoldEnabled = true;
}

/**
 * @brief Reset both motor PID controllers (call on state transitions)
 * @return None
 */
void app_control_reset_motor_pid(void)
{
    motor_reset_pid(&g_motorLeft);
    motor_reset_pid(&g_motorRight);
}
