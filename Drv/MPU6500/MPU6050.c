#include "MPU6050.h"
#include "inv_mpu.h"
#include "main.h"
#include "i2c.h"
#include <math.h>
#include <string.h>

#define MPU_ADDR            0x68
#define REG_GYRO_CFG        0x1B
#define REG_ACCEL_CFG       0x1C
#define REG_PWR_MGMT_1      0x6B
#define REG_SMPLRT_DIV      0x19
#define REG_LPF             0x1A
#define REG_ACCEL_XOUT_H    0x3B
#define REG_GYRO_XOUT_H     0x43

#define GYRO_FS_2000        (3 << 3)
#define ACCEL_FS_2G         (0 << 3)

#define GYRO_SENS_2000      16.4f
#define ACCEL_SENS_2G       16384.0f
#define DEG_TO_RAD          0.01745329251994f
#define RAD_TO_DEG          57.2957795130823f

#define SAMPLE_RATE         100
#define GAUSSIAN_N          7
#define BIAS_SAMPLE_COUNT   200

/*--- Gaussian filter (7-point, sigma=1.0) ---*/
typedef struct {
    float history[GAUSSIAN_N];
    int index;
    int count;
} GaussianFilter_TypeDef;

static const float gaussian_coeffs[GAUSSIAN_N] = {
    0.006f, 0.061f, 0.242f, 0.382f, 0.242f, 0.061f, 0.006f
};

/*--- Mahony AHRS ---*/
typedef struct {
    float delta_time;
    float gx, gy, gz;
    float ax, ay, az;
    float q0, q1, q2, q3;
    float exInt, eyInt, ezInt;
    float KI1, KI2, KP1, KP2;
} Mahony_TypeDef;

/*--- Module state ---*/
typedef struct {
    uint8_t initialized;
    uint8_t is_ready;
    int update_count;
    float gyro_bias[3];
    float gyro_sens;
    float accel_sens;
    GaussianFilter_TypeDef gyro_filt[3];
    GaussianFilter_TypeDef accel_filt[3];
    Mahony_TypeDef mahony;
    float pitch, roll, yaw;
} MPU6500_TypeDef;

static MPU6500_TypeDef mpu = {0};

/*--- Low-level I2C ---*/
static int mpu6500_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[1] = {val};
    return (HAL_I2C_Mem_Write(&hi2c3, MPU_ADDR << 1, reg,
            I2C_MEMADD_SIZE_8BIT, buf, 1, 100) == HAL_OK) ? 0 : -1;
}

static int mpu6500_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return (HAL_I2C_Mem_Read(&hi2c3, MPU_ADDR << 1, reg,
            I2C_MEMADD_SIZE_8BIT, buf, len, 100) == HAL_OK) ? 0 : -1;
}

static int mpu6500_read_raw(int16_t *gyro, int16_t *accel)
{
    uint8_t buf[14];
    if (mpu6500_read_regs(REG_ACCEL_XOUT_H, buf, 14) != 0) {
        return -1;  // I2C 读取失败
    }

    accel[0] = (int16_t)((buf[0] << 8) | buf[1]);
    accel[1] = (int16_t)((buf[2] << 8) | buf[3]);
    accel[2] = (int16_t)((buf[4] << 8) | buf[5]);
    gyro[0]  = (int16_t)((buf[8] << 8) | buf[9]);
    gyro[1]  = (int16_t)((buf[10] << 8) | buf[11]);
    gyro[2]  = (int16_t)((buf[12] << 8) | buf[13]);
    return 0;
}

/*--- Gaussian filter ---*/
static float gaussian_filter(GaussianFilter_TypeDef *f, float input)
{
    f->history[f->index] = input;
    f->index = (f->index + 1) % GAUSSIAN_N;
    if (f->count < GAUSSIAN_N)
        f->count++;

    if (f->count < GAUSSIAN_N)
        return input;

    float sum = 0.0f;
    for (int i = 0; i < GAUSSIAN_N; i++) {
        int idx = (f->index + i) % GAUSSIAN_N;
        sum += gaussian_coeffs[i] * f->history[idx];
    }
    return sum;
}

/*--- Mahony ---*/
static void mahony_init(Mahony_TypeDef *m, float dt,
                        float kp1, float kp2, float ki1, float ki2)
{
    m->delta_time = dt;
    m->KP1 = kp1;  m->KP2 = kp2;
    m->KI1 = ki1;  m->KI2 = ki2;
    m->q0 = 1.0f;  m->q1 = 0.0f;
    m->q2 = 0.0f;  m->q3 = 0.0f;
    m->exInt = 0.0f;  m->eyInt = 0.0f;  m->ezInt = 0.0f;
}

static void mahony_update(Mahony_TypeDef *m,
                          float gx, float gy, float gz,
                          float ax, float ay, float az)
{
    float norm;
    float vx, vy, vz;
    float ex, ey, ez;

    if (m->q0 == 0.0f && m->q1 == 0.0f &&
        m->q2 == 0.0f && m->q3 == 0.0f)
        m->q0 = 1.0f;

    /* Normalize accel */
    norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm < 1e-6f) {
        ax = 0.0f;  ay = 0.0f;  az = 1.0f;
    } else {
        ax /= norm;  ay /= norm;  az /= norm;
    }

    /* Estimated gravity direction */
    vx = 2.0f * (m->q1 * m->q3 - m->q0 * m->q2);
    vy = 2.0f * (m->q0 * m->q1 + m->q2 * m->q3);
    vz = m->q0 * m->q0 - m->q1 * m->q1 - m->q2 * m->q2 + m->q3 * m->q3;

    /* Error */
    ex = ay * vz - az * vy;
    ey = az * vx - ax * vz;
    ez = (ax * vy - ay * vx) + 0.05f * (ex + ey);

    /* Integral */
    m->exInt += ex * m->KI1;
    m->eyInt += ey * m->KI1;
    m->ezInt += ez * m->KI2;

    /* Clamp integral */
    if (m->exInt >  0.05f) m->exInt =  0.05f;
    if (m->exInt < -0.05f) m->exInt = -0.05f;
    if (m->eyInt >  0.05f) m->eyInt =  0.05f;
    if (m->eyInt < -0.05f) m->eyInt = -0.05f;
    if (m->ezInt >  0.05f) m->ezInt =  0.05f;
    if (m->ezInt < -0.05f) m->ezInt = -0.05f;

    /* PI correction */
    gx += m->KP1 * ex + m->exInt;
    gy += m->KP1 * ey + m->eyInt;
    gz += m->KP2 * ez + m->ezInt;

    /* Note: Do NOT zero gz here — without a magnetometer,
       gyro Z is the ONLY source for yaw tracking.
       Zeroing it kills yaw estimation entirely. */

    /* Quaternion update */
    float halfT = 0.5f * m->delta_time;
    m->q0 += (-m->q1 * gx - m->q2 * gy - m->q3 * gz) * halfT;
    m->q1 += ( m->q0 * gx + m->q2 * gz - m->q3 * gy) * halfT;
    m->q2 += ( m->q0 * gy - m->q1 * gz + m->q3 * gx) * halfT;
    m->q3 += ( m->q0 * gz + m->q1 * gy - m->q2 * gx) * halfT;

    /* Normalize quaternion */
    norm = sqrtf(m->q0 * m->q0 + m->q1 * m->q1 +
                 m->q2 * m->q2 + m->q3 * m->q3);
    if (norm > 1e-6f) {
        m->q0 /= norm;  m->q1 /= norm;
        m->q2 /= norm;  m->q3 /= norm;
    }
}

static void mahony_to_euler(Mahony_TypeDef *m,
                            float *pitch, float *roll, float *yaw)
{
    float sinp = 2.0f * (m->q0 * m->q2 - m->q3 * m->q1);
    if (fabsf(sinp) >= 1.0f)
        *pitch = copysignf(90.0f, sinp);
    else
        *pitch = asinf(sinp) * RAD_TO_DEG;

    *roll = atan2f(2.0f * (m->q0 * m->q1 + m->q2 * m->q3),
                   1.0f - 2.0f * (m->q1 * m->q1 + m->q2 * m->q2))
            * RAD_TO_DEG;

    *yaw = atan2f(2.0f * (m->q0 * m->q3 + m->q1 * m->q2),
                  1.0f - 2.0f * (m->q2 * m->q2 + m->q3 * m->q3))
            * RAD_TO_DEG;
}

/*--- Public API ---*/

int MPU6050_DMP_Init(void)
{
    if (mpu.initialized)
        return 0;

    /* Reset */
    mpu6500_write_reg(REG_PWR_MGMT_1, 0x80);
    HAL_Delay(100);
    mpu6500_write_reg(REG_PWR_MGMT_1, 0x01);  /* PLL with X gyro */
    HAL_Delay(10);

    /* Config */
    mpu6500_write_reg(REG_SMPLRT_DIV, 1000 / SAMPLE_RATE - 1);
    mpu6500_write_reg(REG_LPF, 0x03);           /* 42Hz DLPF */
    mpu6500_write_reg(REG_GYRO_CFG, GYRO_FS_2000);
    mpu6500_write_reg(REG_ACCEL_CFG, ACCEL_FS_2G);

    mpu.gyro_sens  = GYRO_SENS_2000;
    mpu.accel_sens = ACCEL_SENS_2G;
    mpu.is_ready = 0;
    mpu.update_count = 0;

    /* Gyro bias calibration (keep sensor still!) */
    float bias_sum[3] = {0};
    int16_t raw_gyro[3], raw_accel[3];
    for (int i = 0; i < BIAS_SAMPLE_COUNT; i++) {
        mpu6500_read_raw(raw_gyro, raw_accel);
        bias_sum[0] += (float)raw_gyro[0] / mpu.gyro_sens;
        bias_sum[1] += (float)raw_gyro[1] / mpu.gyro_sens;
        bias_sum[2] += (float)raw_gyro[2] / mpu.gyro_sens;
        HAL_Delay(2);
    }
    mpu.gyro_bias[0] = bias_sum[0] / BIAS_SAMPLE_COUNT;
    mpu.gyro_bias[1] = bias_sum[1] / BIAS_SAMPLE_COUNT;
    mpu.gyro_bias[2] = bias_sum[2] / BIAS_SAMPLE_COUNT;

    /* Mahony filter init */
    mahony_init(&mpu.mahony, 1.0f / SAMPLE_RATE,
                10.0f, 5.0f, 0.005f, 0.002f);

    mpu.initialized = 1;
    mpu.is_ready = 1;
    return 0;
}

int MPU6050_DMP_Get_Data(float *pitch, float *roll, float *yaw)
{
    if (!mpu.is_ready)
        return -1;

    /* Read raw sensor data */
    int16_t raw_gyro[3], raw_accel[3];
    mpu6500_read_raw(raw_gyro, raw_accel);

    /* Convert to physical units */
    float gyro_dps[3], accel_g[3];
    gyro_dps[0] = (float)raw_gyro[0] / mpu.gyro_sens - mpu.gyro_bias[0];
    gyro_dps[1] = (float)raw_gyro[1] / mpu.gyro_sens - mpu.gyro_bias[1];
    gyro_dps[2] = (float)raw_gyro[2] / mpu.gyro_sens - mpu.gyro_bias[2];

    accel_g[0] = (float)raw_accel[0] / mpu.accel_sens;
    accel_g[1] = (float)raw_accel[1] / mpu.accel_sens;
    accel_g[2] = (float)raw_accel[2] / mpu.accel_sens;

    /* Gaussian filter */
    float gx = gaussian_filter(&mpu.gyro_filt[0], gyro_dps[0]);
    float gy = gaussian_filter(&mpu.gyro_filt[1], gyro_dps[1]);
    float gz = gaussian_filter(&mpu.gyro_filt[2], gyro_dps[2]);
    float ax = gaussian_filter(&mpu.accel_filt[0], accel_g[0]);
    float ay = gaussian_filter(&mpu.accel_filt[1], accel_g[1]);
    float az = gaussian_filter(&mpu.accel_filt[2], accel_g[2]);

    /* Gyro: dps → rad/s */
    gx *= DEG_TO_RAD;
    gy *= DEG_TO_RAD;
    gz *= DEG_TO_RAD;

    /* Mahony AHRS update */
    mahony_update(&mpu.mahony, gx, gy, gz, ax, ay, az);
    mpu.update_count++;

    /* Wait for filter convergence */
    if (mpu.update_count < 50) {
        *pitch = 0.0f;
        *roll  = 0.0f;
        *yaw   = 0.0f;
        return 0;
    }

    /* Quaternion → Euler */
    mahony_to_euler(&mpu.mahony, &mpu.pitch, &mpu.roll, &mpu.yaw);

    /* Normalize yaw to [0, 360) */
    mpu.yaw = normalize_angle_0_360(mpu.yaw);

    *pitch = mpu.pitch;
    *roll  = mpu.roll;
    *yaw   = mpu.yaw;
    return 0;
}

float normalize_angle_0_360(float angle)
{
    while (angle >= 360.0f) angle -= 360.0f;
    while (angle < 0.0f)    angle += 360.0f;
    return angle;
}

int MPU6050_Read_Raw(int16_t *gyro_raw, int16_t *accel_raw)
{
    if (!mpu.is_ready)
        return -1;

    return mpu6500_read_raw(gyro_raw, accel_raw);
}

uint8_t MPU6050_Get_WhoAmI(void)
{
    uint8_t id = 0;
    mpu6500_read_regs(0x75, &id, 1);  /* WHO_AM_I register */
    return id;
}
