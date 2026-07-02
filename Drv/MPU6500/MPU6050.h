#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

int MPU6050_DMP_Init(void);
int MPU6050_DMP_Get_Data(float *pitch, float *roll, float *yaw);
float normalize_angle_0_360(float angle);

/* 读取原始传感器数据 */
int MPU6050_Read_Raw(int16_t *gyro_raw, int16_t *accel_raw);
uint8_t MPU6050_Get_WhoAmI(void);

#endif
