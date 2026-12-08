#ifndef MPU6050_H
#define MPU6050_H

#include "config.h"

uint8_t mpu6050_init(void);
uint8_t mpu6050_read(ImuData *imu);
uint8_t mpu6050_calibrate_gyro(uint16_t samples);
uint8_t mpu6050_calibrate_accel(uint16_t samples);
void    mpu6050_save_offsets(void);
uint8_t mpu6050_load_offsets(void);

#endif