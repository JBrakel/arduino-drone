#include "mpu6050.h"
#include "i2c.h"
#include <util/delay.h>
#include <avr/eeprom.h>

static ImuData offsets = {0};
static Mpu6050Calib EEMEM ee_calib;

uint8_t mpu6050_init(void){
    uint8_t err, who;
    err = i2c_read_reg(MPU6050_ADDR, MPU6050_WHO_AM_I, &who);
    if(err != 0x00){ return err; }
    if(who != MPU6050_WHO_AM_I_VALUE){ return MPU6050_ERR_WRONG_ID; }
    err = i2c_write_reg(MPU6050_ADDR, MPU6050_PWR_MGMT_1, 0x00);
    if(err != 0x00){ return err; }
    err = i2c_write_reg(MPU6050_ADDR, MPU6050_CONFIG, MPU6050_DLPF_42HZ);
    if(err != 0x00){ return err; }
    return 0;
}

uint8_t mpu6050_read(ImuData *imu){
  // read raw sensor data
  uint8_t IMU_data_raw[14], len = 14;
  uint8_t err = i2c_read_regs(MPU6050_ADDR, ACCEL_XOUT_H, IMU_data_raw, len);
  if(err != 0){ return err; }
  
  // 1. combine upper and lower 8 bits to int16_t, 2. scale, 3. store in struct
  imu->acc_x = (int16_t)((IMU_data_raw[0] << 8) | IMU_data_raw[1]) / ACCEL_SCALE;
  imu->acc_y = (int16_t)((IMU_data_raw[2] << 8) | IMU_data_raw[3]) / ACCEL_SCALE;
  imu->acc_z = (int16_t)((IMU_data_raw[4] << 8) | IMU_data_raw[5]) / ACCEL_SCALE;

  imu->gyro_x = (int16_t)((IMU_data_raw[8] << 8)  | IMU_data_raw[9])  / GYRO_SCALE;
  imu->gyro_y = (int16_t)((IMU_data_raw[10] << 8) | IMU_data_raw[11]) / GYRO_SCALE;
  imu->gyro_z = (int16_t)((IMU_data_raw[12] << 8) | IMU_data_raw[13]) / GYRO_SCALE;

  imu->gyro_x -= offsets.gyro_x;
  imu->gyro_y -= offsets.gyro_y;
  imu->gyro_z -= offsets.gyro_z;

  imu->acc_x -= offsets.acc_x;
  imu->acc_y -= offsets.acc_y;
  imu->acc_z -= offsets.acc_z;

  return 0;
}

uint8_t mpu6050_calibrate_gyro(uint16_t samples)
{
    if(samples == 0){ return MPU6050_ERR_BAD_ARG; }
    offsets.gyro_x = 0; offsets.gyro_y = 0; offsets.gyro_z = 0;

    ImuData sums = {0};
    uint8_t err;
    ImuData imu_calibration;
    for(int i=0; i<MPU6050_CALIBRATION_RUNS_DISCARD; i++){
      err = mpu6050_read(&imu_calibration);
      if(err){ return err; }
      _delay_ms(2);
    }

    for(uint16_t i=0; i<samples; i++){
      err = mpu6050_read(&imu_calibration);
      if(err){ return err; }
      sums.gyro_x += imu_calibration.gyro_x;
      sums.gyro_y += imu_calibration.gyro_y;
      sums.gyro_z += imu_calibration.gyro_z;
      _delay_ms(2);
    }

    offsets.gyro_x = sums.gyro_x / samples;
    offsets.gyro_y = sums.gyro_y / samples;
    offsets.gyro_z = sums.gyro_z / samples;

    return 0;
}

uint8_t mpu6050_calibrate_accel(uint16_t samples)
{
    if(samples == 0){ return MPU6050_ERR_BAD_ARG; }

    offsets.acc_x = 0; offsets.acc_y = 0; offsets.acc_z = 0;
    ImuData sums = {0};

    uint8_t err;
    ImuData imu_calibration;
    for(int i=0; i<MPU6050_CALIBRATION_RUNS_DISCARD; i++){
      err = mpu6050_read(&imu_calibration);
      if(err){ return err; }
      _delay_ms(2);
    }

    for(uint16_t i=0; i<samples; i++){
      err = mpu6050_read(&imu_calibration);
      if(err){ return err; }
      sums.acc_x += imu_calibration.acc_x;
      sums.acc_y += imu_calibration.acc_y;
      sums.acc_z += imu_calibration.acc_z;
      _delay_ms(2);
    }

    offsets.acc_x = sums.acc_x / samples;
    offsets.acc_y = sums.acc_y / samples;
    offsets.acc_z = sums.acc_z / samples - 1.0f;

    return 0;
}

void mpu6050_save_offsets(void)
{
    // 1. Local variable of EEPROM struct type (in RAM)
    Mpu6050Calib calib;

    // 2. Fill it
    calib.magic = MPU6050_EEPROM_MAGIC;
    calib.acc_x = offsets.acc_x;
    calib.acc_y = offsets.acc_y;
    calib.acc_z = offsets.acc_z;

    // 3. Copy into EEPROM
    eeprom_update_block(&calib, &ee_calib, sizeof(calib));
}

uint8_t mpu6050_load_offsets(void)
{
    // 1. Local variable of EEPROM struct type
    Mpu6050Calib calib;

    // 2. Copy from EEPROM
    eeprom_read_block(&calib, &ee_calib, sizeof(calib));

    // 3. Check magic
    if(calib.magic != MPU6050_EEPROM_MAGIC){ return MPU6050_ERR_NOT_CALIBRATED; }
    offsets.acc_x = calib.acc_x;
    offsets.acc_y = calib.acc_y;
    offsets.acc_z = calib.acc_z;
    
    return 0;
}