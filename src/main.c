#include <stdio.h>
#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdlib.h>

#include "config.h"
#include "spi.h"
#include "usart.h"
#include "joystick.h"
#include "adc.h"
#include "pwm.h"
#include "nrf.h"
#include "nrf24l01.h"
#include "shared.h"
#include "i2c.h"
#include "mpu6050.h"
#include "timer.h"
#include "pid.h"

#define MOTOR_FL LED_PIN_RIGHT // CW
#define MOTOR_FR LED_PIN_DOWN  // CCW
#define MOTOR_RL LED_PIN_UP    // CCW
#define MOTOR_RR LED_PIN_LEFT  // CW

// TODO tune PID params
// TODO The watchdog, so if the loop still hangs, the chip resets and the motors go off.
// TODO angle mode
// TODO rename LED_PIN to MOTOR positions

// Global variables
volatile uint8_t IS_NEW_DATA = 0;
volatile DualJoystickPacket joysticks;

PID pid_roll  = { .kp = 0.3, .ki = 0.0, .kd = 0.0 };
PID pid_pitch = { .kp = 0.3, .ki = 0.0, .kd = 0.0 };
PID pid_yaw   = { .kp = 0.5, .ki = 0.0, .kd = 0.0 };

// Interrupts
ISR(INT0_vect){
  // Clear interrupt in NRF module
  nrf_write_register(NRF_REG_STATUS, (1 << NRF_RX_DR));

  // Receive Data
  nrf_read_payload((uint8_t*)&joysticks, NRF_PAYLOAD_LENGTH);

  // Toggle new data flag
  IS_NEW_DATA = 1;
}

int main(){
  // Disable global interrupts during setup
  cli();

  // Motors off first
  led_init();
  pwm_init();

  // Init
  usart_init();
  adc_init();
  timer_init();
  spi_init();
  nrf_init();
  nrf_config_rx();

  i2c_init();
  uint8_t err = mpu6050_init();

  char buffer[128];
  ImuData imu;
  char ch;

  if(err){
      snprintf(buffer, sizeof(buffer), "init failed: 0x%02X\r\n", err);
      usart_tx(buffer);
      while(1){}
  }

  // calibrate gyro
  err = mpu6050_calibrate_gyro(MPU6050_CALIBRATION_RUNS);
  if(err){
      sprintf(buffer, "calib failed: 0x%02X\r\n", err);
      usart_tx(buffer);
      while(1){}
  }

  // load offsets from EEPROM
  err = mpu6050_load_offsets();
  if(err){ usart_tx("accel not calibrated - send 'c' on a level surface\r\n"); }
  else{ usart_tx("accel offsets loaded\r\n"); }
  nrf_write_register(NRF_REG_STATUS, 0x70);
  
  // Enable global interrupts
  sei();

  int16_t x_left = 0, y_left = 0, x_right = 0, y_right = 0;
  uint8_t sw_left, sw_right;
  uint8_t threshold = 15;
  uint8_t pressed_left, pressed_right;

  int16_t throttle = 0;
  int16_t pwm_fl = 0;
  int16_t pwm_fr = 0;
  int16_t pwm_rl = 0;
  int16_t pwm_rr = 0;

  uint8_t step_throttle = 10;

  uint8_t loop_count = 0;
  uint32_t now = micros();
  uint32_t last_loop = micros();
  uint32_t last_packet = micros();
  float dt, max_dt = 0;

  float roll_sp, pitch_sp, yaw_sp;
  while(1){

    now = micros();
    if(now - last_loop < LOOP_US){ continue; }
    dt = (now - last_loop) / 1000000.0f;
    if (dt > max_dt) max_dt = dt;
    last_loop = now;

    // calibration acc if needed
    if(throttle == 0 && usart_rx(&ch) && ch == 'c'){
      usart_tx("level calibration - frame level, don't move...\r\n");
      err = mpu6050_calibrate_accel(MPU6050_CALIBRATION_RUNS);
      if(err){
        sprintf(buffer, "calib accel failed: 0x%02X\r\n", err);
        usart_tx(buffer);
        continue;
      }
      mpu6050_save_offsets();
      usart_tx("saved.\r\n");
    }

    if (IS_NEW_DATA) {
      IS_NEW_DATA = 0;
      last_packet = now;

      // Extract joystick data
      cli();
      x_left = joysticks.left.x;
      y_left = joysticks.left.y;
      sw_left = joysticks.left.button;

      x_right = joysticks.right.x;
      y_right = joysticks.right.y;
      sw_right = joysticks.right.button;
      sei();

      pressed_left = (sw_left == 0) ? 1 : 0;
      pressed_right = (sw_right == 0) ? 1 : 0;

      // --------------------------------------------------------

      // Deadzone for joystick
      if(abs(y_left) < threshold) y_left = 0;
      if(abs(x_left) < threshold) x_left = 0;
      if(abs(y_right) < threshold) y_right = 0;
      if(abs(x_right) < threshold) x_right = 0;

      // --------------------------------------------------------

      // Joysticks - Desired behavior
      throttle += (y_left > 0) ? step_throttle : (y_left < 0) ? -step_throttle : 0; 

      if(throttle > 255) throttle = 255;
      if(throttle < 0) throttle = 0;
    }

    // read IMU
    err = mpu6050_read(&imu);
    if(err){
      sprintf(buffer, "Read failed: 0x%02X\r\n", err);
      usart_tx(buffer);
    }

    // Failsafe
    if(now - last_packet > FAILSAFE_US){ throttle = 0; }
    
    // compute setpoints – desired rotation rates in °/s
    roll_sp  = x_right / 128.0f * RATE_MAX_DPS;
    pitch_sp = y_right / 128.0f * RATE_MAX_DPS;
    yaw_sp   = x_left  / 128.0f * RATE_MAX_DPS;

    // IMU measurements
    float sensor_roll  = imu.gyro_x;
    float sensor_pitch = imu.gyro_y;
    float sensor_yaw   = imu.gyro_z;

    // --------------------------------------------------------

    // PID controller
    if(throttle == 0){
      pwm_fl = 0;
      pwm_fr = 0;
      pwm_rl = 0;
      pwm_rr = 0;
      pid_init(&pid_roll);
      pid_init(&pid_pitch);
      pid_init(&pid_yaw);
    }
    else{
      if(throttle < THROTTLE_LIFTOFF){
        pid_roll.integral  = 0;
        pid_pitch.integral = 0;
        pid_yaw.integral   = 0;
      }
      float pid_roll_out = pid_compute(&pid_roll, roll_sp, sensor_roll, dt);
      float pid_pitch_out = pid_compute(&pid_pitch, pitch_sp, sensor_pitch, dt);
      float pid_yaw_out = pid_compute(&pid_yaw, yaw_sp, sensor_yaw, dt);

      pwm_fl = throttle + pid_roll_out - pid_pitch_out + pid_yaw_out;
      pwm_fr = throttle - pid_roll_out - pid_pitch_out - pid_yaw_out;
      pwm_rr = throttle - pid_roll_out + pid_pitch_out + pid_yaw_out;
      pwm_rl = throttle + pid_roll_out + pid_pitch_out - pid_yaw_out;
    }
    
    // --------------------------------------------------------
    
    // Clamping
    if(pwm_fl > 255) pwm_fl = 255; if(pwm_fl < 0) pwm_fl = 0;
    if(pwm_fr > 255) pwm_fr = 255; if(pwm_fr < 0) pwm_fr = 0;
    if(pwm_rl > 255) pwm_rl = 255; if(pwm_rl < 0) pwm_rl = 0;
    if(pwm_rr > 255) pwm_rr = 255; if(pwm_rr < 0) pwm_rr = 0;

    // Motor trim (after clamping: max 255 * 100 fits in int16)
    pwm_fl = pwm_fl * TRIM_FL / 100;
    pwm_fr = pwm_fr * TRIM_FR / 100;
    pwm_rl = pwm_rl * TRIM_RL / 100;
    pwm_rr = pwm_rr * TRIM_RR / 100;

    // Apply PWM values to motors
    pwm_set(MOTOR_FL, pwm_fl);
    pwm_set(MOTOR_FR, pwm_fr);
    pwm_set(MOTOR_RL, pwm_rl);
    pwm_set(MOTOR_RR, pwm_rr);
      
    // --------------------------------------------------------

    // DEBUG: print every 25th pass (10 Hz)
    // loop_count++;
    // if (loop_count >= 25) {
    //   loop_count = 0;
    //   sprintf(buffer, "thr=%d g=%d,%d,%d sp=%d,%d,%d pwm=%d,%d,%d,%d dtmax=%lu\r\n",
    //           throttle,
    //           (int)(imu.gyro_x * 10), (int)(imu.gyro_y * 10), (int)(imu.gyro_z * 10),
    //           (int)roll_sp, (int)pitch_sp, (int)yaw_sp,
    //           pwm_fl, pwm_fr, pwm_rl, pwm_rr,
    //           (unsigned long)(max_dt * 1000000.0f));
    //   usart_tx(buffer);
    //   max_dt = 0;
    // }

    // Printing
    // sprintf(
    //   buffer, "acc = (%.2f, %.2f, %.2f) | gyro = (%.2f, %.2f, %.2f) \r\n", 
    //   imu.acc_x, imu.acc_y, imu.acc_z, imu.gyro_x, imu.gyro_y, imu.gyro_z
    // );
    // sprintf(buffer,"(%4d, %4d, %4d), (%4d, %4d, %4d)\r\n", x_left, y_left, pressed_left, x_right, y_right, pressed_right);
    // sprintf(buffer, "OCR0A=%3d  ", OCR0A);
    // usart_tx(buffer);  
  }
}