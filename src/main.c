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

#define MOTOR_FL LED_PIN_RIGHT // CW
#define MOTOR_FR LED_PIN_DOWN  // CCW
#define MOTOR_RL LED_PIN_UP    // CCW
#define MOTOR_RR LED_PIN_LEFT  // CW

typedef struct {
  float kp;
  float ki;
  float kd;

  float error_prev;
  float integral;
} PID;


// TODO rename LED_PIN to MOTOR positions


// Global variables
volatile uint8_t IS_NEW_DATA = 0;
volatile DualJoystickPacket joysticks;

/* TODO: rate-mode start gains
 * Now the PID works on RATES: error in °/s (up to ±200), output is added
 * to the PWM value (0..255). kp = 1.2 would give 240 at full stick -> far
 * too much. Start small, P only:
 *   roll/pitch: kp ≈ 0.3, ki = 0, kd = 0
 *   yaw:        kp ≈ 0.5, ki = 0, kd = 0
 * Tune later (props on, tied down / held): raise kp until it starts to
 * oscillate, then back off ~30 %. ki/kd come after that.
 */
PID pid_roll  = { .kp = 1.2, .ki = 0.0, .kd = 0.04 };
PID pid_pitch = { .kp = 1.2, .ki = 0.0, .kd = 0.04 };
PID pid_yaw   = { .kp = 2.0, .ki = 0.0, .kd = 0.0 };

/* TODO: void pid_reset(PID *pid) – set integral and error_prev to 0.
 * Call it for all three PIDs while throttle == 0 (on the ground).
 * Why: otherwise the integral collects errors on the ground (e.g. from
 * carrying the drone) and kicks the motors at take-off ("I-term windup").
 */

// PID controller
float pid_compute(PID *pid, float desired, float measured, float dt){
  float error = desired - measured;
  pid->integral += error * dt;
  
  float derivative = (error - pid->error_prev) / dt;
  float output = pid->kp * error + 
                 pid->ki * pid->integral + 
                 pid->kd * derivative;

  pid->error_prev = error;
  return output;
}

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

  // Init
  usart_init();
  // switch_init();
  adc_init();
  led_init();
  pwm_init();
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

  // Enable global interrupts
  sei();

  

  nrf_write_register(NRF_REG_STATUS, 0x70);

  
  int16_t x_left, y_left, x_right, y_right;
  uint8_t sw_left, sw_right, pressed_left, pressed_right;
  // char buffer[120];
  uint8_t threshold = 15;

  int16_t throttle = 0;
  int16_t yaw = 0;
  int16_t pitch = 0;
  int16_t roll = 0;
  int16_t pwm_fl = 0;
  int16_t pwm_fr = 0;
  int16_t pwm_rl = 0;
  int16_t pwm_rr = 0;

  uint8_t step_throttle = 10;
  uint8_t step_yaw = 10;
  uint8_t step_pitch = 10;
  uint8_t step_roll = 10;

  uint8_t IS_DEBUGGING = 0;
  uint8_t IS_PID = 0;

  /* ==========================================================================
   * TODO: RATE-MODE FLIGHT LOOP – target structure
   * ==========================================================================
   * Today everything runs only when a radio packet arrives (~25 Hz, and
   * irregular). A flight controller needs a FIXED loop rate, independent of
   * the radio. New order per pass:
   *
   *   A. TIMING     wait until LOOP_US has passed since the last pass,
   *                 dt = measured time in seconds
   *   B. CALIB      'c' trigger (already done, stays as it is)
   *   C. RADIO      only IF a packet arrived: copy sticks, deadzone,
   *                 throttle steps, remember the packet time
   *   D. FAILSAFE   no packet for FAILSAFE_US -> throttle = 0
   *   E. IMU        mpu6050_read() EVERY pass
   *   F. SETPOINTS  sticks -> desired rates in °/s
   *   G. PID+MIXER  throttle == 0 -> all off + pid_reset()
   *                 else         -> 3x pid_compute + mixer + clamp
   *   H. MOTORS     pwm_set() x4  EVERY pass
   *   I. DEBUG      print only every Nth pass
   *
   * A–I is the RUNTIME order per pass. WORK order (test after each step):
   *   1. pwm.c      Phase Correct PWM 31 kHz  -> throttle 0: motors fully still, no whine
   *   2. timer.c    micros()                  -> +~1,000,000 per second
   *   3. A          fixed loop timing         -> print dt ≈ 4000 µs
   *   4. C, E, H    restructure the loop      -> motors react to throttle as before
   *   5. I          print every 25th, 38400   -> dt stays ≈ 4000 µs while printing
   *   6. D          failsafe                  -> remote off -> throttle 0
   *   7. F, G       setpoints + PID + mixer   -> SIGN TEST, props OFF
   *   8. tuning     props on, drone tied down / held
   *
   * The LED/IS_DEBUGGING branch is not needed for flying – you can drop it.
   *
   * Variables you need before the loop:
   *   uint32_t last_loop   = micros();   start value -> first dt is sane
   *   uint32_t last_packet = micros();
   *   uint16_t loop_count  = 0;          for I.
   *   float dt;
   * ======================================================================== */
  uint8_t loop_count = 0;
  uint32_t now = micros();
  uint32_t last_loop = micros();
  float dt;
  while(1){

    now = micros();
    if(now - last_loop < LOOP_US){ continue; }
    dt = (now - last_loop) / 1000000.0f;        // us -> s
    last_loop = now;

    // loop_count++;
    // if(loop_count >= 250){
    //   sprintf(buffer, "dt=%f\r\n", dt);
    //   usart_tx(buffer);  
    //   loop_count = 0;
    // }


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

    /* TODO C: RADIO – this if-block should only handle the sticks:
     *   - last_packet = now;
     *   - copy joysticks.* with interrupts off (cli() ... sei()): the ISR
     *     can overwrite the struct in the middle of copying
     *   - deadzone + throttle steps (existing code)
     *   Everything from IMU to pwm_set() moves OUT of this block (E–H).
     */
    if (IS_NEW_DATA) {
      IS_NEW_DATA = 0;

      // TODO E: move the IMU read out of this block -> every pass
      // read IMU
      err = mpu6050_read(&imu);
      if(err){
        sprintf(buffer, "Read failed: 0x%02X\r\n", err);
        usart_tx(buffer);
      }

      // Extract joystick data
      x_left = joysticks.left.x;
      y_left = joysticks.left.y;
      sw_left = joysticks.left.button;
      pressed_left = (sw_left == 0) ? 1 : 0;

      x_right = joysticks.right.x;
      y_right = joysticks.right.y;
      sw_right = joysticks.right.button;
      pressed_right = (sw_right == 0) ? 1 : 0;

      // --------------------------------------------------------

      // Convert for PWM
      uint16_t x_left_pwm = abs(x_left) * 2;
      uint16_t y_left_pwm = abs(y_left) * 2;
      uint16_t x_right_pwm = abs(x_right) * 2;
      uint16_t y_right_pwm = abs(y_right) * 2;
      
      // Clamp values to 255
      if(x_left_pwm > 255)  x_left_pwm = 255;
      if(y_left_pwm > 255)  y_left_pwm = 255;
      if(x_right_pwm > 255) x_right_pwm = 255;
      if(y_right_pwm > 255) y_right_pwm = 255;

      // --------------------------------------------------------

      if(!IS_DEBUGGING){

        // Deadzone for joystick
        if(abs(y_left) < threshold) y_left = 0;
        if(abs(x_left) < threshold) x_left = 0;
        if(abs(y_right) < threshold) y_right = 0;
        if(abs(x_right) < threshold) x_right = 0;

        // --------------------------------------------------------

        // Joysticks - Desired behavior
        // Left joystick (y-axis): Throttle 
        throttle += (y_left > 0) ? step_throttle : (y_left < 0) ? -step_throttle : 0; 

        if(throttle > 255) throttle = 255;
        if(throttle < 0) throttle = 0;

        // Left joystick (x-axis): Yaw
        yaw = (x_left > 0) ? step_yaw : (x_left < 0) ? -step_yaw : 0;

        // Righ joystick (y-axis):
        pitch = (y_right > 0) ? step_pitch : (y_right < 0) ? -step_pitch : 0;

        // Righ joystick (x-axis):
        roll = (x_right > 0) ? step_roll : (x_right < 0) ? -step_roll : 0;

        // ======== TODO: end of block C (radio). Everything below -> E..H ========

        /* TODO D: FAILSAFE (outside the radio block, every pass)
         *   if (now - last_packet > FAILSAFE_US) throttle = 0;
         *   Why: remote off / out of range -> the last stick values would
         *   stay forever. With throttle 0, G switches all motors off.
         */

        /* TODO F: SETPOINTS – desired rotation rates in °/s
         *   The step logic above (roll = ±step_roll) gives only 3 values.
         *   For rate mode use the stick proportionally instead:
         *     roll_sp  = x_right / 128.0f * RATE_MAX_DPS;
         *     pitch_sp = y_right / 128.0f * RATE_MAX_DPS;
         *     yaw_sp   = x_left  / 128.0f * RATE_MAX_DPS;
         *   Stick centred (deadzone) -> 0 °/s -> "hold the current attitude".
         *   Throttle stays the step logic for now.
         */

        // IMU Sensor - Measured behavior
        /* TODO G: in RATE mode the measured values are simply the gyro rates:
         *   roll -> imu.gyro_x,  pitch -> imu.gyro_y,  yaw -> imu.gyro_z
         *   -> the placeholders + "simulate drift" lines can go.
         *   (assumes the MPU X arrow points to the front – check the board)
         */
        float sensor_roll  = 0.0f;
        float sensor_pitch = 0.0f;
        float sensor_yaw   = 0.0f;

        // Example: simulate small drift
        sensor_roll += 0.5;
        sensor_pitch -= 0.2;

        // --------------------------------------------------------

        /* TODO G: PID + MIXER
         *   - throttle == 0 -> all four pwm = 0 and pid_reset() x3, NO PID
         *   - else          -> pid_compute(&pid_x, x_sp, gyro, dt) x3 + mixer
         *   - dt: the MEASURED one from A – delete the fixed 0.01 below
         *   - IS_PID / the non-PID branch are no longer needed
         *
         * SIGN TEST (props OFF, throttle a bit above 0, sticks centred):
         *   roll the drone by hand to the right (right side goes down)
         *   -> the RIGHT motors must speed up (they push the side back up).
         *   Same for pitch (nose down -> front motors faster) and yaw.
         *   If one axis does the opposite: flip the sign of that gyro value
         *   (e.g. -imu.gyro_x). A wrong sign = the drone flips instantly.
         */
        // PID controller
        if(IS_PID){
          // float dt = 0.01;
          float pid_roll_out = pid_compute(&pid_roll, roll, sensor_roll, dt);
          float pid_pitch_out = pid_compute(&pid_pitch, pitch, sensor_pitch, dt);
          float pid_yaw_out = pid_compute(&pid_yaw, yaw, sensor_yaw, dt);

          pwm_fl = throttle + pid_roll_out - pid_pitch_out + pid_yaw_out;
          pwm_fr = throttle - pid_roll_out - pid_pitch_out - pid_yaw_out;
          pwm_rr = throttle - pid_roll_out + pid_pitch_out + pid_yaw_out;
          pwm_rl = throttle + pid_roll_out + pid_pitch_out - pid_yaw_out;
        }
        
        // --------------------------------------------------------

        // Motor PWM calculation
        else{
          pwm_fl = throttle + roll - pitch + yaw;
          pwm_fr = throttle - roll - pitch - yaw;
          pwm_rr = throttle - roll + pitch + yaw;
          pwm_rl = throttle + roll + pitch - yaw;

          // Safety: no throttle = all motors off
          if (throttle == 0) {
            pwm_fl = pwm_fr = pwm_rl = pwm_rr = 0;
          }
        }
        
        // Clamping
        if(pwm_fl > 255) pwm_fl = 255; if(pwm_fl < 0) pwm_fl = 0;
        if(pwm_fr > 255) pwm_fr = 255; if(pwm_fr < 0) pwm_fr = 0;
        if(pwm_rl > 255) pwm_rl = 255; if(pwm_rl < 0) pwm_rl = 0;
        if(pwm_rr > 255) pwm_rr = 255; if(pwm_rr < 0) pwm_rr = 0;

        // Apply PWM values to motors
        pwm_set(MOTOR_FL, pwm_fl);
        pwm_set(MOTOR_FR, pwm_fr);
        pwm_set(MOTOR_RL, pwm_rl);
        pwm_set(MOTOR_RR, pwm_rr);

      }

      // --------------------------------------------------------

      else{
        x_right = -x_right;
        y_right = -y_right;
        x_left = -x_left;
        y_left = -y_left;

        // Use highest value 
        uint16_t up_value = 0;
        if (y_left > threshold || y_right > threshold) {
            up_value = (y_left > y_right) ? y_left_pwm : y_right_pwm;
        }

        uint16_t down_value = 0;
        if (y_left < -threshold || y_right < -threshold) {
            down_value = (abs(y_left) > abs(y_right)) ? y_left_pwm : y_right_pwm;
        }

        uint16_t left_value = 0;
        if (x_left < -threshold || x_right < -threshold) {
            left_value = (abs(x_left) > abs(x_right)) ? x_left_pwm : x_right_pwm;
        }

        uint16_t right_value = 0;
        if (x_left > threshold || x_right > threshold) {
            right_value = (x_left > x_right) ? x_left_pwm : x_right_pwm;
        }

        // --------------------------------------------------------

        // Evaluate buttons
        if (pressed_left || pressed_right) {
            pwm_set(LED_PIN_LEFT, 255);
            pwm_set(LED_PIN_UP, 255);
            pwm_set(LED_PIN_RIGHT, 255);
            pwm_set(LED_PIN_DOWN, 255);
        } 

        // Idle case
        else if (x_left == 0 && y_left == 0 && x_right == 0 && y_right == 0) {
            pwm_set(LED_PIN_LEFT, 0);
            pwm_set(LED_PIN_RIGHT, 0);
            pwm_set(LED_PIN_UP, 0);
            pwm_set(LED_PIN_DOWN, 0);
        } 
        
        // Set LEDs 
        else {
            pwm_set(LED_PIN_UP, up_value);
            pwm_set(LED_PIN_DOWN, down_value);
            pwm_set(LED_PIN_LEFT, left_value);
            pwm_set(LED_PIN_RIGHT, right_value);
        }

      }
        
      // --------------------------------------------------------

      /* TODO I: DEBUG – print only every Nth pass, e.g. every 25th (= 10 Hz)
       *   if (++loop_count >= 25) { loop_count = 0; ...print... }
       *   Why: one 60-char line at 9600 baud blocks ~60 ms -> 15 loop
       *   passes lost. Even at 10 Hz that is too much -> also raise the baud:
       *     BAUDRATE 38400 in config.h (16 MHz: UBRR = 25, error 0.2 %)
       *     monitor_speed = 38400 in platformio.ini
       *   Short lines, e.g. "sp r=.. | gyro r=.. | pwm fl=.. fr=.. rl=.. rr=..",
       *   plus dt in µs once to check the loop really runs at 4000 µs.
       */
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
} 
