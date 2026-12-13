#ifndef CONFIG_H
#define CONFIG_H

#include <avr/io.h>

// --------------------------------------------------------

// SHARED CONFIG
// #define CPU_F 16000000UL
#define CPU_F F_CPU
#define BAUDRATE 38400
#define NRF_ADDRESS {0x00, 0x00, 0x00, 0x00, 0x01}
#define CHANNEL 76

// --------------------------------------------------------

// SETTING & CLEARING BITS
#define SET_BIT(byte, bit)    ((byte) |=  (1 << bit))
#define CLEAR_BIT(byte, bit)  ((byte) &= ~(1 << bit))

// --------------------------------------------------------

// LEDS CONFIG
#define LED_PIN_LEFT   PD6
// #define LED_PIN_LEFT   PD7
#define LED_PIN_RIGHT  PB2
#define LED_PIN_UP     PD5
#define LED_PIN_DOWN   PD3

// --------------------------------------------------------

// JOYSTICK CONFIG
#define PIN_SW_LEFT    (1 << PD2)
#define PIN_SW_RIGHT   (1 << PD7)
#define PIN_X_LEFT     1 
#define PIN_Y_LEFT     0
#define PIN_X_RIGHT    2
#define PIN_Y_RIGHT    3


typedef struct {
    int16_t x;
    int16_t y;
    uint8_t button;
} JoystickPacket;


typedef struct {
    JoystickPacket left;
    JoystickPacket right;
} DualJoystickPacket;

#define NRF_PAYLOAD_LENGTH sizeof(DualJoystickPacket)

// --------------------------------------------------------

// SPI CONFIG
#define PIN_CE      (1 << PB1)
#define PIN_CSN     (1 << PB0)
#define PIN_SCK     (1 << PB5)
#define PIN_MISO    (1 << PB4)
#define PIN_MOSI    (1 << PB3)
#define PIN_SS      (1 << PB2)

#define CE_HIGH()   (PORTB |= PIN_CE)
#define CE_LOW()    (PORTB &= ~PIN_CE)
#define CSN_HIGH()  (PORTB |= PIN_CSN)
#define CSN_LOW()   (PORTB &= ~PIN_CSN)

// --------------------------------------------------------

// I2C
#define I2C_FREQ                100000UL   // 100 KHz
#define MPU6050_WHO_AM_I        0x75
#define MPU6050_WHO_AM_I_VALUE  0x68
#define MPU6050_ERR_WRONG_ID    0x01
#define MPU6050_PWR_MGMT_1      0x6B

// --------------------------------------------------------

// MPU6050
#define MPU6050_ADDR 0x68
#define ACCEL_XOUT_H 0x3B

#define ACCEL_SCALE 16384.0f
#define GYRO_SCALE  131.0f

#define MPU6050_CALIBRATION_RUNS_DISCARD    20
#define MPU6050_CALIBRATION_RUNS            500
#define MPU6050_ERR_BAD_ARG                 0x02
#define MPU6050_EEPROM_MAGIC                0xA5C3
#define MPU6050_ERR_NOT_CALIBRATED          0x03
#define MPU6050_CONFIG                      0x1A
#define MPU6050_DLPF_42HZ                   0x03

// --------------------------------------------------------

// flight loop config
#define LOOP_US 4000 // 250 Hz
#define FAILSAFE_US 500000UL
/* TODO: flight loop config (rate mode)
 * - LOOP_US        loop period in µs. 4000 -> 250 Hz (MPU with DLPF delivers
 *                  1 kHz, I2C read of 14 bytes at 100 kHz takes ~1.6 ms)
 * - RATE_MAX_DPS   rotation rate at full stick, e.g. 200.0f (°/s)
 *                  stick range is -127..128 -> desired = stick / 128 * RATE_MAX_DPS
 * - FAILSAFE_US    no radio packet for this long -> motors off, e.g. 500000UL
 */

typedef struct{
  // acc in g
  float acc_x;
  float acc_y;
  float acc_z;
  // gyro in °/s
  float gyro_x;
  float gyro_y;
  float gyro_z;
} ImuData;

typedef struct{
  uint16_t magic;   // "EEPROM holds valid data"
  float acc_x;
  float acc_y;
  float acc_z;
  // gyro measured at every start!
}Mpu6050Calib;

// --------------------------------------------------------


#endif