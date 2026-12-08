# Arduino-based Quadcopter Drone

## 🎮 Demo
![Demo](results/demo.gif)


| Top | Bottom |
|-----|--------|
| ![Final top](images/IMG_0198.png) | ![Final bottom](images/IMG_0202.png) |


## 🔧 Electronic Components
- **Arduino Pro Mini** (ATmega328P, 3.3 V / 8 MHz)
- **nRF24L01 module** (receiver, with antenna)
- **IMU** (gyroscope + accelerometer)
- **4× Brushless motors** (2× CW, 2× CCW) + propellers
- **4× ESCs** (electronic speed controllers)
- **Battery + connector**
- **3D-printed frame**


## ⚡ Circuit
![Circuit](images/arduino_drone_bb.svg)

| Function       | AVR Pin | Arduino Pin |
|----------------|---------|-------------|
| ESC FL (CW)    | PB2     | D10         |
| ESC FR (CCW)   | PD3     | D3          |
| ESC RL (CCW)   | PD5     | D5          |
| ESC RR (CW)    | PD6     | D6          |
| nRF24 CE       | PB1     | D9          |
| nRF24 CSN      | PB0     | D8          |
| nRF24 MOSI     | PB3     | D11         |
| nRF24 MISO     | PB4     | D12         |
| nRF24 SCK      | PB5     | D13         |
| nRF24 IRQ      | PD2     | D2 (INT0)   |


## 🛠️ Build

| 1. ESC | 2. Frame + motors | 3. ESC ↔ motor ↔ Arduino |
|--------|-------------------|--------------------------|
| ![ESC](images/IMG_0181.png) | ![Frame and motors](images/IMG_0183.png) | ![Wiring ESC, motor, Arduino](images/IMG_0185.png) |

| 4. Integrated into frame | 5. IMU + nRF24 wiring | 6. IMU mounted, antenna cables sorted |
|--------------------------|-----------------------|---------------------------------------|
| ![Integrated into frame](images/IMG_0191.png) | ![IMU and nRF24](images/IMG_0196.png) | ![IMU mounted](images/IMG_0197.png) |


## 📺 Reference
The build is based on this YouTube tutorial:  
https://www.youtube.com/watch?v=Sa6EslOHsI0&t=979s

The drone is controlled with my self-built nRF24L01 transmitter:  
https://github.com/JBrakel/nrf24l01-transmitter/tree/main


## 💻 Software
The code in this repository is written in **pure C** (direct register access, no Arduino libraries). It was used **only for testing the individual motors** and the radio link:

- receiving joystick packets via **nRF24L01** (SPI + INT0 interrupt)
- driving each ESC with **hardware PWM**
- basic throttle / yaw / pitch / roll motor mixing
- UART output for debugging

<!-- > ⚠️ **This code is not a flight controller.**  
> To actually fly the drone, we use **[MultiWii](https://github.com/multiwii)**. -->

TODOS:
- add further images
- this project provides a custom and naive flight controller
- explain how calibration works: press 'c', samples are averaged and offset automatically subtracted.