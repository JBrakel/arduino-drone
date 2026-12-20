# Arduino-based Quadcopter Drone

A palm-sized quadcopter built from scratch: 3D-printed frame, hand-soldered motor driver, and a custom flight controller written in **bare-metal C** on an ATmega328P (no Arduino libraries, direct register access).

| Top | Bottom |
|-----|--------|
| ![Drone top](images/drone_top.png) | ![Drone bottom](images/drone_bottom.png) |

<!-- Demo video – to be added later
## 🎮 Demo
![Demo](results/demo.gif)
-->


## 📌 Project Status
**The drone does not fly yet.** All subsystems work: radio link, IMU, motor control, and a rate-mode PID loop. The drone reacts correctly to stick input and to being tilted by hand. A stable lift-off has not been achieved so far.

The main reasons found during testing:
- **Motor mismatch:** the brushed motors come in CW and CCW variants. Due to the frame layout, one motor in each pair runs against its designed direction, which gives noticeably less thrust and torque. A per-motor software trim compensates for this only partly.
- **A small, noisy system:** brushed motors, a breadboard-style driver and a low-cost IMU on a very light frame leave little margin. Motor noise disturbs the I²C bus, so the driver needs timeouts and error handling.

The project is a hands-on study of embedded control: writing low-level drivers, real-time timing, sensor calibration, PID control, and debugging hardware/software interaction.


## 🔧 Components
![Components](images/components.png)

- **Arduino Pro Mini** (ATmega328P, 3.3 V / 8 MHz)
- **nRF24L01** radio module (receiver)
- **MPU-6050** IMU (gyroscope + accelerometer)
- **4× brushed coreless motors** (2× CW, 2× CCW) + propellers
- **Custom MOSFET motor driver** (one MOSFET, Schottky flyback diode and resistor per motor)
- **1S LiPo battery** (3.7 V)
- **3D-printed frame**

| Motor driver | Schottky diode |
|--------------|----------------|
| ![Motor driver](images/ESC.png) | ![Schottky diode](images/schottky.png) |

The motor driver for all four motors fits on a few square centimetres of perfboard. The SMD Schottky diodes are barely visible between the tweezer tips.


## ⚡ Circuit
![Circuit](images/arduino_drone_bb.svg)

| Function       | AVR Pin | Arduino Pin |
|----------------|---------|-------------|
| Motor FL (CW)  | PB2     | D10         |
| Motor FR (CCW) | PD3     | D3          |
| Motor RL (CCW) | PD5     | D5          |
| Motor RR (CW)  | PD6     | D6          |
| nRF24 CE       | PB1     | D9          |
| nRF24 CSN      | PB0     | D8          |
| nRF24 MOSI     | PB3     | D11         |
| nRF24 MISO     | PB4     | D12         |
| nRF24 SCK      | PB5     | D13         |
| nRF24 IRQ      | PD2     | D2 (INT0)   |
| MPU-6050 SDA   | PC4     | A4          |
| MPU-6050 SCL   | PC5     | A5          |


## 🕹️ Motor Control Logic
A quadcopter has no control surfaces. It moves only by changing the speed of individual motors. The diagonal motors spin in the same direction (FL + RR clockwise, FR + RL counter-clockwise), so their torques cancel out when all four run equally.

| Throttle | Pitch | Roll | Yaw |
|----------|-------|------|-----|
| ![All motors](images/throttle.png) | ![Front motors](images/FL_FR.png) | ![Left motors](images/FL_RL.png) | ![Diagonal FL + RR](images/FL_RR.png) |
| All four motors: climb / descend | Front pair faster: nose up | Left pair faster: roll right | CW diagonal faster: turn around the vertical axis |
|  | ![Rear motors](images/RL_RR.png) | ![Right motors](images/FR_RR.png) | ![Diagonal FR + RL](images/FR_RL.png) |
|  | Rear pair faster: nose down | Right pair faster: roll left | CCW diagonal faster: turn the other way |

In the code, the **mixer** combines throttle and the three PID outputs into the four motor values:
```c
pwm_fl = throttle + roll - pitch + yaw;
pwm_fr = throttle - roll - pitch - yaw;
pwm_rr = throttle - roll + pitch + yaw;
pwm_rl = throttle + roll + pitch - yaw;
```


## 🛠️ Build

| 1. Motor driver | 2. Frame + motors | 3. Driver ↔ motor ↔ Arduino |
|-----------------|-------------------|-----------------------------|
| ![Motor driver](images/IMG_0181.png) | ![Frame and motors](images/IMG_0183.png) | ![Wiring driver, motor, Arduino](images/IMG_0185.png) |

| 4. Integrated into frame | 5. IMU + nRF24 wiring | 6. IMU mounted, antenna cables sorted |
|--------------------------|-----------------------|---------------------------------------|
| ![Integrated into frame](images/IMG_0191.png) | ![IMU and nRF24](images/IMG_0196.png) | ![IMU mounted](images/IMG_0197.png) |


## 💻 Software
Written in **pure C** with direct register access (avr-libc only, no Arduino functions). PlatformIO is used only as the toolchain.

**Drivers (all written from scratch)**
- **nRF24L01** over SPI, packet reception via the INT0 interrupt
- **I²C** master with timeouts, so a corrupted transfer can't hang the loop
- **MPU-6050**: gyro calibration at every start; accelerometer calibration on demand (send `c` over serial), stored in EEPROM
- **Timer-based `micros()`** on Timer0, which also generates PWM
- **Hardware PWM** on three timers (phase-correct, 8-bit) for the four motors
- **UART** for debugging and calibration commands

**Flight loop (rate / acro mode)**
- Fixed **250 Hz** loop with measured `dt`
- Radio packets only update the stick values. IMU, PID and motors run every pass.
- **Failsafe:** motors off if no packet arrives for 0.5 s
- Stick input → desired rotation rates (°/s) → **3 PID controllers** (roll, pitch, yaw) on the gyro rates → **X-mixer** → per-motor **trim**
- The I-term is held at zero below lift-off throttle, so it can't build up while the drone is on the ground


## 📺 Reference
The build is based on this YouTube tutorial:
https://www.youtube.com/watch?v=Sa6EslOHsI0&t=979s

The drone is controlled with my self-built nRF24L01 transmitter:
https://github.com/JBrakel/nrf24l01-transmitter/tree/main
