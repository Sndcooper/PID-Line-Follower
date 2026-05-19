# 🤖 linefollower2

![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)

An advanced, ESP32-based PID line-following robot optimized for high velocity and live tuning over Bluetooth. This project has evolved from an ESP8266 (NodeMCU) platform to a modern ESP32 environment, integrating custom LEDC motor drivers, live parameter manipulation, and intelligent recovery algorithms.

---

## 🔥 Features & Novelty

1. **Live Bluetooth PID Tuning**: Instead of repeatedly recompiling to tweak variables, tuning changes can be injected live over Bluetooth Serial (`LineFollowerBT`), dramatically speeding up the calibration phase.
2. **Weighted "Smart" Error Algorithms**: Leverages an array of 5 digital IR sensors with calculated positional weights (e.g., `-54, -27, 0, 27, 54`), generating continuous approximations of the line position despite discrete inputs.
3. **Line Memory Recovery (Last Known State)**: If the robot is actively bumped or careens off-course, the system captures the `lastActiveError`. The robot will auto-spin in the recovery direction until the line is re-established.
4. **PWM Optimization (20kHz)**: Upgraded entirely to the ESP32 `ledcWrite` functionality running at 20,000 Hz, removing audible motor whine and allowing incredibly granular N20 motor torque configurations.

## 🛠 Project Structure Overview
*Refer to the individual `README.md` files inside each directory for granular details.*

- `/src`: **Active Firmware.** Contains `main.cpp`, the ESP32 PID line follower. 
- `/include`: Holds hardware pin maps and component pin mappings (`robot_pins.h`).
- `/lib`: Third-party dependencies (FastPID, Arduino-PID-Library) maintained locally to avoid version desync.
- `/docs`: Auxiliary documentation, including the rigorous **PID Tuning Guide** (`pid_tuning_guide.md`).
- `/archive`: Organized graveyards of older architecture implementations (ESP8266 legacy code, auto-tune prototypes, hardware diagnostic programs).

## 🚀 Getting Started

### Hardware
*   **Controller:** ESP32 Dev Board
*   **Motor Driver:** L298N 
*   **Sensors:** 5x Digital IR Sensor Array
*   **Actuators:** 2x N20 Encoder Motors 

### Software Execution
The codebase utilizes **PlatformIO**. 
1. Build environment relies on `esp32dev`, running the Arduino core framework.
2. Ensure you are connected to `COM10` matching the config in `platformio.ini`.
3. Simply execute **PlatformIO: Upload** to flash.

## 🚩 Issues Solved During Development

- **SPI Flash Collision:** Initial builds (on ESP8266 legacy code) attempted assigning L298N pins to D0-D4 ranges crashing internal Flash modules. Solved by carefully generating `robot_pins.h` customized for ESP32.
- **Audible Motor Whine & Current Spikes:** Standard `analogWrite` created awful acoustic harmonics. Refactored entirely to ESP32's `LEDC` hardware timer channels (20 kHz base freq).
- **Integral Windup:** Standard PID configs made the robot swing aggressively near tight turns as error accumulated. Discovered PD control (dropping Ki directly to 0) operates much more stably for this mechanical footprint.

---

## 📜 License

This project is open-source and available under the [MIT License](LICENSE). Feel free to clone, fork, and use the codebase for your own robotic projects!