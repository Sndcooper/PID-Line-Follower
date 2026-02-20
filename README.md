# Line Follower Project (NodeMCU / ESP8266)

This project contains multiple versions of a motor control program for a NodeMCU (ESP8266) based robot.

## File Explanations

### 1. `src/main_arduino_pid.cpp` (Active File)
This is the **currently active** program that will be compiled and uploaded to your NodeMCU.
*   **What it does:** 
    *   Connects to your WiFi network (`Al`) and enables Over-The-Air (OTA) programming.
    *   Reads the left and right motor encoders using hardware interrupts to determine the actual speed of the motors.
    *   Uses the standard **Arduino-PID-Library** (`PID_v1.h`) to calculate the necessary PWM signals to make the motors spin at a specific target speed.
    *   Includes a `setMotorSpeeds(leftTarget, rightTarget)` function to easily set the desired speed (in encoder ticks per 100ms).

### 2. `src/main_fast_pid.cpp.example` (Alternative Version)
This is an alternative version of the motor control program.
*   **What it does:** It performs the exact same functions as `main_arduino_pid.cpp` (WiFi, OTA, reading encoders, controlling motor speed), but it uses the **FastPID** library instead of the standard Arduino PID library. FastPID uses integer math instead of floating-point math, which can be faster on some microcontrollers.
*   **Why `.cpp.example`?** PlatformIO compiles all `.cpp` files in the `src` folder. If both files ended in `.cpp`, they would conflict because they both define a `setup()` and `loop()` function. The `.example` extension prevents this file from being compiled. 
*   **How to use it:** If you want to use the FastPID version instead, rename this file to `main_fast_pid.cpp` and rename the other file to `main_arduino_pid.cpp.example`.

### 3. `src/main_uno.cpp.bak` (Backup File)
This is a backup of your original code.
*   **What it does:** This was your original line follower code written for the Arduino Uno. It reads 7 IR sensors and uses a simple PID loop to steer the robot by adjusting the left and right motor speeds based on the line position.
*   **Why `.bak`?** The `.bak` extension stands for "backup". It prevents PlatformIO from compiling this file, ensuring it doesn't conflict with your new NodeMCU code, while keeping your original work safe.

## ⚠️ CRITICAL HARDWARE WARNINGS ⚠️

1.  **Flash Memory Pins (SD1, CMD, SD0, CLK):** The code currently defines `IN1`, `IN2`, `IN3`, `IN4` on pins `8`, `11`, `7`, `6`. On the ESP8266, these pins are physically wired to the internal SPI flash memory. **Using these pins as outputs will cause the NodeMCU to crash immediately.** You **must** reassign `IN1-IN4` to safe pins (e.g., `D4`, `D5`, `D6`, `RX`, `TX`) before running the code.
2.  **D0 Interrupts:** Pin `D0` (GPIO16) on the ESP8266 **does not support hardware interrupts**. The right encoder interrupt is attached to `D1` instead to ensure the encoder can be read properly.
