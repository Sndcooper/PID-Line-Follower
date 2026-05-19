# Active Source Firmware

This directory contains the files that are strictly active for the compiled device.

### `main.cpp`
The core logic for the ESP32 line follower. Features include:
- LEDC 20KHz Motor routines (`setLeftMotor` / `setRightMotor`)
- Serial payload handlers for Bluetooth variable injection
- The primary unblocked `loop()` iterating the weighting and PID equations

*If you are looking for older versions, test implementations, or the ESP8266 code, please look in the `/archive` folder at the root directory.*