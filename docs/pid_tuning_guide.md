# Line Follower Tuning Guide & Ranges

This document acts as a central repository for all PID constants, base speeds, and experimental tuning variations tested on the ESP32 array.

## Core Tuning Variables

1. **Kp (Proportional Gain):** Determines how strongly the robot reacts to an error.
   - *If too low:* Robot is sluggish and will lose sharp corners.
   - *If too high:* Robot shakes violently back and forth.
   - **Tested Range:** 1.0 - 5.0
   - **Current Best:** 1.525

2. **Kd (Derivative Gain):** Dampens the wobbling effect caused by Kp.
   - *If too low:* The robot oscillates and overshoots the line.
   - *If too high:* The robot twitches rapidly and acts robotically jittery on straights.
   - **Tested Range:** 0.5 - 5.0
   - **Current Best:** 3.2

3. **Ki (Integral Gain):** Corrects steady-state errors (bias over time).
   - *Note:* Usually kept at `0.0` for line followers because past errors are not relevant once the line is re-acquired. 
   - **Tested Range:** 0.0 - 0.1
   - **Current Best:** 0.0

4. **BASE_SPEED:** The average PWM straight-line speed.
   - **Tested Range:** 150 - 255
   - **Current Best:** 250 (Full speed)

---

## Live Bluetooth Tuning Commands

Using the `LineFollowerBT` protocol at **943200 baud**, the robot accepts the following formatted strings for live adjustment without recompiling:

- `P<value>` (e.g., `P1.5`) -> Updates **Kp**
- `D<value>` (e.g., `D3.2`) -> Updates **Kd**
- `I<value>` (e.g., `I0.01`) -> Updates **Ki**
- `S<value>` (e.g., `S200`) -> Updates **BASE_SPEED**

## Historical Verified Configurations

| Date / Iteration | Kp | Ki | Kd | Base Speed | Notes |
|:---|:---|:---|:---|:---|:---|
| Initial ESP8266 | 2.0 | 5.0 | 1.0 | 150 | Heavy oscillation. |
| Auto-tune phase | 1.2 | 0.8 | 0.05| 150 | High precision, low max velocity. |
| ESP32 Port (May 2026) | 1.525 | 0.0 | 3.2 | 250 | Fast! Minor oscillations, recovers well, line-memory included. |
