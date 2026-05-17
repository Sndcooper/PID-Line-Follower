# 🤖 linefollower2 — Project State & File Reference
> Last updated: May 2026  
> **Current target board: ESP32 (esp32dev)**

---

## 📌 Current Project State

The project has **migrated from ESP8266 (NodeMCU) → ESP32** and is now running a **PD/PID line follower** with Bluetooth tuning on an ESP32 dev board. The hardware is an L298N motor driver with 2 N20 encoder motors and 5 digital IR sensors.

**Active firmware (`src/main.cpp`):**  
A fully working PID line follower for ESP32. Uses `ledcWrite` (ESP32 LEDC API) for PWM, reads 5 IR sensors with weighted-average position, and supports **live PID tuning over Bluetooth** from your phone.

**What's working:**
- ✅ ESP32 LEDC-based PWM motor control
- ✅ PID line steering (Kp/Ki/Kd tunable via Bluetooth)
- ✅ 5 IR sensor weighted-average position error
- ✅ "Line lost" memory — robot spins back towards last known line side
- ✅ Bluetooth Serial (`LineFollowerBT`) for live tuning

**What's in test/archive (not currently compiled):**
- Full dual-PID motor speed control with encoders
- Web-based PID auto-tuner with live graph (WebSocket)
- OTA upload (WiFi) versions
- Arduino Uno version (7 sensors, L293D)
- Encoder diagnostic tool
- Motor forward test

---

## 🗂️ Directory Tree & File Descriptions

```
linefollower2/
│
├── platformio.ini              ← Build config (ESP32, COM10, 943200 baud)
├── README.md                   ← Outdated — describes old ESP8266 setup
├── main_backup.cpp             ← Large (~32KB) root-level backup dump
├── .gitignore
│
├── src/                        ← 🔴 ACTIVE CODE (compiled & uploaded)
│   └── main.cpp                ← Current firmware: ESP32 PID line follower
│
├── include/                    ← Shared header files
│   ├── robot_pins.h            ← All GPIO pin definitions (namespaced)
│   └── README                  ← Describes include/ purpose
│
├── lib/                        ← Local library copies (both currently IGNORED in build)
│   ├── Arduino-PID-Library/    ← Brett Beauregard's PID_v1 (floating-point)
│   │   ├── PID_v1.cpp
│   │   └── PID_v1.h
│   └── FastPID/                ← FastPID (integer-math PID, faster on MCUs)
│
├── test/                       ← 🟡 Backup/experimental versions (NOT compiled)
│   ├── connections.json        ← Machine-readable pin map reference
│   ├── connections.txt         ← Human-readable pin map reference
│   ├── 1.cpp                   ← Empty / placeholder
│   ├── main_arduino_pid.cpp    ← ESP8266 + OTA + Arduino PID library (encoder speed)
│   ├── main_fast_pid.cpp       ← ESP8266 + OTA + FastPID library (encoder speed)
│   ├── main_pid.cpp            ← Identical to main_fast_pid.cpp (duplicate)
│   ├── main_line_pid.cpp       ← Advanced: PD(IR) + PID(encoders) + 90° turn logic
│   ├── main_encoder_diag_saved.cpp ← Encoder diagnostic/debug tool for ESP32
│   ├── main_uno.cpp            ← Arduino Uno version (7 sensors, L293D driver)
│   ├── autotune.cpp            ← Full web-based PID auto-tuner (WiFi + WebSocket)
│   ├── platformio_backup.ini   ← Backup of old ESP8266 platformio.ini
│   └── wheels testing/
│       └── forward.cpp         ← Minimal "just move forward" test for ESP32
│
└── ideation/                   ← 📋 This folder (docs, notes, planning)
    └── project_state.md        ← This file
```

---

## 📄 File Deep-Dives

---

### `platformio.ini` — Build Configuration
| Key | Value |
|-----|-------|
| Default env | `esp32dev` |
| Platform | `espressif32` |
| Board | `esp32dev` |
| Upload port | `COM10` |
| Upload speed | `943200` baud (fast) |
| Monitor | `COM10` @ 115200 |
| lib_ignore | `Arduino-PID-Library`, `FastPID` (local copies ignored, using platformio registry) |

> **Note:** The `lib_deps` are commented out — no external libs are currently declared. `main.cpp` only uses built-in ESP32 Arduino libs (`ESP32 BT`, `Arduino.h`).

---

### `include/robot_pins.h` — Pin Definitions (ESP32)
All pins defined as `constexpr` inside a `namespace robot_pins {}` — clean, type-safe, no magic numbers anywhere in code.

```
motor::ENA  = GPIO21    (PWM left)
motor::ENB  = GPIO19    (PWM right)
motor::IN1  = GPIO32    (left dir)
motor::IN2  = GPIO33    (left dir)
motor::IN3  = GPIO25    (right dir)
motor::IN4  = GPIO26    (right dir)

ir::LEFT_MOST   = GPIO23
ir::LEFT_MIDDLE = GPIO22
ir::MIDDLE      = GPIO17
ir::RIGHT_MIDDLE= GPIO16
ir::RIGHT_MOST  = GPIO13
ir::ALL[5]      = array of all 5 above

encoder::L_C1 = GPIO14
encoder::L_C2 = GPIO27
encoder::R_C1 = GPIO18
encoder::R_C2 = GPIO5
```

> Encoder pins are defined but **not used** in the current `main.cpp` (PID steering is IR-only, no encoder feedback yet).

---

### `src/main.cpp` — 🔴 ACTIVE: ESP32 PID Line Follower
**179 lines | ESP32 | Bluetooth tunable | No encoder feedback**

**How it works:**
1. **5 IR sensors** are read each loop — each active sensor contributes a weighted position (`-2000` to `+2000`)
2. **Weighted average** gives a single `error` value (0 = centered, negative = line left, positive = line right)
3. **PD calculation:** `pidValue = Kp*error + Kd*(error - lastError)` — Ki is set to 0 by default (fast followers don't need integral)
4. **Motor mix:** `leftSpeed = BASE_SPEED + pidValue`, `rightSpeed = BASE_SPEED - pidValue`
5. **Active braking:** If a motor speed goes negative, direction pins are flipped (reverses that wheel for sharp turns)
6. **Line lost recovery:** `lastActiveError` stores the last valid position — if all sensors go dark, it uses that to spin the right direction

**Bluetooth tuning** (connect to `LineFollowerBT` from phone):
| Command | Effect |
|---------|--------|
| `P0.5` | Set Kp = 0.5 |
| `D1.2` | Set Kd = 1.2 |
| `I0.01` | Set Ki = 0.01 |
| `S150` | Set BASE_SPEED = 150 |

**Smart bits:**
- Uses ESP32 `ledcSetup/ledcAttachPin/ledcWrite` (NOT `analogWrite` — that's ESP8266/Uno only)
- Active braking on negative PWM values (wheels actually push back, not just coast)
- No `delay()` in loop — runs as fast as possible for tightest PID response

---

### `test/main_line_pid.cpp` — Advanced: PD(IR) + PID(Encoders) + 90° Turns
**250 lines | ESP32 | Most feature-complete version | NOT active**

This is the most sophisticated version. It has **two nested control loops:**

1. **Outer loop — PD on IR sensors** → calculates how much to turn based on line position (in mm, real physical units using `SENSOR_POS[] = {-54,-27,0,27,54}` for 27mm sensor spacing)
2. **Inner loop — PID on encoder ticks** → two separate `PID` objects (left + right from Arduino-PID-Library) control actual wheel RPM

**Extra features vs main.cpp:**
- 90° pivot turn detection: if center + left-2 sensors all active → `pivot90(-1)`, if center + right-2 → `pivot90(1)`
- `pivot90()` uses encoder pulse counting (`PULSES_90_DEG = 178`, ≈ PPR/4) for precise angle — stops when pulses reach target
- Motor speed expressed in physical units (ticks/interval), not raw PWM
- 50 Hz control loop (20ms interval) instead of free-running
- Debug print every 500ms: IR bits, line error in mm, turn correction, setpoint vs output

---

### `test/autotune.cpp` — Web-Based PID Auto-Tuner
**569 lines | ESP32 | WiFi + WebSocket + Live UI | NOT active**

A **full embedded web app** that auto-tunes PID constants using Ziegler-Nichols relay method.

**How it works:**
1. ESP32 connects to WiFi (`Al` / `Aluminium`) and hosts an HTTP server + WebSocket on port 80
2. A dark-mode HTML dashboard is served to your browser — live speed charts (canvas), Kp/Ki/Kd inputs, Start/Stop/AutoTune buttons
3. Control loop runs on **FreeRTOS Core 1** (`xTaskCreatePinnedToCore`), WiFi/WebSocket on Core 0 — true parallel operation
4. **Relay auto-tune** implements Ziegler-Nichols:
   - Rapidly switches PWM between `relHi=190` and `relLo=40` around the setpoint
   - Measures oscillation amplitude and half-period over 12 switches
   - Calculates `Ku` (ultimate gain) and `Tu` (oscillation period)
   - Applies: `Kp=0.6·Ku`, `Ki=1.2·Ku/Tu`, `Kd=0.075·Ku·Tu`
   - Can tune left, right, or both motors simultaneously
5. Results instantly applied to running PID and reflected in browser

**Smart bits:**
- WebSocket auto-reconnects if connection drops
- Rolling 80-line log buffer (old entries purged)
- Encoder ISR uses XOR method: `lEncCnt += (C1^C2) ? 1 : -1` for direction on any edge
- FreeRTOS `vTaskDelay(1)` in control loop to properly yield, not `delay()`

---

### `test/main_encoder_diag_saved.cpp` — Encoder Diagnostic Tool
**249 lines | ESP32 | Interactive CLI | NOT active**

A serial-command driven test tool for verifying encoder wiring at hardware bringup.

| Cmd | Action |
|-----|--------|
| `L` | Left motor forward 50% for 2s |
| `R` | Right motor forward 50% for 2s |
| `LR` | Left motor reverse 50% |
| `RR` | Right motor reverse 50% |
| `H` / `HR` | Same at 80% PWM |
| `S` | Stop |
| `P` | Print encoder counts |
| `Z` | Zero counters |
| `A` | Auto-test all 4 combos |

After each test, it prints whether the **correct encoder responded**, whether it's **swapped**, and if **direction is correct** (forward=positive count). Prints a tabular time-series every 100ms during each test.

---

### `test/main_arduino_pid.cpp` — ESP8266 + OTA + Arduino PID (Encoder Speed)
**160 lines | ESP8266 | WiFi OTA | Encoder-based speed PID | NOT active**

> ⚠️ **Crash bug documented in file:** `IN1-IN4` mapped to flash pins (SD1/CMD/SD0/CLK = GPIO 8/11/7/6). Will crash ESP8266 instantly.

Connects WiFi, enables ArduinoOTA, then runs PID at 100ms interval to hold encoder speed at 50 ticks/100ms. Uses floating-point `PID_v1.h`. Output range: -1023 to 1023 (ESP8266 `analogWrite` range).

---

### `test/main_fast_pid.cpp` and `test/main_pid.cpp` — **Identical Duplicates**
Both are the same ESP8266 + OTA + FastPID encoder speed controller.  
Only difference from `main_arduino_pid.cpp`:
- Uses `FastPID` (integer math) vs `PID_v1` (floating-point)
- Configured with Hz parameter instead of sample time
- PID step call: `leftPID.step(target, current)` vs `leftPID.Compute()`

---

### `test/main_uno.cpp` — Arduino Uno Version (Original)
**182 lines | Arduino Uno | 7 sensors | L293D | No WiFi | NOT active**

The original line follower before ESP32 migration.

| Feature | main.cpp (ESP32 active) | main_uno.cpp (Uno archive) |
|---------|------------------------|---------------------------|
| Sensors | 5 IR | **7 IR** (A0–A6) |
| Weights | -2000 to +2000 | **-3 to +3** |
| Motor driver | L298N (LEDC PWM) | **L293D (analogWrite)** |
| PWM API | `ledcWrite` | `analogWrite` |
| Tuning | Bluetooth live | Hardcoded constants |
| Integral anti-windup | ❌ | ✅ `clamp(-50, 50)` |
| Line lost recovery | Last-error memory | Returns ±4.0 hard |
| All-sensors-on detection | ❌ | ✅ returns 0 (crossing) |

---

### `test/wheels testing/forward.cpp` — Motor Forward Test
**69 lines | ESP32 | Uses robot_pins.h | NOT active**

Minimal smoke-test: both motors forward at `BASE_SPEED = 150` using ESP32 LEDC API. Verify motor wiring and direction before line following.

---

## ⚠️ Known Issues & Watch-Outs

| Issue | Status |
|-------|--------|
| Encoder pins in `robot_pins.h` unused in `main.cpp` | ℹ️ Planned for future |
| `main_arduino_pid.cpp`, `main_fast_pid.cpp`, `main_pid.cpp` use crash-inducing flash pins on ESP8266 | ⚠️ Documented — don't run on ESP8266 |
| `main_pid.cpp` is an exact duplicate of `main_fast_pid.cpp` | 🗑️ Can be deleted |
| `README.md` describes old ESP8266 setup | 📝 Needs update |
| `main_backup.cpp` sitting at project root (not in any folder) | 🧹 Cleanup needed |
| Ki = 0.0 in `main.cpp` (integral disabled) | ℹ️ Intentional for speed |
| `lib_deps` is commented out in `platformio.ini` | ⚠️ If `BluetoothSerial` fails to build, may need explicit dep |

---

## 🔮 Suggested Next Steps

1. **Test Bluetooth tuning** — Connect phone to `LineFollowerBT`, run on a track, tune Kp/Kd live
2. **Add encoder feedback** — Use `encoder::` pins from `robot_pins.h`, reference `main_encoder_diag_saved.cpp` for ISR setup, close the speed loop
3. **Upgrade to `main_line_pid.cpp`** — Swap into `src/` for 90° turn detection and physical mm-based IR error
4. **WiFi web tuner** — Swap in `autotune.cpp` to tune without reflashing (add `AsyncTCP` + `ESPAsyncWebServer` to `lib_deps`)
5. **Cleanup** — Delete `test/main_pid.cpp` (duplicate), move `main_backup.cpp` to `test/`, update `README.md`
