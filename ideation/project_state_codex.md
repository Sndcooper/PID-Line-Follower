# linefollower2 Project State

Last updated: 2026-05-17

This document summarizes the current state of every meaningful file under
`linefollower2`. Generated build output and Git internals are included as
grouped folders so the tree stays useful instead of becoming a list of object
files and hashes.

## Current State

The active project is now an ESP32 PlatformIO project, not the older ESP8266
NodeMCU setup described by the current `README.md`.

The compiled firmware is `src/main.cpp`. It is a five-sensor ESP32 line follower
with Bluetooth live tuning. It reads digital IR sensors, calculates a weighted
line error, applies a simple PID-style steering correction, and drives two motors
through ESP32 LEDC PWM channels. Encoder pins exist in `include/robot_pins.h`,
but the active firmware does not currently use encoder feedback.

Build verification:

```text
Command: platformio run
Environment: esp32dev
Result: SUCCESS
RAM:   39,932 / 327,680 bytes, 12.2%
Flash: 1,104,489 / 1,310,720 bytes, 84.3%
Dependency graph: BluetoothSerial @ 2.0.0
```

Important build/config notes:

- `platformio.ini` uses `espressif32`, `board = esp32dev`, Arduino framework.
- Upload and monitor are configured for `COM10`.
- Local `lib/Arduino-PID-Library` and `lib/FastPID` are ignored in the active
  build with `lib_ignore = Arduino-PID-Library, FastPID`.
- The active firmware only needs built-in ESP32 Arduino support plus
  `BluetoothSerial`.
- `.pio/` contains current ESP32 build output plus older ESP8266 dependency
  folders left from previous configurations.

## Hardware Pin Map

These come from `include/robot_pins.h` and match `test/connections.json`.

| Area | Name | GPIO | Current active use |
|---|---:|---:|---|
| Left motor PWM | `motor::ENA` | 21 | Yes, LEDC channel 0 |
| Right motor PWM | `motor::ENB` | 19 | Yes, LEDC channel 1 |
| Left motor dir | `motor::IN1` | 32 | Yes |
| Left motor dir | `motor::IN2` | 33 | Yes |
| Right motor dir | `motor::IN3` | 25 | Yes |
| Right motor dir | `motor::IN4` | 26 | Yes |
| IR left-most | `ir::LEFT_MOST` | 23 | Yes |
| IR left-middle | `ir::LEFT_MIDDLE` | 22 | Yes |
| IR middle | `ir::MIDDLE` | 17 | Yes |
| IR right-middle | `ir::RIGHT_MIDDLE` | 16 | Yes |
| IR right-most | `ir::RIGHT_MOST` | 13 | Yes |
| Left encoder C1 | `encoder::L_C1` | 14 | Defined, not active |
| Left encoder C2 | `encoder::L_C2` | 27 | Defined, not active |
| Right encoder C1 | `encoder::R_C1` | 18 | Defined, not active |
| Right encoder C2 | `encoder::R_C2` | 5 | Defined, not active |

## Project Tree And Roles

```text
linefollower2/
|-- .git/                         Git metadata for this repo, 109 files.
|-- .gitignore                    Ignores `.pio` and generated VSCode C/C++ files.
|-- .pio/                         Generated PlatformIO state, 230 files.
|   |-- build/project.checksum     PlatformIO checksum.
|   |-- build/esp32dev/            Current ESP32 build output.
|   |   |-- firmware.bin           Flashable firmware image from the successful build.
|   |   |-- firmware.elf           Linked ELF used for size/debug.
|   |   |-- firmware.map           Linker map.
|   |   |-- bootloader.bin         ESP32 bootloader artifact.
|   |   |-- partitions.bin         ESP32 partition table artifact.
|   |   |-- src/main.cpp.o/.d      Compiled active source and dependency file.
|   |   |-- libec5/BluetoothSerial Generated BluetoothSerial objects/archive.
|   |   `-- FrameworkArduino/*     Compiled Arduino core objects/archive.
|   |-- libdeps/nodemcuv2/         Old/generated ESP8266 deps: ESPAsyncTCP, FastPID,
|   |                              I2Cdevlib-Core, PID.
|   `-- libdeps/nodemcuv2_ota/     Duplicate old/generated ESP8266 OTA deps.
|-- .vscode/
|   |-- c_cpp_properties.json      Auto-generated, currently stale ESP8266/nodemcuv2 paths.
|   |-- extensions.json            Recommends PlatformIO IDE.
|   |-- launch.json                Auto-generated debug config, stale nodemcuv2 firmware path.
|   `-- settings.json              PowerShell and PlatformIO path settings.
|-- ideation/
|   `-- project_state.md           This summary.
|-- include/
|   |-- README                     Default PlatformIO explanation of header folders.
|   `-- robot_pins.h               Central ESP32 GPIO definitions.
|-- lib/
|   |-- Arduino-PID-Library/       Local floating-point PID_v1 copy, currently ignored.
|   |   |-- .git/                  Nested library Git metadata, modified state.
|   |   |-- PID_v1.cpp             Brett Beauregard PID implementation.
|   |   |-- PID_v1.h               PID class API and constants.
|   |   `-- examples/              PID example sketches.
|   `-- FastPID/                   Local fixed-point FastPID copy, currently ignored.
|       |-- .git/                  Nested library Git metadata, modified state.
|       |-- src/FastPID.cpp        Fixed-point PID implementation.
|       |-- src/FastPID.h          FastPID class API.
|       |-- examples/              Sous-vide and voltage regulator examples.
|       `-- test/                  Python/C++ comparison harness and notebook.
|-- src/
|   `-- main.cpp                   ACTIVE firmware: ESP32 Bluetooth-tuned line follower.
|-- test/
|   |-- 1.cpp                      Empty placeholder.
|   |-- autotune.cpp               ESP32 WiFi/WebSocket dual motor PID auto-tuner.
|   |-- connections.json           Structured pin map reference.
|   |-- connections.txt            Human-readable pin map note.
|   |-- main_arduino_pid.cpp       ESP8266 OTA motor speed PID with Arduino-PID-Library.
|   |-- main_encoder_diag_saved.cpp ESP32 encoder and motor wiring diagnostic sketch.
|   |-- main_fast_pid.cpp          ESP8266 OTA motor speed PID with FastPID.
|   |-- main_line_pid.cpp          ESP32 PD line steering plus encoder PID and 90-degree turns.
|   |-- main_pid.cpp               Exact duplicate of `main_fast_pid.cpp`.
|   |-- main_uno.cpp               Original Arduino Uno seven-sensor line follower.
|   |-- platformio_backup.ini      Older config for web tuner/async dependencies.
|   `-- wheels testing/forward.cpp Minimal ESP32 forward-motion motor test.
|-- main_backup.cpp                Larger root backup of the ESP32 web/serial PID tuner.
|-- platformio.exe                 Standalone PlatformIO executable copy.
|-- platformio.ini                 Active PlatformIO config.
`-- README.md                      Stale ESP8266-oriented project description.
```

## Active Firmware: `src/main.cpp`

Role: current compiled program.

Main behavior:

- Includes `robot_pins.h`, `Arduino.h`, and `BluetoothSerial.h`.
- Creates Bluetooth device `LineFollowerBT`.
- Uses LEDC channel 0 for left motor PWM and channel 1 for right motor PWM.
- Uses 5 kHz PWM, 8-bit resolution, and motor range `-255` to `255`.
- Reads five digital IR sensors and assumes `HIGH = line detected`.
- Calculates line position with weights:
  - `LEFT_MOST = -2000`
  - `LEFT_MIDDLE = -1000`
  - `MIDDLE = 0`
  - `RIGHT_MIDDLE = +1000`
  - `RIGHT_MOST = +2000`
- Averages active sensors to get the current line error.
- Stores `lastActiveError` so if all sensors lose the line, the robot turns
  back toward the last known side.
- Applies:

```text
pidValue = Kp * error + Ki * integral + Kd * (error - lastError)
leftSpeed = BASE_SPEED + pidValue
rightSpeed = BASE_SPEED - pidValue
```

Bluetooth tuning commands:

| Command example | Meaning |
|---|---|
| `P0.5` | Set `Kp` to `0.5` |
| `D1.2` | Set `Kd` to `1.2` |
| `I0.01` | Set `Ki` to `0.01` |
| `S150` | Set `BASE_SPEED` to `150` |

Small smart additions in this file:

- Centralized GPIO through `robot_pins.h`, avoiding magic pin numbers.
- ESP32 LEDC API instead of `analogWrite`.
- Negative motor speeds reverse the motor direction, giving active braking or
  pivot help on sharp corrections.
- No `delay()` in `loop()`, so the steering loop runs as quickly as it can.
- Bluetooth live tuning means you can adjust the robot without recompiling.

Current limitations:

- Encoders are not used, so wheel speed is open-loop.
- `integral` is not clamped; if `Ki` is enabled from Bluetooth, integral windup
  is possible.
- Sensor polarity is hardcoded as `HIGH = line`; active-low IR boards need a
  code change.
- No crossing/all-sensors-on special case.

## Big Code Files

### `main_backup.cpp`

Role: large root-level backup of a full ESP32 dual motor speed PID tuner.

What it contains:

- ESP32 WiFi station setup with hardcoded `ssid = "Al"` and
  `password = "Aluminium"`.
- Async web server and WebSocket endpoint at `/ws`.
- Embedded HTML dashboard with two motor panels, PID inputs, buttons, canvas
  graphing, WebSocket auto-reconnect, and auto-tune log display.
- Encoder interrupts for both motors using C1/C2 XOR direction logic.
- Two `PID_v1` controllers, one for each motor.
- Relay-style auto-tuning for left, right, or both motors.
- Serial Plotter output.
- Extra serial-command tuner:
  - `tune`, `tune left`, `tune right`
  - `sweep`
  - `start`, `stop`, `status`
  - `set <param> <val>`
- IMC step-test tuner that tries PWM values `50, 100, 150, 200, 250`, estimates
  plant gain/time constants, prints aggressive/moderate/conservative PID values,
  and applies moderate values.
- FreeRTOS `xTaskCreatePinnedToCore` for a PID loop on core 1 while the async
  server/loop stays on core 0.

Difference from `test/autotune.cpp`:

- `main_backup.cpp` is the more complete version.
- `test/autotune.cpp` is mostly the web/relay auto-tuner but lacks the extra
  serial IMC step-test/sweep command system.
- Diff shortstat from backup to `autotune.cpp`: `230` lines removed and `1`
  line added.

### `test/autotune.cpp`

Role: ESP32 WiFi/WebSocket PID auto-tuner archive.

What it does:

- Hosts a browser dashboard on the ESP32.
- Pushes live JSON telemetry over WebSocket.
- Tunes either motor by switching PWM between relay high and relay low values.
- Estimates `Ku` and `Tu`, then calculates PID values using:
  - `Kp = 0.6 * Ku`
  - `Ki = 1.2 * Ku / Tu`
  - `Kd = 0.075 * Ku * Tu`
- Applies new tunings to the two `PID_v1` objects.

Smart additions:

- Rolling 80-line tune log.
- Live browser graph.
- Uses FreeRTOS task split to keep motor control responsive.
- Can tune left, right, or both motors.

Current compile requirements if reactivated:

- Remove `Arduino-PID-Library` from `lib_ignore`.
- Add/restore async web dependencies in `platformio.ini`.

### `test/main_line_pid.cpp`

Role: most complete line-following control idea.

What it adds compared with active `src/main.cpp`:

- Outer PD loop uses IR line error measured in millimeters.
- Inner PID loops use encoder ticks to control each motor speed.
- Sensor geometry is explicitly modeled as `{-54, -27, 0, 27, 54}` mm.
- Includes 90-degree pivot detection:
  - middle + left pair active means left pivot
  - middle + right pair active means right pivot
- `pivot90()` disables PID, counts encoder pulses, pivots, stops, then
  re-enables PID.
- Runs at a fixed 20 ms interval, about 50 Hz.

Why it matters:

This is the best reference if the next step is adding encoder feedback and
controlled turns to the active Bluetooth line follower.

### `test/main_encoder_diag_saved.cpp`

Role: ESP32 motor/encoder bring-up diagnostic.

Serial commands:

| Command | Action |
|---|---|
| `L` | Left motor forward at 50 percent PWM for 2 seconds |
| `R` | Right motor forward at 50 percent PWM for 2 seconds |
| `LR` | Left motor reverse |
| `RR` | Right motor reverse |
| `H` | Left motor forward at 80 percent PWM |
| `HR` | Right motor forward at 80 percent PWM |
| `S` | Stop motors |
| `P` | Print current encoder counts |
| `Z` | Zero encoder counts |
| `A` | Auto-test all four motor/direction cases |

Smart additions:

- Prints per-100 ms encoder deltas.
- Detects if the wrong encoder moved.
- Detects if both encoders moved.
- Reports direction inversion.

This is the safest file to use before enabling encoder-based PID in the main
robot behavior.

## Test And Archive File Details

| File | Role | Important difference |
|---|---|---|
| `test/1.cpp` | Empty placeholder. | No code. Can be deleted unless being kept as a marker. |
| `test/connections.json` | Machine-readable pin map. | Mirrors `robot_pins.h`, useful for docs/tools. |
| `test/connections.txt` | Human-readable wiring note. | Same hardware map in quick notes form. |
| `test/main_arduino_pid.cpp` | ESP8266 OTA motor speed controller using `PID_v1`. | Uses floating-point PID and ESP8266 `analogWrite`; has warnings about flash pins. |
| `test/main_fast_pid.cpp` | ESP8266 OTA motor speed controller using `FastPID`. | Uses fixed-point `FastPID.step()`, configured at 10 Hz with signed 11-bit output. |
| `test/main_pid.cpp` | Duplicate of `main_fast_pid.cpp`. | SHA-256 hash matches `main_fast_pid.cpp`; no behavior difference. |
| `test/main_line_pid.cpp` | ESP32 PD line + encoder PID + 90-degree turns. | Best next-feature reference for active firmware. |
| `test/main_uno.cpp` | Original Arduino Uno line follower. | Seven sensors, L293D pins, hardcoded PID, anti-windup clamp, no ESP32 APIs. |
| `test/platformio_backup.ini` | Older PlatformIO config. | Keeps async web deps active and upload speed `921600`; current config comments deps and ignores local PID libs. |
| `test/wheels testing/forward.cpp` | Minimal ESP32 forward drive test. | Same motor pin style as active code, but no sensors/PID/Bluetooth. |

## Source Variant Differences

### `src/main.cpp` vs `test/wheels testing/forward.cpp`

`forward.cpp` is the simplest motor smoke test. It sets up the same ESP32 LEDC
style and drives both motors at `BASE_SPEED = 150`. `src/main.cpp` builds on that
by adding IR sensors, PID steering, line-loss recovery, Bluetooth tuning, and
negative-speed direction flipping.

Diff shortstat: `src/main.cpp` has about 118 extra lines over `forward.cpp`.

### `src/main.cpp` vs `test/main_line_pid.cpp`

Both are ESP32 line follower sketches with `robot_pins.h`.

`src/main.cpp`:

- Simpler.
- Bluetooth tunable.
- Uses raw PWM as motor output.
- No encoders.
- Free-running loop.

`test/main_line_pid.cpp`:

- More advanced.
- No Bluetooth tuning.
- Uses encoder PID to hit motor speed setpoints.
- Adds 90-degree pivot logic.
- Fixed 20 ms control interval.

### `test/main_arduino_pid.cpp` vs `test/main_fast_pid.cpp`

Both target ESP8266/NodeMCU, WiFi, OTA, and encoder speed control.

`main_arduino_pid.cpp`:

- Uses `PID_v1.h`.
- PID variables are `double`.
- Calls `PID.Compute()`.
- Sets sample time to 100 ms.

`main_fast_pid.cpp`:

- Uses `FastPID.h`.
- PID variables are `int`.
- Calls `FastPID.step(setpoint, feedback)`.
- Uses `Hz = 10`, signed 11-bit output.

Both contain ESP8266 crash warnings because `IN1` to `IN4` are assigned to
flash pins `GPIO 8, 11, 7, 6`.

### `test/main_fast_pid.cpp` vs `test/main_pid.cpp`

These files are exact duplicates by SHA-256. There is no code or behavior
difference.

### `main_backup.cpp` vs `test/autotune.cpp`

Both are ESP32 web PID tuner versions. `main_backup.cpp` includes extra serial
auto-tune and sweep commands that `test/autotune.cpp` does not have.

### `platformio.ini` vs `test/platformio_backup.ini`

Current `platformio.ini`:

- `upload_speed = 943200`
- Async web dependencies are commented out.
- Local `Arduino-PID-Library` and `FastPID` are ignored.
- Matches active Bluetooth firmware.

Backup `test/platformio_backup.ini`:

- `upload_speed = 921600`
- Includes:
  - `me-no-dev/AsyncTCP@^1.1.1`
  - `https://github.com/me-no-dev/ESPAsyncWebServer.git`
- Better matched to `autotune.cpp` / `main_backup.cpp`.

## Library Files

### `lib/Arduino-PID-Library`

Local copy of Brett Beauregard's Arduino PID library, currently ignored by the
active build.

Files:

- `PID_v1.h`: Defines the `PID` API, modes (`AUTOMATIC`, `MANUAL`), controller
  direction (`DIRECT`, `REVERSE`), and proportional modes (`P_ON_M`, `P_ON_E`).
- `PID_v1.cpp`: Implements compute timing, output clamping, sample time scaling,
  tuning updates, bumpless manual-to-auto initialization, and getters.
- `examples/PID_Basic/PID_Basic.ino`: Analog input to PWM output basic PID.
- `examples/PID_AdaptiveTunings/PID_AdaptiveTunings.ino`: Switches between
  aggressive and conservative gains based on distance from setpoint.
- `examples/PID_PonM/PID_PonM.ino`: Demonstrates proportional-on-measurement.
- `examples/PID_RelayOutput/PID_RelayOutput.ino`: Converts PID output into a
  relay time window.
- `.git/`: Nested Git metadata. Inner status shows deleted metadata/docs files:
  `README.txt`, `keywords.txt`, `library.json`, and `library.properties`.

### `lib/FastPID`

Local copy of FastPID, currently ignored by the active build.

Core files:

- `src/FastPID.h`: Class API for fixed-point PID, output configuration, output
  range, coefficient setup, `clear()`, and `step()`.
- `src/FastPID.cpp`: Converts float gains into fixed-point parameters, clamps
  integral/derivative/output, and returns a signed or unsigned integer output.

Examples:

- `examples/SousVide/SousVide.ino`: Shows windup avoidance for a slow heating
  system by bypassing PID until near setpoint.
- `examples/VoltageRegulator/VoltageRegulator.ino`: Example nonlinear voltage
  regulator demo.
- `examples/VoltageRegulator/VoltageRegulator.png`: Circuit image for the voltage
  regulator example.

Test harness:

- `test/fastpid_builder.py`: Builds a Python extension for FastPID.
- `test/fastpid_wrapper.cpp`: Python C API wrapper around `FastPID`.
- `test/arduinopid_builder.py`: Builds comparison wrapper for Arduino PID.
- `test/arduinopid_wrapper.cpp`: Python wrapper around `PID_v1`.
- `test/autopid_builder.py`: Builds comparison wrapper for AutoPID.
- `test/autopid_wrapper.cpp`: Python wrapper around AutoPID.
- `test/makefile`: Builds all wrappers and runs comparison tests.
- `test/pidtest.ipynb`: Notebook comparing FastPID, ArduinoPID, AutoPID, and a
  Python reference PID. Includes plots and notes about parameter ranges.
- `test/refpid.py`: Small Python reference PID implementation.
- `test/emulation/Arduino.h`: Minimal Arduino compatibility shim for host-side
  tests.
- `.git/`: Nested Git metadata. Inner status shows deleted metadata/docs files:
  `.gitignore`, `.gitmodules`, `LICENSE.txt`, `README.md`, `keywords.txt`,
  `library.properties`, and `test/.gitignore`.

## Config And Documentation Files

### `README.md`

Current status: stale.

It describes a NodeMCU/ESP8266 project and says `src/main_arduino_pid.cpp` is
active. That is no longer true. The active file is `src/main.cpp`, the board is
ESP32, and the active behavior is Bluetooth-tuned IR line following.

Useful content still inside:

- Explains the older ESP8266 Arduino PID and FastPID variants.
- Preserves critical warnings about ESP8266 flash pins and D0 interrupt limits.

Problems:

- Mentions files that are not in `src/`.
- Uses old ESP8266 context.
- Contains mojibake/encoding artifacts from emoji/special symbols.

### `.vscode/*`

`settings.json` is useful because it points VSCode/PlatformIO at the user's
PlatformIO Python environment.

`c_cpp_properties.json` and `launch.json` are auto-generated and stale:

- They reference `nodemcuv2`.
- They include ESP8266 framework/toolchain paths.
- They point debug at `.pio/build/nodemcuv2/firmware.elf`.

Current build is `esp32dev`, so these can be regenerated by PlatformIO.

### `.gitignore`

Currently ignores:

- `.pio`
- generated VSCode browse database
- generated VSCode C/C++ properties and launch files
- VSCode IPCH cache

Note: `.vscode/c_cpp_properties.json` and `.vscode/launch.json` are already in
the working tree even though `.gitignore` now ignores them.

### `platformio.exe`

A standalone executable copy in the project root. It is not needed by source
code. It may be a convenience copy, but normally PlatformIO lives in the user
environment rather than inside each repo.

## Generated And Metadata State

Top-level inventory after the build check:

| Area | Files | Meaning |
|---|---:|---|
| `.pio` | 230 | Generated PlatformIO build/dependency output. |
| `.git` | 109 | Repo metadata. |
| `.vscode` | 4 | Editor config, partly generated/stale. |
| `include` | 2 | Header docs and shared pin map. |
| `lib` | 77 | Local vendor library copies plus nested Git metadata. |
| `src` | 1 | Active compiled firmware. |
| `test` | 12 | Archive sketches, diagnostics, wiring notes, backup config. |
| `ideation` | 1 | This summary document. |

Git working-tree note:

- Parent `git status --short` reports modified nested library folders:
  - `lib/Arduino-PID-Library`
  - `lib/FastPID`
- `ideation/` is untracked after creating this document.
- The nested library statuses are mostly deleted metadata/readme/library files,
  not changes to the active firmware.

## Small Smart Additions Worth Keeping

- `robot_pins.h` is the best single source of truth for hardware wiring.
- `connections.json` is useful if you later generate docs, diagrams, or checks.
- `src/main.cpp` Bluetooth tuning makes track tuning much faster.
- `lastActiveError` in `src/main.cpp` gives a simple recovery behavior when the
  line is lost.
- Negative PWM handling gives pivot/braking behavior without extra functions.
- `test/main_encoder_diag_saved.cpp` has practical diagnostics for swapped or
  inverted encoder wiring.
- `test/main_line_pid.cpp` already sketches the future architecture: outer line
  steering plus inner motor speed PID.
- `main_backup.cpp` contains a strong web/serial tuner that can be reused when
  encoder PID returns.

## Main Cleanup Opportunities

1. Update `README.md` to describe ESP32, `src/main.cpp`, Bluetooth tuning, and
   the current pin map.
2. Decide whether `main_backup.cpp` belongs in `test/` or `ideation/` instead of
   project root.
3. Delete or rename `test/main_pid.cpp`, because it duplicates
   `test/main_fast_pid.cpp`.
4. Regenerate `.vscode/c_cpp_properties.json` and `.vscode/launch.json` for
   `esp32dev`.
5. If reactivating encoder PID/web tuner sketches, update `platformio.ini`:
   remove relevant `lib_ignore` entries and restore async web dependencies.
6. Consider adding integral clamping to `src/main.cpp` before using nonzero `Ki`.
7. Consider adding a `LINE_IS_HIGH` or `LINE_IS_LOW` option like the Uno sketch.
8. Avoid committing `.pio/` artifacts and consider whether `platformio.exe`
   should live outside the repo.
