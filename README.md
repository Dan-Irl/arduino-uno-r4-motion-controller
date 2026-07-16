# Arduino UNO R4 Motion Controller

Tiny motion controller for a lead-screw axis driven by an A4988 stepper driver on an Arduino UNO R4 WiFi, built with PlatformIO.

[![UNO R4 + A4988 wiring and FUYU Motion FSK30 linear axis Video](thumbnail.webp)](https://www.youtube.com/shorts/_Fbq3zK7v60)

## Project Setup

### 1) Hardware

- Arduino UNO R4 WiFi
- A4988 stepper driver
- FUYU FSK30 Linear guide + Stepper motor
- Limit switch (NO to GND, input uses pull-up)
- 24V Meanwell Power supply

Pin mapping used in code:

- `STEP` -> `D6`
- `DIR` -> `D5`
- `ENABLE` -> `D4` (active LOW)
- `LIMIT` -> `D13` (INPUT_PULLUP, active LOW)

### 2) Firmware Build + Upload (PlatformIO)

1. Open this folder in VS Code with PlatformIO installed.
2. Select environment `uno_r4_wifi`.
3. Build and upload.
4. Open Serial Monitor.

Current serial settings are configured in `platformio.ini`:

- `monitor_speed = 115200`
- `monitor_eol = LF`
- `monitor_echo = yes`

### 3) First Run

On boot, the controller:

1. Initializes motor and IO.
2. Prints startup info.
3. Runs homing.
4. Shows command help and prompt (`> `).

If homing goes in the wrong direction, flip `HOME_DIR_LEVEL` in `src/main.cpp`.

## Motion Controller Functionality

- Trapezoidal speed profile for moves (accel + cruise + decel)
- Soft travel limits after homing (`0` to `STROKE_MM`)
- Homing sequence with fast seek, backoff, and slow re-touch
- Limit switch stop protection when moving toward home
- Serial command interface

Available commands:

- `home` -> run homing cycle
- `jog <mm>` -> relative move in mm
- `move_steps <n>` -> relative move in microsteps
- `status` -> print current state
- `cycle <n>` -> cycle between 0 and max stroke, `n` times
- `help` -> show command help