# Meshmerize line-maze solver — Pitlane firmware

Firmware for the Techfest IIT Bombay **Meshmerize** line-maze competition. It targets an
Arduino Nano (ATmega328P) with a TB6612FNG motor driver, two N20 300 RPM gear motors
(no encoders) and an 8-channel analog IR strip on A0–A7.

- **Dry Run:** explores from START to the 400 mm finish box. It maps the maze as a graph
  that handles loops, plans the shortest route, and saves the route and calibration to
  EEPROM. The red LED (D12) lights at the finish.
- **Actual Run (Replay):** drives the saved route at speed. It brakes for each known
  junction and corner and uses smooth arc turns (fit the SAFE jumper on D3 to disable them).
- **EXPLORE jumper (D11):** after reaching the finish, keeps searching for shortcuts within
  a time budget.
- **Checkpoint restart:** the map survives power cycles. One tap continues from a
  checkpoint; a double-tap starts a fresh Dry Run.

## Layout

| Path | What it is |
|---|---|
| `Meshmerize/Meshmerize.ino` | Sketch entry point |
| `Meshmerize/Settings.h` | **Every** tunable: pins, motor/sensor polarity, speeds, PD gains, geometry |
| `Meshmerize/CourseMap.*` | Maze graph, explorer decisions, Dijkstra planner (pure C++, no Arduino deps) |
| `Meshmerize/Robot.*` | Sensors, motors, odometry, junction handling, Dry Run/Replay, button UI, EEPROM |
| `test/test_coursemap.cpp` | Planner/explorer test on random looped mazes with noisy odometry |
| `test/sim_robot.cpp` | Closed-loop simulation of the unmodified firmware on a modelled robot |
| `test/mock/` | Minimal `Arduino.h` / `EEPROM.h` for desktop builds |
| `COMMISSIONING.md` | Bring-up checklist, calibration, tuning order, LED codes, fault codes |

## Build and upload

```sh
arduino-cli compile --fqbn arduino:avr:nano --warnings all Meshmerize
arduino-cli upload  --fqbn arduino:avr:nano -p /dev/ttyUSB0 Meshmerize
```

Old-bootloader Nano clones need `--fqbn arduino:avr:nano:cpu=atmega328old`.
Expect about 1,650–1,700 bytes of global variables. At boot the board prints `freeRAM` on
Serial (115200 baud).

The Arduino IDE works too: open `Meshmerize/Meshmerize.ino` and choose board *Arduino Nano*.

## Desktop tests (no hardware)

```sh
test/run_tests.sh
```

This builds with `g++ -Wall -Wextra -Werror` and runs three checks:
1. The planner/explorer test: first-find, EXPLORE and checkpoint-resume runs on random
   looped mazes, checked against the true shortest path.
2. A host compile and boot of the firmware against the mocks.
3. The closed-loop simulator. It runs calibration, Dry Run, Replay, SAFE, power cycle, wipe,
   EXPLORE, and replay of the EXPLORE route, under nominal and model-error settings.

Simulator knobs (environment variables): `SIM_VSCALE`, `SIM_TAU`, `SIM_NOISE`, `SIM_ANGLE`,
`SIM_SEED`, and `SIM_TRACE=start:end` for a pose/PWM trace.

## Status

- **Verified:** desktop tests and simulation only.
- **Not yet built** with the real AVR toolchain.
- **Not yet run** on hardware.

Follow `COMMISSIONING.md` before the first run. Motor signs, sensor order, calibration and
`dutyMsPerCm` must be set for your robot.

## Controls (button on D2)

| Action | Effect |
|---|---|
| tap | start: Dry Run if no route is saved, Replay if one is |
| hold 2 s | recalibrate sensors (keep route) |
| hold 5 s | recalibrate and wipe route + dry-run state |
| tap during a run | abort |

Serial commands while idle: `w`/`b` calibrate white/black, `s` toggle the sensor stream,
`r` print the route, `m` print the map.
