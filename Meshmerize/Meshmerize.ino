// Meshmerize.ino — Techfest IIT Bombay Meshmerize line-maze solver (Pitlane chassis).
// Arduino Nano (ATmega328P), TB6612FNG, 8-ch analog IR strip on A0..A7.
//
// Files:
//   Settings.h      every tunable constant (pins, polarity, speeds, PD, geometry)
//   CourseMap.*     loop-capable graph, explorer decisions, Dijkstra planner (pure C++)
//   Robot.*         sensors, motors, odometry, junction handling, Dry Run / Replay, UI, EEPROM
//
// Button D2 (see Robot.cpp header for the full LED code table):
//   tap            start (Dry Run if no route, Replay if a route is saved)
//   hold 2 s       recalibrate sensors, keep route
//   hold 5 s       recalibrate and wipe route + dry-run state
//   interrupted Dry Run (4 Hz LED): tap = continue from checkpoint, double-tap = fresh Dry Run
// Jumpers to GND: D3 = SAFE (no arcs, slower replay), D11 = EXPLORE (hunt shortcuts after finish).
#include "Robot.h"

void setup() { robotSetup(); }

void loop() { robotLoop(); }
