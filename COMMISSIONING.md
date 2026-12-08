# Meshmerize — commissioning checklist (Pitlane)

Work through the steps in order. Each step assumes the previous one passed. Serial monitor: 115200 baud.

## 0. Desktop checks (optional, no hardware)
`test/run_tests.sh` runs three checks:
- The planner simulation: random looped mazes, noisy odometry, checkpoint resume and
  corner positions.
- A host compile of the firmware against mock Arduino headers.
- A closed-loop simulation of the unmodified firmware on a modelled Pitlane robot in a test
  maze. It runs Dry Run, Replay, SAFE, power cycle, wipe, EXPLORE, and replay of the
  EXPLORE route.

To vary the model, set `SIM_VSCALE`, `SIM_TAU`, `SIM_NOISE` and `SIM_ANGLE`. For a speed
trace, set `SIM_TRACE=start:end` (seconds of sim time).

Target build: `arduino-cli compile --fqbn arduino:avr:nano --warnings all Meshmerize`.
Note the "Global variables use N bytes" line. Expect about 1650–1700 bytes. The boot
banner prints `freeRAM`, and anything below about 250 bytes is too little stack.

## 1. Power sanity (your wiring sheet 1)
- Before you connect VM, set the blue buck output to about 6.0 V with the battery on.
- Nano VIN comes straight from the 2S pack. It must stay **at or above 7 V under load**,
  otherwise the Nano 5 V rail sags. The sensors and driver logic run from that rail, so
  readings shift. Charge the pack before calibrating for a match.
- Check common ground: battery −, buck IN−/OUT−, driver GND and Nano GND are all joined.

## 2. Sensor order (USB only, battery unplugged)
1. Flash the firmware. With no calibration saved, the board boots into CAL and streams
   `RAW a0 … a7` lines four times a second.
2. Slide a strip of white paper under the sensors from left to right. The value that changes
   first must be the **first** number. If it is the last one, set `reverseArray = true`
   in `Settings.h`.
3. Every channel should change by **80 counts or more** between white and black, as on your
   sheet. If one doesn't, check its wire and the strip height (about 3 mm).

## 3. Calibration (USB only, motor power off; takes under 1 minute)
- LED 1 short flash/s: hold the strip over **white**, then tap D2 (or send `w`).
- LED 2 short flashes/s: hold it over **matte black**, then tap D2 (or send `b`).
- Serial prints `CAL i w= b= contrast= ok|LOW` for each channel. Each channel's polarity
  is detected on its own (white can read higher or lower than black).
- If any channel is below `minContrast` (80) the calibration is rejected and the LED
  flickers fast. Tap and redo it.
- Afterwards the stream shows `S v0 … v7 m=<mask> p=<pos>`. Over the line centre `p` should
  be near 0, negative when the line is to the left, positive to the right.
- On site: hold D2 for **2 s** to recalibrate and keep the saved route. Hold it for **5 s**
  to recalibrate and also wipe the route and dry-run state.
- The sensors run from the Nano 5 V rail, which comes from USB here and from the VIN
  regulator on battery. After the first battery power-up, put the bot over the line and
  check that `S` values still reach about 200 or more on white. If they don't,
  recalibrate on battery.

## 4. Motor sign check (battery on, wheels off the ground)
- Set `explorePwm` low (about 60) temporarily and start a Dry Run with the bot held up.
  Both wheels must turn **forward**. If one turns backwards, flip `leftSign` or `rightSign`.
- Next, put the bot over a line offset to the right. The left wheel should speed up.
  If the steering fights the line, the sensor order in step 2 is wrong.

## 5. Odometry scale (`dutyMsPerCm`)
- Lay a straight 100 cm line ending in a dead end, start a Dry Run and watch the serial
  `DEAD END` / junction `cm=` values. A better way is a 100 cm straight leg into a T.
- New `dutyMsPerCm` = old × (reported cm / 100). The boot banner prints the current value.
- If short and long runs disagree, adjust `pwmDeadband` first (it is the offset), then the scale.

## 6. Tuning order (one parameter at a time)
1. **PD at explore speed**: the defaults (Kp 8, Kd 60, Q8) were the best in simulation.
   Higher gains made the steering saturate and chatter, which halved straight speed.
   On the real bot, raise `exploreKp` until it oscillates, then back off 30 %. Add
   `exploreKd` until oscillation on straights dies out. Watch for PWM pairs flipping
   between extremes (`SIM_TRACE` shows this in simulation), which is a sign of too much gain.
2. **Pivot turns**: the boot banner shows `pivot90Ms`. If turns overshoot onto the wrong
   branch, raise `turnBrakeMs` or lower `turnPwm`. If a turn locks onto the line it started
   on, raise the `turnBlindMs` factor.
3. **Probe**: after a junction stop the axle should sit over the junction centre.
   Adjust `probeMm` (stopping too early hides the straight continuation; too late makes
   pivots miss).
4. **Dead end / finish**: `deadEndMm` must exceed your longest tape seam.
   `finishConfirmMm` must exceed the crossbar width plus the sensor footprint (default 70 mm).
5. **Replay**: raise `replayStraightPwm`. Then tune `brakeLeadCm`/`brakeEndCm` so each
   junction and each recorded corner is entered at `replayApproachPwm`. Then `replayKp/Kd`.
   Corner positions are recorded during the Dry Run, so Replay brakes for each corner.
   `replayMarginPct` (6 %) brakes early to cover odometry error. If a turn starts above
   approach + `arcSpeedSlackPwm`, the bot falls back to probe-and-pivot.
6. **Arcs**: if arcs land short or long, adjust `arcTrimMm` in 5 mm steps. An arc is only
   used when the next corner, junction or box edge is at least `arcMinRoomCm` (~19 cm)
   away. Otherwise the bar would reach it before it locks onto the new line.
   Fit the D3 jumper (SAFE) to fall back to probe-and-pivot with slower speeds.

## 7. Match-day flow
| LED (D13) | Meaning | Action |
|---|---|---|
| 1 Hz blink | Dry Run ready | tap = explore from START |
| steady ON | Replay ready | tap = Actual Run from START (repeatable; calibration kept) |
| 4 Hz blink | Dry Run was interrupted | tap = continue from checkpoint, double-tap = fresh Dry Run |
| fast flicker | fault | tap to clear; the serial `FAULT code=` says why |

- **Dry Run checkpoint restart**: put the bot on the line at the checkpoint, facing the way it
  was going, then tap once. The map and the explorer position survive power cycles. The
  corridor it was on gets an "approximate" length. If that corridor was straight, the bot
  re-anchors to the known map automatically. Otherwise it maps onward in a new coordinate
  frame. That frame never merges with old junctions (safe, but it may re-explore some).
- A press of about 30 ms or longer during any run is an abort (motors stop).
- EXPLORE jumper (D11): after finding the finish the bot U-turns inside the box and keeps
  checking frontiers that could still shorten the route (admissible Manhattan bound), until
  `exploreBudgetMs` (110 s). Then it drives back to the box. Remove the jumper if time is tight.
- A corridor with more than 7 corners is split: the 8th corner is stored as a 2-exit
  junction, so the replay corner count never overflows.
- Limitation: a dead-end branch shorter than about 9 cm (bar lead + half a line) can hide
  a junction right behind the U-turn point.
- Fault codes: 1 low contrast, 2 line lost, 3 turn timeout, 4 map full, 5 maze exhausted
  without a finish, 6 route build failed, 7 replay desync, 8 no calibration.
