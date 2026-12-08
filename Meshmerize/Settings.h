// Settings.h — every tunable constant for the Meshmerize firmware.
// Tune here only; Robot.cpp / CourseMap.cpp never hard-code numbers.
#ifndef MESHMERIZE_SETTINGS_H
#define MESHMERIZE_SETTINGS_H

#include <stdint.h>

namespace cfg {

// ============================================================================
// Pins — fixed by the Pitlane harness. DO NOT CHANGE.
// ============================================================================
constexpr uint8_t PIN_STBY = 4;
constexpr uint8_t PIN_PWMA = 5, PIN_AIN1 = 7, PIN_AIN2 = 8;   // left motor  (AO1/AO2)
constexpr uint8_t PIN_PWMB = 6, PIN_BIN1 = 9, PIN_BIN2 = 10;  // right motor (BO1/BO2)
constexpr uint8_t PIN_BUTTON = 2;      // momentary to GND, INPUT_PULLUP
constexpr uint8_t PIN_RED_LED = 12;    // finish LED (220R to GND)
constexpr uint8_t PIN_STATUS_LED = 13; // Nano "L"
constexpr uint8_t PIN_SAFE = 3;        // jumper to GND => SAFE mode
constexpr uint8_t PIN_EXPLORE = 11;    // jumper to GND => EXPLORE mode
constexpr uint8_t NUM_SENSORS = 8;     // strip labels 0..7 -> A0..A7

// ============================================================================
// Polarity / orientation — fix these FIRST (commissioning steps 2 & 3).
// ============================================================================
constexpr int8_t leftSign = +1;       // -1 if the left wheel spins backwards on "forward"
constexpr int8_t rightSign = +1;      // -1 if the right wheel spins backwards
constexpr bool reverseArray = false;  // true if strip label 0 / A0 is on the RIGHT side

// ============================================================================
// Chassis geometry (Pitlane) — used to derive turn/probe timing below.
// ============================================================================
constexpr float PI_F = 3.14159265f;
constexpr float wheelDiaMm = 43.5f;
constexpr float trackMm = 112.0f;       // wheel-centre to wheel-centre
constexpr float sensorLeadMm = 66.0f;   // sensor bar ahead of the axle
constexpr float sensorPitchMm = 10.0f;  // average pitch of the (curved) strip
constexpr float lineWidthMm = 30.0f;    // Meshmerize white vinyl

// ============================================================================
// Motor model / open-loop odometry (no encoders).
// Distance = sum((|PWM| - deadband) * ms) / dutyMsPerCm.
// ============================================================================
constexpr uint8_t pwmDeadband = 22;     // PWM below which an N20 under load does not turn
// 300 RPM * pi * 43.5 mm = 68.3 cm/s no-load. Loaded on rubber ~85 %.
constexpr float noLoadCmPerS = 300.0f / 60.0f * PI_F * wheelDiaMm / 10.0f;
constexpr float loadFactor = 0.85f;
constexpr float fullCmPerS = noLoadCmPerS * loadFactor;
// Commissioning step 5 measures this: drive 100 cm, scale by (100 / reported cm).
constexpr int32_t dutyMsPerCm =
    (int32_t)((255 - pwmDeadband) * 1000.0f / fullCmPerS + 0.5f);   // ~4010
constexpr float speedCmS(float pwm) {
  return pwm <= pwmDeadband ? 0.0f : (pwm - pwmDeadband) * fullCmPerS / (255.0f - pwmDeadband);
}

// ============================================================================
// Sensors
// ============================================================================
// The Pitlane sensor check asks for >=80 counts of white/black contrast per channel.
constexpr uint16_t minContrast = 80;    // ADC counts; below this a channel is unusable
constexpr uint8_t calSamples = 32;      // averaged reads per channel per calibration tap
constexpr uint8_t whiteOn = 150;        // normalized (0=black, 255=white) hysteresis band
constexpr uint8_t whiteOff = 100;
constexpr uint8_t noiseFloor = 40;      // ignore weak readings in the position centroid
constexpr uint16_t lineSeenMin = 120;   // centroid weight sum that counts as "line visible"
// A 30 mm line covers ceil(30/pitch) sensors (+1 for partial coverage).
constexpr uint8_t lineMaxBits = (uint8_t)(lineWidthMm / sensorPitchMm + 0.999f) + 1;  // 4
// A side branch makes a white run from the edge that is longer than a lone line can be.
constexpr uint8_t sideRunMin = lineMaxBits + 1;                                      // 5
constexpr uint8_t wideMinBits = 7;      // >=7 of 8 white = crossbar or finish box
constexpr uint8_t CENTER_LOCK = 0x18;   // sensors 3,4: "on line" lock for turns
constexpr uint8_t CENTER_WIDE = 0x3C;   // sensors 2..5: straight continuation present
constexpr uint8_t EDGE_BITS = 0x81;     // sensors 0 and 7: must be black for a turn to lock
constexpr int16_t lostEdgePos = 2500;   // |pos| beyond this when lost => slid off, not a dead end

// ============================================================================
// Control loop
// ============================================================================
constexpr uint16_t loopPeriodUs = 1000; // 1 kHz: 8 ADC reads @500 kHz ADC clock ~ 240 us
constexpr uint8_t confirmSamples = 2;   // two-sample edge confirmation (rejects single-sample glitches)
constexpr int16_t maxSteer = 180;       // PD correction clamp
constexpr int16_t maxReversePwm = 120;  // inner wheel may reverse this much in sharp corrections
constexpr int16_t accelPerTick = 1;     // base PWM slew (+1 per ms => 0..230 in ~0.23 s, no wheelspin)

// PD gains, Q8 fixed point (value/256). Derivative is taken over 4 ms (see Robot.cpp).
constexpr int16_t exploreKp = 8, exploreKd = 60;
constexpr int16_t replayKp = 8, replayKd = 60;
constexpr int16_t probeKp = 10, probeKd = 60;

// ============================================================================
// Speeds (raw PWM 0..255)
// ============================================================================
constexpr int16_t explorePwm = 120;          // ~25 cm/s: reliable junction reads
constexpr int16_t probePwm = 85;             // creep over a junction / into a dead end
constexpr int16_t turnPwm = 105;             // pivot speed
constexpr int16_t turnBrakePwm = 90;         // counter-pulse after a pivot to kill spin momentum
constexpr uint8_t turnBrakeMs = 18;
constexpr int16_t recoverPwm = 90;
constexpr int16_t replayStraightPwm = 235;   // straights in Replay
constexpr int16_t replayBendPwm = 160;       // legs that still contain forced corners
constexpr int16_t replayApproachPwm = 120;   // entry speed for a turning junction
constexpr int16_t replayPassPwm = 190;       // entry speed for a straight-through junction
constexpr int16_t arcOuterPwm = 150;
constexpr int16_t safeStraightPwm = 165;     // D3 SAFE jumper: gentler replay
constexpr int16_t safeBendPwm = 130;
constexpr int16_t safeApproachPwm = 100;
constexpr int16_t finishPwm = 110;

// Look-ahead braking: start slowing brakeLeadCm before the junction, be at entry speed brakeEndCm before it.
constexpr int16_t brakeLeadCm = 28;
constexpr int16_t brakeEndCm = 10;
constexpr uint8_t replayMarginPct = 6;       // brake as if the target were 6 % nearer (odometry error)
constexpr int16_t arcSpeedSlackPwm = 40;     // above approach + this, use probe+pivot instead of an arc

// ============================================================================
// Junction / turn geometry
// ============================================================================
// Branch detected when the bar reaches the branch's near edge: the axle is then
// sensorLead + lineWidth/2 behind the branch centre. Minus ~6 mm of coast after braking.
constexpr int16_t probeMm = (int16_t)(sensorLeadMm + lineWidthMm / 2.0f) - 6;   // ~75 mm
constexpr uint16_t probeMs = 900;             // probe time guard (stall / no-progress)
constexpr uint8_t junctionSettleMs = 30;      // brake before thinking + inspecting
constexpr int16_t postTurnSuppressMm = 25;    // ignore side patterns just after a turn
constexpr int16_t passMm = 55;                // replay straight-through: ignore crossbar
constexpr int16_t deadEndMm = 30;             // ~3 cm of solid black = dead end (tape seams are shorter)
constexpr int16_t finishConfirmMm = 70;       // wide white longer than a 30 mm crossbar + footprint
constexpr uint16_t finishMs = 120;            // ...and at least this long
constexpr int16_t finishTravelCm = 20;        // park ~20 cm inside the 40 cm box
constexpr uint16_t recoverMs = 700;

// Pivot timing derived from geometry: each wheel travels pi/4 * track for 90 deg.
constexpr uint16_t pivot90Ms = (uint16_t)(PI_F / 4.0f * trackMm / (speedCmS(turnPwm) * 10.0f) * 1000.0f);
constexpr uint16_t turnBlindMs = (uint16_t)(pivot90Ms * 0.30f);   // leave the starting line first
constexpr uint16_t quarterMinMs = (uint16_t)(pivot90Ms * 0.55f);  // earliest accepted 90 deg lock
constexpr uint16_t backMinMs = (uint16_t)(pivot90Ms * 1.40f);     // earliest accepted 180 deg lock
constexpr uint16_t turnTimeoutMs = pivot90Ms * 4 + 400;

// Replay arc turn: the axle is R = lead + lineWidth/2 from the branch centreline when the
// branch is detected, so a quarter circle of radius R lands exactly on the branch.
constexpr bool useArcTurns = true;
constexpr float arcTrimMm = 0.0f;
constexpr float arcRadiusMm = sensorLeadMm + lineWidthMm / 2.0f + arcTrimMm;   // 81 mm
constexpr int16_t arcInnerQ8 =
    (int16_t)((arcRadiusMm - trackMm / 2.0f) / (arcRadiusMm + trackMm / 2.0f) * 256.0f);  // ~0.18
constexpr uint16_t arc90Ms =
    (uint16_t)(PI_F / 2.0f * (arcRadiusMm + trackMm / 2.0f) / (speedCmS(arcOuterPwm) * 10.0f) * 1000.0f);
constexpr uint16_t arcMinMs = (uint16_t)(arc90Ms * 0.60f);
constexpr uint16_t arcTimeoutMs = arc90Ms * 2 + 300;
// After an arc the bar is R + sensorLead past the turn; it needs plain line there to lock.
constexpr int16_t arcMinRoomCm = (int16_t)((arcRadiusMm + sensorLeadMm) / 10.0f) + 5;   // ~19 cm
static_assert(arcRadiusMm > trackMm / 2.0f, "arc radius must exceed half track");

// ============================================================================
// Mapping & planning
// ============================================================================
constexpr uint8_t tolMinCm = 6;           // loop-closure match radius right after a snap
constexpr uint8_t tolMaxCm = 25;          // cap: junctions are never closer than ~30 cm
constexpr uint8_t odometryDriftPct = 8;   // tolerance grows 8 % of distance since last snap
constexpr uint8_t turnCostStraightCm = 0; // planner cost (cm-equivalent) per action at a node
constexpr uint8_t turnCostSideCm = 4;     // small: breaks near-ties toward fewer turns
constexpr uint8_t turnCostBackCm = 25;
constexpr uint8_t bendCostCm = 2;
constexpr uint8_t explorePrefer[3] = {3, 0, 1};  // MOVE_LEFT, MOVE_STRAIGHT, MOVE_RIGHT
constexpr uint8_t pruneMarginCm = 5;      // EXPLORE: skip frontiers that cannot save > this
constexpr uint32_t exploreBudgetMs = 110000UL;  // EXPLORE: stop seeking shortcuts after this

// ============================================================================
// User interface
// ============================================================================
constexpr uint16_t debounceMs = 25;
constexpr uint16_t holdRecalMs = 2000;
constexpr uint16_t holdWipeMs = 5000;
constexpr uint16_t doubleTapMs = 350;
constexpr uint16_t startDelayMs = 200;
constexpr uint8_t abortPressTicks = 30;   // 30 ms press during a run = abort
constexpr uint16_t diagPeriodMs = 250;
constexpr uint32_t serialBaud = 115200UL;

}  // namespace cfg

#endif
