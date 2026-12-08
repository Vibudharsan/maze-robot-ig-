// Closed-loop host simulation of the UNMODIFIED firmware (Robot.cpp + CourseMap.cpp).
// The Arduino API is implemented on top of a 2D physics model of the Pitlane robot:
//   - differential drive, 112 mm track, N20 motors with deadband + first-order lag
//   - TB6612 truth table (direction pins + PWM, IN1=IN2=HIGH = short brake)
//   - 8 analog IR sensors on a bar 66 mm ahead of the axle, 10 mm pitch, inverted polarity
//     (white reads LOW), ~12 mm footprint blur (reflectance sensor ~3 mm off the floor), noise
//   - a maze of 30 mm white lines on black with +, T, corners, a dead end, a loop and a
//     400 x 400 mm finish box.
// Time advances as the firmware calls micros()/analogRead()/digitalWrite(), so the 1 kHz
// control loop, ADC cost and busy-waits behave like on the Nano.
//
// Build: see run_tests.sh. Exit code 0 = all scenarios reached the finish.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <random>
#include <string>

#include "Arduino.h"
#include "EEPROM.h"
#include "Robot.h"

MockSerial Serial;
MockEEPROM EEPROM;

// ------------------------------- world --------------------------------------
struct Seg { double x0, y0, x1, y1; };
// mm, START line end at (300,100) heading +y (North). Left-hand exploration first finds the
// long detour A-C-K-F-I (280 cm after A); the optimum is A-B-F-I or A-B-E-G-I (240 cm).
static const Seg kSegs[] = {
    {300, 100, 300, 700},     // START -> A (+ junction)
    {100, 700, 900, 700},     // A: 20 cm west dead end ... A -> B (T)
    {300, 700, 300, 2100},    // A -> C (corner, far north)
    {300, 2100, 900, 2100},   // C -> K (corner)
    {900, 700, 900, 2100},    // B -> F (T) -> K
    {900, 700, 1500, 700},    // B -> E (corner)
    {1500, 700, 1500, 1900},  // E -> G (T) -> I (T)
    {1500, 1300, 1900, 1300}, // G: east dead end
    {900, 1900, 1500, 1900},  // F -> I
    {1500, 1900, 1500, 2050}, // I -> finish box (only 15 cm: stresses the EXPLORE U-turn)
};
static const double BOX_X0 = 1300, BOX_X1 = 1700, BOX_Y0 = 2050, BOX_Y1 = 2450;
static const double HALF_W = 15.0;

static bool isWhite(double x, double y) {
  if (x >= BOX_X0 && x <= BOX_X1 && y >= BOX_Y0 && y <= BOX_Y1) return true;
  for (const Seg& s : kSegs) {
    const double xa = fmin(s.x0, s.x1) - HALF_W, xb = fmax(s.x0, s.x1) + HALF_W;
    const double ya = fmin(s.y0, s.y1) - HALF_W, yb = fmax(s.y0, s.y1) + HALF_W;
    if (x >= xa && x <= xb && y >= ya && y <= yb) return true;
  }
  return false;
}

// ------------------------------- robot --------------------------------------
static const double TRACK = 112.0, LEAD = 66.0, PITCH = 10.0;
// Model-error knobs (env): SIM_VSCALE motor speed vs firmware model, SIM_TAU motor lag (s),
// SIM_NOISE ADC noise (counts), SIM_ANGLE start misalignment (deg), SIM_SEED.
static double envOr(const char* k, double d) {
  const char* v = getenv(k);
  return v ? atof(v) : d;
}
static const double VFULL = 580.0 * envOr("SIM_VSCALE", 1.04);  // mm/s at PWM 255
static const double DEADBAND = 20.0, TAU = envOr("SIM_TAU", 0.035);
static const double NOISE = envOr("SIM_NOISE", 6), START_ANGLE = envOr("SIM_ANGLE", 1.7) * M_PI / 180;
static double rx = 300, ry = 55, rth = M_PI / 2;  // pose
static double vl, vr;
static int pwmL, pwmR, in1, in2, bin1, bin2;
static double simT;            // seconds
static unsigned long simUs;    // microseconds
static double nextPhys;
static std::mt19937 rng((unsigned)envOr("SIM_SEED", 7));
static int sensorOverride = -1;  // -1 physics, 0 all black, 1 all white
static bool redLed;
static double redOnAt = -1;
static double pressFrom = -1, pressTo = -1;
static bool jumperSafe, jumperExplore;
static double maxSimS = 400;

static double wheelTarget(int pwm, int a, int b) {
  if (a == HIGH && b == HIGH) return 0;  // short brake
  if (a == LOW && b == LOW) return NAN;  // coast
  const double sgn = (a == HIGH) ? 1 : -1;
  const double eff = pwm - DEADBAND;
  return eff <= 0 ? 0 : sgn * eff / (255.0 - DEADBAND) * VFULL;
}

static void physicsStep(double dt) {
  const double tl = wheelTarget(pwmL, in1, in2), tr = wheelTarget(pwmR, bin1, bin2);
  if (!std::isnan(tl)) vl += (tl - vl) * dt / TAU;
  if (!std::isnan(tr)) vr += (tr - vr) * dt / TAU;
  const double v = (vl + vr) / 2, w = (vr - vl) / TRACK;
  rx += v * cos(rth) * dt;
  ry += v * sin(rth) * dt;
  rth += w * dt;
}

static const char* gTrace = getenv("SIM_TRACE");  // e.g. SIM_TRACE=22.5:38 prints pose every 0.25 s
static double nextTrace;
static void advance(unsigned long us) {
  simUs += us;
  simT = simUs * 1e-6;
  while (nextPhys <= simT) {
    physicsStep(0.0002);
    nextPhys += 0.0002;
  }
  if (gTrace && simT >= nextTrace) {
    nextTrace = simT + 0.25;
    double a = 0, b = 0;
    sscanf(gTrace, "%lf:%lf", &a, &b);
    if (simT >= a && simT <= b)
      printf("    t=%6.2f xy=(%5.0f,%5.0f) hdg=%4.0f v=%4.0f mm/s pwm=%3d/%3d\n", simT, rx, ry,
             fmod(rth * 180 / M_PI + 720, 360), (vl + vr) / 2, pwmL, pwmR);
  }
  if (simT > maxSimS) {
    printf("\nSIM TIMEOUT at %.1f s pose=(%.0f,%.0f,%.0fdeg)\n", simT, rx, ry, rth * 180 / M_PI);
    exit(2);
  }
}

// ------------------------------- Arduino API --------------------------------
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t v) {
  advance(4);
  switch (pin) {
    case 7: in1 = v; break;
    case 8: in2 = v; break;
    case 9: bin1 = v; break;
    case 10: bin2 = v; break;
    case 12:
      if (v && !redLed) redOnAt = simT;
      redLed = v;
      break;
    default: break;
  }
}
int digitalRead(uint8_t pin) {
  advance(2);
  if (pin == 2) return (simT >= pressFrom && simT < pressTo) ? LOW : HIGH;
  if (pin == 3) return jumperSafe ? LOW : HIGH;
  if (pin == 11) return jumperExplore ? LOW : HIGH;
  return HIGH;
}
void analogWrite(uint8_t pin, int v) {
  advance(4);
  if (pin == 5) pwmL = v;
  if (pin == 6) pwmR = v;
}
int analogRead(uint8_t pin) {
  advance(28);  // prescaler 32: 13 ADC clocks @ 500 kHz + overhead
  const int i = pin - A0;
  std::normal_distribution<double> noise(0, NOISE);
  double white;
  if (sensorOverride >= 0) {
    white = sensorOverride;
  } else {
    const double fx = cos(rth), fy = sin(rth), lx = -sin(rth), ly = cos(rth);
    const double off = (3.5 - i) * PITCH;  // sensor 0 = leftmost
    int hits = 0;
    for (int k = -4; k <= 4; k++) {
      const double o = off + k * 1.5;
      hits += isWhite(rx + LEAD * fx + o * lx, ry + LEAD * fy + o * ly);
    }
    white = hits / 9.0;
  }
  int raw = (int)lround(850 - 700 * white + noise(rng));  // inverted polarity board
  return raw < 0 ? 0 : (raw > 1023 ? 1023 : raw);
}
unsigned long micros() {
  advance(2);
  return simUs;
}
unsigned long millis() {
  advance(2);
  return simUs / 1000;
}
void delay(unsigned long ms) { advance(ms * 1000); }

// ------------------------------- Serial hooks -------------------------------
static std::string rxq, out, lineBuf;
static bool verbose = getenv("SIM_VERBOSE") != nullptr;
int mockSerialAvailable() { return (int)rxq.size(); }
int mockSerialRead() {
  if (rxq.empty()) return -1;
  const int c = (unsigned char)rxq[0];
  rxq.erase(0, 1);
  return c;
}
void mockSerialWrite(const char* s) {
  out += s;
  for (const char* p = s; *p; p++) {
    if (*p == '\n') {
      const bool sensorLine = lineBuf.rfind("S ", 0) == 0 || lineBuf.rfind("RAW", 0) == 0;
      if (verbose || !sensorLine) printf("  [%7.2f] %s\n", simT, lineBuf.c_str());
      lineBuf.clear();
    } else {
      lineBuf += *p;
    }
  }
}

// ------------------------------- scenarios ----------------------------------
static void idle(double seconds) {
  const double until = simT + seconds;
  while (simT < until) robotLoop();
}
static void tap() {
  pressFrom = simT + 0.05;
  pressTo = pressFrom + 0.12;
}
static void placeAtStart() {
  rx = 300;
  ry = 55;
  rth = M_PI / 2 + START_ANGLE;
  vl = vr = 0;
}
// Tap and run until the firmware reports a result. Returns run time (s) or -1.
static bool gLastFault;
static double runOnce(const char* name, bool safe, bool explore, const char* expect) {
  if (gLastFault) {  // first tap only clears the fault LED state
    tap();
    idle(0.5);
    gLastFault = false;
  }
  placeAtStart();
  jumperSafe = safe;
  jumperExplore = explore;
  redLed = false;
  redOnAt = -1;
  printf("=== %s\n", name);
  const size_t mark = out.size();
  tap();
  const double t0 = simT;
  while (out.find("FINISH", mark) == std::string::npos && out.find("FAULT", mark) == std::string::npos &&
         out.find("ABORTED", mark) == std::string::npos)
    robotLoop();
  idle(0.3);
  gLastFault = out.find("FAULT", mark) != std::string::npos;
  const bool ok = out.find(expect, mark) != std::string::npos;
  const bool inBox = rx > BOX_X0 && rx < BOX_X1 && ry > BOX_Y0 && ry < BOX_Y1;
  const double runT = redOnAt > 0 ? redOnAt - t0 - 0.25 : -1;
  printf("=== %s: %s, red LED %s, finish after %.2f s, parked (%.0f,%.0f) %s\n\n", name,
         ok ? "OK" : "FAILED", redLed ? "ON" : "off", runT, rx, ry, inBox ? "inside box" : "OUTSIDE BOX");
  return ok && redLed && inBox ? runT : -1;
}

int main() {
  memset(EEPROM.mem, 0xFF, sizeof EEPROM.mem);
  robotSetup();
  // Calibration over serial, like the USB-only procedure: whole strip on white, then black.
  sensorOverride = 1;
  rxq = "w";
  idle(0.05);
  sensorOverride = 0;
  rxq = "b";
  idle(0.05);
  sensorOverride = -1;
  rxq = "s";  // stop the idle sensor stream
  idle(0.3);

  int failures = 0;
  const double dry = runOnce("Dry Run (first finish)", false, false, "FINISH dry run");
  failures += dry < 0;
  rxq = "r";
  idle(0.2);
  const double rep = runOnce("Replay", false, false, "FINISH replay");
  failures += rep < 0;
  const double safe = runOnce("Replay SAFE (D3)", true, false, "FINISH replay");
  failures += safe < 0;

  // Power cycle: the route must survive in EEPROM.
  printf("=== power cycle\n");
  gLastFault = false;
  robotSetup();
  idle(0.2);
  const double rep2 = runOnce("Replay after power cycle", false, false, "FINISH replay");
  failures += rep2 < 0;

  // Fresh EXPLORE dry run: hold 5 s wipes route and asks for calibration again.
  printf("=== hold 5 s: wipe + recalibrate\n");
  pressFrom = simT + 0.05;
  pressTo = pressFrom + 5.3;
  idle(5.6);
  sensorOverride = 1;
  rxq = "w";
  idle(0.05);
  sensorOverride = 0;
  rxq = "b";
  idle(0.05);
  sensorOverride = -1;
  idle(0.3);
  const double dryX = runOnce("Dry Run EXPLORE (D11)", false, true, "FINISH dry run");
  failures += dryX < 0;
  rxq = "r";
  idle(0.2);
  const double repX = runOnce("Replay of EXPLORE route", false, false, "FINISH replay");
  failures += repX < 0;

  printf("SUMMARY dry=%.1fs replay=%.1fs safe=%.1fs replay-after-reboot=%.1fs explore-dry=%.1fs "
         "explore-replay=%.1fs\n", dry, rep, safe, rep2, dryX, repX);
  printf(failures ? "SIM FAILED (%d)\n" : "SIM PASSED\n", failures);
  return failures ? 1 : 0;
}
