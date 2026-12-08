// Robot.cpp — hardware layer, motion primitives, Dry Run explorer, Replay runner, UI, EEPROM.
//
// Status LED (D13) codes
//   CAL white   : 1 short flash / s   -> place strip over WHITE, tap D2 (or send 'w')
//   CAL black   : 2 short flashes / s -> place strip over BLACK, tap D2 (or send 'b')
//   Dry ready   : 1 Hz 50 % blink     -> tap = Dry Run from START
//   Replay ready: steady ON           -> tap = Replay (Actual Run) from START
//   Interrupted : 4 Hz blink          -> tap = continue from checkpoint, double-tap = fresh Dry Run
//   Fault       : 10 Hz flicker       -> low contrast / lost line / map error; tap to clear
//   While holding D2: OFF until 2 s, ON from 2 s (release = recalibrate), OFF again from 5 s
//   (release = recalibrate + wipe route and dry-run state).
// Red LED (D12): lit the instant the finish box is confirmed; cleared by the next tap.
#include <Arduino.h>
#include <EEPROM.h>

#include "CourseMap.h"
#include "Robot.h"
#include "Settings.h"

using namespace maze;

#if defined(__AVR__)
extern int __heap_start, *__brkval;
#endif

namespace {

// ============================================================================
// Persistent storage (EEPROM, 1 KB). Every block carries a CRC-16.
// ============================================================================
const uint8_t CAL_MAGIC = 0xC5, RUN_MAGIC = 0x5A, ROUTE_MAGIC = 0x7E;

struct CalBlock {
  uint8_t magic, version;
  uint16_t white[cfg::NUM_SENSORS];
  uint16_t black[cfg::NUM_SENSORS];
  uint16_t crc;
};
struct RunBlock {
  uint8_t magic, dryActive;  // dryActive: a Dry Run started and has not finished
  uint16_t crc;
};
struct RouteBlock {
  uint8_t magic;
  Route route;
  uint16_t crc;
};

const uint16_t EE_CAL = 0;
const uint16_t EE_RUN = EE_CAL + sizeof(CalBlock);
const uint16_t EE_ROUTE = EE_RUN + sizeof(RunBlock);
const uint16_t EE_MAP = EE_ROUTE + sizeof(RouteBlock);
const uint16_t EE_MAP_CRC = EE_MAP + sizeof(MapData);
const uint16_t EE_END = EE_MAP_CRC + 2;
#if defined(__AVR__)
// AVR has no struct padding: 36 + 4 + 189 + 697 + 2 = 928 bytes of the 1 KB EEPROM.
static_assert(sizeof(Edge) == 5 && sizeof(RouteStep) == 3, "unexpected struct padding");
static_assert(EE_END <= 1024, "EEPROM layout exceeds 1 KB");
#else
static_assert(EE_END <= 2048, "host mock EEPROM is 2 KB (x86 pads structs)");
#endif

template <typename T>
uint16_t blockCrc(const T& b) {
  return crc16(reinterpret_cast<const uint8_t*>(&b), sizeof(T) - sizeof(uint16_t));
}
void eeRead(uint16_t a, void* dst, uint16_t n) {
  uint8_t* p = static_cast<uint8_t*>(dst);
  for (uint16_t i = 0; i < n; i++) p[i] = EEPROM.read(a + i);
}
// Blocking write (~3.4 ms per changed byte): only called while the robot is stopped.
void eeWrite(uint16_t a, const void* src, uint16_t n) {
  const uint8_t* p = static_cast<const uint8_t*>(src);
  for (uint16_t i = 0; i < n; i++) EEPROM.update(a + i, p[i]);
}

// ============================================================================
// Global state (static, no heap)
// ============================================================================
CourseMap gMap;
RouteBlock gRB;
CalBlock gCal;
RunBlock gRun;
int16_t gGain[cfg::NUM_SENSORS];  // Q8 normalisation gain; sign encodes per-channel polarity
bool gCalOk, gRouteOk, gMapOk;
uint8_t gFault;

// Map mirror: the map is copied to EEPROM one byte per idle slice while driving, so a
// power cycle mid Dry Run keeps the map for a checkpoint restart without blocking the loop.
uint16_t gMapCrc, gMirrorPos;
bool gMirrorDirty, gMirrorWrote;

// Sensors
uint8_t sv[cfg::NUM_SENSORS];  // normalized 0 (black) .. 255 (white)
uint8_t smask;                 // bit i = sensor i sees white (with hysteresis); bit 0 = leftmost
uint8_t swhite;                // popcount(smask)
int16_t linePos;               // -3500 (left) .. +3500 (right)

// Motors
int16_t mL, mR;           // last logical command (+ = forward)
int8_t dirL = 2, dirR = 2;  // cached TB6612 direction state (2 = unknown)

// Odometry (deadband-compensated PWM*ms integration; units "duty-ms")
int32_t odo;              // forward travel
int16_t odoRem;           // sub-ms remainder, duty*us
uint16_t lastTickUs;
uint8_t heading;          // absolute heading in the map frame
int32_t posX, posY, segMark;

// Control
bool aborted;
uint8_t btnRunTicks;
int16_t curBase;
int16_t errHist[4];
uint8_t errIdx;
uint8_t sideCnt, lostCnt;
bool sideAccL, sideAccR, evL, evR;
int32_t suppressUntil;
uint32_t runStartMs;
uint16_t logDrops;

enum : uint8_t { EV_NONE, EV_SIDE, EV_LOST, EV_ABORT };
enum : uint8_t { RES_DONE, RES_ABORT, RES_FAULT };
enum : uint8_t {
  F_NONE = 0, F_CONTRAST = 1, F_LOST = 2, F_TURN = 3, F_MAP_FULL = 4,
  F_EXHAUSTED = 5, F_ROUTE = 6, F_DESYNC = 7, F_NO_CAL = 8
};

struct Gains {
  int16_t kp, kd;
};

// ============================================================================
// Small helpers
// ============================================================================
inline int32_t dutyFromMm(int32_t mm) { return mm * cfg::dutyMsPerCm / 10; }
inline int16_t cmFromDuty(int32_t d) { return (int16_t)(d / cfg::dutyMsPerCm); }

uint8_t popcount8(uint8_t v) {
  uint8_t c = 0;
  for (; v; v &= (uint8_t)(v - 1)) c++;
  return c;
}
uint8_t runFromLeft(uint8_t m) {
  uint8_t n = 0;
  while (n < 8 && (m & (1u << n))) n++;
  return n;
}
uint8_t runFromRight(uint8_t m) {
  uint8_t n = 0;
  while (n < 8 && (m & (0x80u >> n))) n++;
  return n;
}
// Lock pattern for turns: centre white, narrow, and BOTH edge sensors black. A box edge or a
// crossbar always produces a white run touching an edge sensor, so it can never lock a turn.
bool onLineNarrow() {
  return (smask & cfg::CENTER_LOCK) && swhite <= cfg::lineMaxBits && !(smask & cfg::EDGE_BITS);
}
bool straightSeen() { return (smask & cfg::CENTER_WIDE) && swhite <= cfg::lineMaxBits; }
bool jumper(uint8_t pin) { return digitalRead(pin) == LOW; }
bool btnRaw() { return digitalRead(cfg::PIN_BUTTON) == LOW; }
void statusLed(bool on) { digitalWrite(cfg::PIN_STATUS_LED, on ? HIGH : LOW); }
void redLed(bool on) { digitalWrite(cfg::PIN_RED_LED, on ? HIGH : LOW); }

int freeRam() {
#if defined(__AVR__)
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
#else
  return -1;
#endif
}

// Non-blocking diagnostics: a line is printed only if it fits in the TX buffer now.
bool logRoom(uint8_t n) {
  if (Serial.availableForWrite() >= n) return true;
  logDrops++;
  return false;
}

// ============================================================================
// Motors (TB6612FNG). PWM low with a direction set = short brake, which helps stopping.
// ============================================================================
void motorOut(int16_t v, uint8_t pwmPin, uint8_t in1, uint8_t in2, int8_t& cache) {
  const int8_t d = v > 0 ? 1 : (v < 0 ? -1 : 0);
  if (d != cache) {
    digitalWrite(in1, d >= 0 ? HIGH : LOW);  // d == 0 -> IN1 = IN2 = HIGH = short brake
    digitalWrite(in2, d <= 0 ? HIGH : LOW);
    cache = d;
  }
  analogWrite(pwmPin, d == 0 ? 255 : (v > 0 ? v : -v));
}

void setMotors(int16_t l, int16_t r) {
  if (l > 255) l = 255;
  if (l < -255) l = -255;
  if (r > 255) r = 255;
  if (r < -255) r = -255;
  mL = l;
  mR = r;
  motorOut((int16_t)(l * cfg::leftSign), cfg::PIN_PWMA, cfg::PIN_AIN1, cfg::PIN_AIN2, dirL);
  motorOut((int16_t)(r * cfg::rightSign), cfg::PIN_PWMB, cfg::PIN_BIN1, cfg::PIN_BIN2, dirR);
}

inline int16_t effDuty(int16_t v) {
  const int16_t a = v < 0 ? (int16_t)-v : v;
  if (a <= cfg::pwmDeadband) return 0;
  return v < 0 ? (int16_t)(cfg::pwmDeadband - a) : (int16_t)(a - cfg::pwmDeadband);
}

// ============================================================================
// Sensors
// ============================================================================
uint16_t readRaw(uint8_t i) {
  const uint8_t ch = cfg::reverseArray ? (uint8_t)(cfg::NUM_SENSORS - 1 - i) : i;
  return (uint16_t)analogRead(A0 + ch);
}

void computeGains() {
  for (uint8_t i = 0; i < cfg::NUM_SENSORS; i++) {
    const int16_t span = (int16_t)gCal.white[i] - (int16_t)gCal.black[i];
    gGain[i] = span == 0 ? 0 : (int16_t)((255L * 256L) / span);  // negative span = inverted polarity
  }
}

void readSensors() {
  uint32_t num = 0;
  uint16_t den = 0;
  uint8_t m = smask;
  for (uint8_t i = 0; i < cfg::NUM_SENSORS; i++) {
    const int16_t raw = (int16_t)readRaw(i);
    int32_t n = ((int32_t)(raw - (int16_t)gCal.black[i]) * gGain[i]) >> 8;
    if (n < 0) n = 0;
    if (n > 255) n = 255;
    const uint8_t v = (uint8_t)n;
    sv[i] = v;
    if (v >= cfg::whiteOn) m = (uint8_t)(m | (1u << i));
    else if (v <= cfg::whiteOff) m = (uint8_t)(m & ~(1u << i));
    if (v > cfg::noiseFloor) {
      const uint8_t w = (uint8_t)(v - cfg::noiseFloor);
      num += (uint32_t)w * i;
      den = (uint16_t)(den + w);
    }
  }
  smask = m;
  swhite = popcount8(m);
  if (den >= cfg::lineSeenMin) {
    linePos = (int16_t)((int32_t)(num * 1000UL / den) - 3500);
  } else if (linePos > cfg::lostEdgePos) {
    linePos = 3500;  // keep steering hard toward where the line was last seen
  } else if (linePos < -cfg::lostEdgePos) {
    linePos = -3500;
  }
}

// ============================================================================
// EEPROM map mirror (non-blocking)
// ============================================================================
void mapChanged() {
  gMapCrc = crc16(reinterpret_cast<const uint8_t*>(&gMap.data()), sizeof(MapData));
  gMirrorDirty = true;
  gMirrorWrote = true;  // force at least one more full compare pass
  gMapOk = true;
}

void mirrorStep() {
  if (!gMirrorDirty || !eeprom_is_ready()) return;
  const uint16_t total = sizeof(MapData) + 2;
  const uint8_t* m = reinterpret_cast<const uint8_t*>(&gMap.data());
  for (uint8_t k = 0; k < 16; k++) {
    if (gMirrorPos >= total) {
      gMirrorPos = 0;
      if (!gMirrorWrote) {
        gMirrorDirty = false;
        return;
      }
      gMirrorWrote = false;
    }
    const uint16_t i = gMirrorPos++;
    const uint8_t v = i < sizeof(MapData) ? m[i] : (uint8_t)(gMapCrc >> (8 * (i - sizeof(MapData))));
    if (EEPROM.read(EE_MAP + i) != v) {
      EEPROM.write(EE_MAP + i, v);  // starts a ~3.4 ms background write, returns immediately
      gMirrorWrote = true;
      return;
    }
  }
}

void flushMirror() {
  while (gMirrorDirty) mirrorStep();
}

void saveRun(bool dryActive) {
  gRun.magic = RUN_MAGIC;
  gRun.dryActive = dryActive ? 1 : 0;
  gRun.crc = blockCrc(gRun);
  eeWrite(EE_RUN, &gRun, sizeof gRun);
}

void saveRoute() {
  gRB.magic = ROUTE_MAGIC;
  gRB.crc = blockCrc(gRB);
  eeWrite(EE_ROUTE, &gRB, sizeof gRB);
  gRouteOk = true;
}

void saveCal() {
  gCal.magic = CAL_MAGIC;
  gCal.version = 1;
  gCal.crc = blockCrc(gCal);
  eeWrite(EE_CAL, &gCal, sizeof gCal);
}

void wipeRouteAndRun() {
  EEPROM.update(EE_ROUTE, 0);  // kill magic
  EEPROM.update(EE_MAP, 0);
  saveRun(false);
  gRouteOk = false;
  gMapOk = false;
  gRB.route.count = 0;
}

// ============================================================================
// 1 kHz control tick. Everything that drives the robot goes through here.
// ============================================================================
void background() { mirrorStep(); }

bool tick() {
  while ((uint16_t)((uint16_t)micros() - lastTickUs) < cfg::loopPeriodUs) background();
  const uint16_t now = (uint16_t)micros();
  uint16_t dt = (uint16_t)(now - lastTickUs);
  lastTickUs = now;
  if (dt > 4000) dt = 4000;
  // Odometry: average deadband-compensated duty of both wheels times elapsed time.
  const int32_t acc = (int32_t)((effDuty(mL) + effDuty(mR)) / 2) * dt + odoRem;
  odo += acc / 1000;
  odoRem = (int16_t)(acc % 1000);
  readSensors();
  if (btnRaw()) {
    if (++btnRunTicks >= cfg::abortPressTicks) aborted = true;
  } else {
    btnRunTicks = 0;
  }
  if (aborted) setMotors(0, 0);
  return !aborted;
}

bool waitTicks(uint16_t ms) {
  for (uint16_t i = 0; i < ms; i++)
    if (!tick()) return false;
  return true;
}

void commitSegment() {
  const int32_t d = odo - segMark;
  posX += dirDx(heading) * d;
  posY += dirDy(heading) * d;
  segMark = odo;
}

void resetPd() {
  for (uint8_t i = 0; i < 4; i++) errHist[i] = linePos;
}

void beginMotion() {
  aborted = false;
  btnRunTicks = 0;
  curBase = 0;
  sideCnt = lostCnt = 0;
  sideAccL = sideAccR = false;
  odo = 0;
  odoRem = 0;
  segMark = 0;
  suppressUntil = 0;
  lastTickUs = (uint16_t)micros();
  runStartMs = millis();
  tick();
  resetPd();
}

// PD with steering clamp. If base + correction would exceed 255, both wheels are shifted
// down together so the commanded *difference* (the steering) is preserved at high speed.
void pdDrive(int16_t target, const Gains& g) {
  if (target > curBase) {
    curBase = (int16_t)(curBase + cfg::accelPerTick);
    if (curBase > target) curBase = target;
  } else {
    curBase = target;
  }
  const int16_t e = linePos;
  const int16_t de = (int16_t)(e - errHist[errIdx]);  // derivative over 4 ticks: less ADC noise
  errHist[errIdx] = e;
  errIdx = (uint8_t)((errIdx + 1) & 3);
  int32_t c = ((int32_t)e * g.kp + (int32_t)de * g.kd) >> 8;
  if (c > cfg::maxSteer) c = cfg::maxSteer;
  if (c < -cfg::maxSteer) c = -cfg::maxSteer;
  int16_t l = (int16_t)(curBase + c), r = (int16_t)(curBase - c);
  const int16_t hi = l > r ? l : r;
  if (hi > 255) {
    l = (int16_t)(l - (hi - 255));
    r = (int16_t)(r - (hi - 255));
  }
  const int16_t lo = l < r ? l : r;
  if (lo < -cfg::maxReversePwm) {
    l = (int16_t)(l + (-cfg::maxReversePwm - lo));
    r = (int16_t)(r + (-cfg::maxReversePwm - lo));
  }
  setMotors(l, r);
}

// Two-sample confirmed events. Side flags are OR-ed over the confirmation window.
uint8_t detect() {
  const bool L = runFromLeft(smask) >= cfg::sideRunMin;
  const bool R = runFromRight(smask) >= cfg::sideRunMin;
  if ((L || R) && odo >= suppressUntil) {
    sideAccL = sideAccL || L;
    sideAccR = sideAccR || R;
    if (++sideCnt >= cfg::confirmSamples) {
      evL = sideAccL;
      evR = sideAccR;
      sideCnt = 0;
      sideAccL = sideAccR = false;
      return EV_SIDE;
    }
  } else {
    sideCnt = 0;
    sideAccL = sideAccR = false;
  }
  if (smask == 0) {
    if (++lostCnt >= cfg::confirmSamples) {
      lostCnt = 0;
      return EV_LOST;
    }
  } else {
    lostCnt = 0;
  }
  return EV_NONE;
}

uint8_t followStep(int16_t base, const Gains& g) {
  if (!tick()) return EV_ABORT;
  const uint8_t ev = detect();
  if (ev == EV_NONE) pdDrive(base, g);
  return ev;
}

// ============================================================================
// Motion primitives
// ============================================================================
struct Probe {
  bool L, R, S, finish;
};

// Drive the axle onto the junction centre (probeMm), OR-ing side flags, then look ahead
// for a straight continuation. Wide white that persists past a crossbar = finish box.
bool probe(Probe& p, bool allowFinish, int16_t pwm) {
  p.L = evL;
  p.R = evR;
  p.S = false;
  p.finish = false;
  const int32_t target = odo + dutyFromMm(cfg::probeMm);
  const uint32_t t0 = millis();
  const Gains g = {cfg::probeKp, cfg::probeKd};
  bool wasWide = false;
  int32_t wideOdo = 0;
  uint32_t wideMs = 0;
  for (;;) {
    if (!tick()) return false;
    const bool wide = swhite >= cfg::wideMinBits;
    if (wide) {
      if (!wasWide) {
        wasWide = true;
        wideOdo = odo;
        wideMs = millis();
      }
      if (allowFinish && odo - wideOdo >= dutyFromMm(cfg::finishConfirmMm) &&
          millis() - wideMs >= cfg::finishMs) {
        p.finish = true;
        return true;
      }
    } else {
      wasWide = false;
    }
    if (runFromLeft(smask) >= cfg::sideRunMin) p.L = true;
    if (runFromRight(smask) >= cfg::sideRunMin) p.R = true;
    const uint32_t el = millis() - t0;
    if (!wide && (odo >= target || el >= cfg::probeMs)) break;
    if (el >= 3UL * cfg::probeMs) break;  // stalled in a wide area: give up probing
    if (!wide && straightSeen()) {
      pdDrive(pwm, g);
    } else {
      curBase = pwm;
      setMotors(pwm, pwm);
    }
  }
  setMotors(0, 0);
  if (!waitTicks(cfg::junctionSettleMs)) return false;
  p.S = straightSeen();
  return true;
}

// Spin in place. dir: -1 = left (CCW), +1 = right (CW). Counts rising edges of the centre
// "narrow line" pattern after a blind window; stops on the `crossings`-th line once the
// minimum turn time has passed, then counter-pulses to kill rotational momentum.
bool pivot(int8_t dir, uint8_t crossings, uint16_t minMs) {
  const int16_t p = cfg::turnPwm;
  bool on = onLineNarrow();
  uint8_t count = 0;
  const uint32_t t0 = millis();
  setMotors((int16_t)(dir * p), (int16_t)(-dir * p));
  for (;;) {
    if (!tick()) return false;
    const uint32_t el = millis() - t0;
    const bool now = onLineNarrow();
    if (now && !on && el >= cfg::turnBlindMs) count++;
    on = now;
    if (count >= crossings && on && el >= minMs) break;
    if (el >= cfg::turnTimeoutMs) {
      setMotors(0, 0);
      gFault = F_TURN;
      return false;
    }
  }
  setMotors((int16_t)(-dir * cfg::turnBrakePwm), (int16_t)(dir * cfg::turnBrakePwm));
  if (!waitTicks(cfg::turnBrakeMs)) return false;
  setMotors(0, 0);
  curBase = 0;
  resetPd();
  suppressUntil = odo + dutyFromMm(cfg::postTurnSuppressMm);
  return true;
}

// Execute a relative move at a junction whose relative exits were (L, R) on arrival.
bool turnRel(uint8_t move, bool L, bool R) {
  switch (move) {
    case MOVE_STRAIGHT:
      suppressUntil = odo + dutyFromMm(cfg::postTurnSuppressMm);
      resetPd();
      return true;
    case MOVE_LEFT:
      return pivot(-1, 1, cfg::quarterMinMs);
    case MOVE_RIGHT:
      return pivot(+1, 1, cfg::quarterMinMs);
    default:  // MOVE_BACK: spin toward a side without a branch so only the back line is crossed
      if (!L) return pivot(-1, 1, cfg::backMinMs);
      if (!R) return pivot(+1, 1, cfg::backMinMs);
      return pivot(-1, 2, cfg::backMinMs);
  }
}

// Replay arc: the inner/outer wheel speed ratio is derived from the detection geometry
// (Settings.h arcInnerQ8) so the axle sweeps a quarter circle onto the new branch.
bool arcTurn(int8_t dir) {
  const int16_t outer = cfg::arcOuterPwm;
  const int16_t inner =
      (int16_t)(cfg::pwmDeadband + (((int32_t)(outer - cfg::pwmDeadband) * cfg::arcInnerQ8) >> 8));
  const int16_t l = dir > 0 ? outer : inner, r = dir > 0 ? inner : outer;
  const uint32_t t0 = millis();
  setMotors(l, r);
  for (;;) {
    if (!tick()) return false;
    const uint32_t el = millis() - t0;
    if (el >= cfg::arcMinMs && onLineNarrow()) break;
    if (el >= cfg::arcTimeoutMs) return pivot(dir, 1, 0);  // missed the branch: search for it
  }
  curBase = (int16_t)((outer + inner) / 2);
  resetPd();
  suppressUntil = odo + dutyFromMm(cfg::postTurnSuppressMm);
  return true;
}

bool driveStraightMm(int16_t pwm, int16_t mm) {  // signed: negative mm = reverse
  const int32_t target = odo + dutyFromMm(mm);
  const uint32_t t0 = millis();
  for (;;) {
    if (!tick()) return false;
    if (mm >= 0 ? odo >= target : odo <= target) break;
    if (millis() - t0 > 4000UL) break;
    setMotors(pwm, pwm);
  }
  setMotors(0, 0);
  return true;
}

// Slid off the line sideways: spin toward the side it was last seen.
bool recoverLine() {
  const int8_t dir = linePos < 0 ? -1 : 1;
  const uint32_t t0 = millis();
  for (;;) {
    setMotors((int16_t)(dir * cfg::recoverPwm), (int16_t)(-dir * cfg::recoverPwm));
    if (!tick()) return false;
    if (smask & cfg::CENTER_WIDE) {
      setMotors(0, 0);
      resetPd();
      return true;
    }
    if (millis() - t0 >= cfg::recoverMs) {
      setMotors(0, 0);
      gFault = F_LOST;
      return false;
    }
  }
}

// Line vanished. Returns 0 = abort/fault, 1 = keep following (seam / recovered), 2 = dead end.
uint8_t handleLost() {
  if (linePos > cfg::lostEdgePos || linePos < -cfg::lostEdgePos) return recoverLine() ? 1 : 0;
  // Centred when lost: line ended. Creep ~3 cm; tape seams/gaps are shorter than that.
  const int32_t target = odo + dutyFromMm(cfg::deadEndMm);
  for (;;) {
    setMotors(cfg::probePwm, cfg::probePwm);
    if (!tick()) return 0;
    if (smask & cfg::CENTER_WIDE) {
      resetPd();
      return 1;
    }
    if (odo >= target) break;
  }
  setMotors(0, 0);
  return waitTicks(cfg::junctionSettleMs) ? 2 : 0;
}

void park() {
  redLed(true);
  driveStraightMm(cfg::finishPwm, (int16_t)(cfg::finishTravelCm * 10));
  setMotors(0, 0);
}

// ============================================================================
// Diagnostics
// ============================================================================
const char MOVE_CH[] = "SRBLF";
const char DIR_CH[] = "NESW";

void printExits(uint8_t exits) {
  for (uint8_t d = 0; d < 4; d++)
    if (exits & dbit(d)) Serial.print(DIR_CH[d]);
}

void logJunction(const Arrival& a, uint16_t legCm) {
  if (!logRoom(56)) return;
  Serial.print(F("J n="));
  Serial.print(a.node);
  Serial.print(a.created ? '+' : '=');
  Serial.print(F(" cm="));
  Serial.print(legCm);
  Serial.print(F(" xy="));
  Serial.print(a.x);
  Serial.print(',');
  Serial.print(a.y);
  Serial.print(F(" exits="));
  printExits(gMap.node(a.node).exits);
  Serial.print(F(" move="));
  Serial.println(MOVE_CH[a.move > 4 ? 4 : a.move]);
}

void printRoute() {  // only while stopped (may block)
  const Route& r = gRB.route;
  Serial.print(F("ROUTE steps="));
  Serial.print(r.count);
  if (gMap.lastRouteCost() != COST_INF) {  // only known right after planning
    Serial.print(F(" cost="));
    Serial.print(gMap.lastRouteCost());
  }
  Serial.println();
  for (uint8_t i = 0; i < r.count; i++) {
    Serial.print(' ');
    Serial.print(MOVE_CH[stepMove(r.steps[i])]);
    Serial.print(r.steps[i].cm);
    if (stepBends(r.steps[i])) {
      Serial.print('b');
      Serial.print(stepBends(r.steps[i]));
    }
  }
  Serial.println();
}

void printMap() {
  Serial.print(F("MAP nodes="));
  Serial.print(gMap.nodeCount());
  Serial.print(F(" edges="));
  Serial.print(gMap.edgeCount());
  Serial.print(F(" finish="));
  Serial.println(gMap.finishNode());
  for (uint8_t i = 0; i < gMap.nodeCount(); i++) {
    const Node& n = gMap.node(i);
    Serial.print(i);
    Serial.print(F(": "));
    Serial.print(n.x);
    Serial.print(',');
    Serial.print(n.y);
    Serial.print(F(" ex="));
    printExits(n.exits);
    Serial.print(F(" dead="));
    printExits(n.flags);
    Serial.println();
  }
}

// ============================================================================
// Dry Run (explore + map + plan + save)
// ============================================================================
MapTuning makeTuning() {
  MapTuning t;
  t.turnCostCm[MOVE_STRAIGHT] = cfg::turnCostStraightCm;
  t.turnCostCm[MOVE_RIGHT] = cfg::turnCostSideCm;
  t.turnCostCm[MOVE_BACK] = cfg::turnCostBackCm;
  t.turnCostCm[MOVE_LEFT] = cfg::turnCostSideCm;
  t.bendCostCm = cfg::bendCostCm;
  t.tolMinCm = cfg::tolMinCm;
  t.tolMaxCm = cfg::tolMaxCm;
  t.driftPct = cfg::odometryDriftPct;
  for (uint8_t i = 0; i < 3; i++) t.prefer[i] = cfg::explorePrefer[i];
  t.pruneMarginCm = cfg::pruneMarginCm;
  return t;
}

uint8_t fail() { return aborted ? RES_ABORT : RES_FAULT; }

uint8_t finishDry() {
  park();
  if (!gMap.buildRoute(gRB.route)) {
    gFault = F_ROUTE;
    return RES_FAULT;
  }
  saveRoute();
  flushMirror();
  saveRun(false);
  Serial.println(F("FINISH dry run"));
  printRoute();
  return RES_DONE;
}

uint8_t runDry(bool resume) {
  const bool explore = jumper(cfg::PIN_EXPLORE);
  if (!resume) gMap.reset();
  else gMap.markResume();  // the corridor we were on has an unknown length now
  mapChanged();
  saveRun(true);
  beginMotion();
  const Node& c = gMap.node(gMap.curNode());
  posX = (int32_t)c.x * cfg::dutyMsPerCm;
  posY = (int32_t)c.y * cfg::dutyMsPerCm;
  heading = resume ? gMap.departDir() : (uint8_t)DIR_N;
  if (resume && (gMap.data().h.state & ST_RETURNING)) heading = opposite(gMap.departDir());
  int32_t legMark = odo, snapMark = odo;
  uint8_t legBends = 0;
  uint16_t legBendPos[7];  // corner distances from the leg start (cm)
  const Gains g = {cfg::exploreKp, cfg::exploreKd};
  Serial.println(resume ? F("DRY resume") : F("DRY start"));

  for (;;) {
    const uint8_t ev = followStep(cfg::explorePwm, g);
    if (ev == EV_NONE) continue;
    if (ev == EV_ABORT) return RES_ABORT;

    if (ev == EV_LOST) {
      const uint8_t r = handleLost();
      if (r == 0) return fail();
      if (r == 1) continue;
      // Dead end: mark it and U-turn; the way back leads to the junction we left.
      gMap.arriveDeadEnd();
      mapChanged();
      if (logRoom(16)) Serial.println(F("DEAD END"));
      if (!pivot(-1, 1, cfg::backMinMs)) return fail();
      commitSegment();
      heading = opposite(heading);
      legBends = 0;
      continue;
    }

    // EV_SIDE: something branches off. Centre the axle on it and look.
    Probe p;
    if (!probe(p, true, cfg::probePwm)) return fail();
    commitSegment();
    const int16_t xCm = cmFromDuty(posX), yCm = cmFromDuty(posY);
    const uint16_t legCm = (uint16_t)cmFromDuty(odo - legMark);
    const bool keep = explore && (millis() - runStartMs < cfg::exploreBudgetMs);

    if (p.finish) {
      const Arrival a = gMap.arriveFinish(xCm, yCm, heading, legCm, legBends, legBendPos, keep);
      mapChanged();
      logJunction(a, legCm);
      if (a.status != ARR_OK) {
        gFault = F_MAP_FULL;
        return RES_FAULT;
      }
      if (a.move == MOVE_FINISH) return finishDry();
      // EXPLORE: U-turn right here. The axle is just inside the box, so after 180 degrees the
      // bar sits ~6 cm back on the entry corridor, in front of the last junction even when the
      // box is close to it. The edge-black lock rule ignores the box edge during the sweep.
      if (!pivot(-1, 1, cfg::backMinMs)) return fail();
      heading = a.heading;
      segMark = odo;
      legMark = odo;
      legBends = 0;
      continue;
    }

    // Forced 90-degree corner: part of the corridor, not a node. The 8th corner on one leg is
    // recorded as a 2-exit node instead, so the 3-bit corner count in the map never overflows.
    if (!p.S && p.L != p.R && legBends < 7) {
      if (!pivot(p.L ? -1 : 1, 1, cfg::quarterMinMs)) return fail();
      heading = absDir(heading, p.L ? MOVE_LEFT : MOVE_RIGHT);
      segMark = odo;
      legBendPos[legBends++] = (uint16_t)cmFromDuty(odo - legMark);
      continue;
    }
    if (!p.L && !p.R) continue;  // side flicker only; keep following (EV_LOST handles a gap)

    const uint8_t rel = (uint8_t)((p.S ? dbit(MOVE_STRAIGHT) : 0) | (p.L ? dbit(MOVE_LEFT) : 0) |
                                  (p.R ? dbit(MOVE_RIGHT) : 0));
    const Arrival a = gMap.arriveJunction(xCm, yCm, heading, rel, legCm, legBends, legBendPos,
                                          (uint16_t)cmFromDuty(odo - snapMark), keep);
    mapChanged();
    logJunction(a, legCm);
    if (a.status != ARR_OK) {
      gFault = a.status == ARR_MAP_FULL ? F_MAP_FULL : F_EXHAUSTED;
      return RES_FAULT;
    }
    if (a.move == MOVE_FINISH) return finishDry();
    if (a.snapped) {  // loop closure / known node: remove accumulated odometry drift
      posX = (int32_t)a.x * cfg::dutyMsPerCm;
      posY = (int32_t)a.y * cfg::dutyMsPerCm;
      snapMark = odo;
    }
    statusLed((a.node & 1) != 0);
    if (!turnRel(a.move, p.L, p.R)) return fail();
    heading = a.heading;
    segMark = odo;
    legMark = odo;
    legBends = 0;
  }
}

// ============================================================================
// Replay (Actual Run)
// ============================================================================
// Linear look-ahead braking: full speed until brakeLeadCm + brakeEndCm before the junction,
// entry speed for the last brakeEndCm.
int16_t brakeProfile(int16_t remainCm, int16_t vMax, int16_t vEnd) {
  if (remainCm <= cfg::brakeEndCm) return vEnd;
  const int16_t into = (int16_t)(remainCm - cfg::brakeEndCm);
  if (into >= cfg::brakeLeadCm) return vMax;
  return (int16_t)(vEnd + (int32_t)(vMax - vEnd) * into / cfg::brakeLeadCm);
}

// Returns how the leg odometer must be shifted after the turn (mm the axle already is past
// the node centre), so look-ahead braking stays referenced to node centres as in the Dry Run.
// roomCm: distance from this turn to the next corner / junction / box edge. An arc leaves the
// axle R past the turn and the bar a sensor lead beyond that; the lock needs plain line there,
// so short gaps (e.g. a junction right before the finish box) use probe-and-pivot instead.
bool replayTurn(uint8_t move, bool safe, int16_t vSafeMax, int16_t roomCm, int16_t& legOffsetMm) {
  const bool wantL = move == MOVE_LEFT, wantR = move == MOVE_RIGHT;
  // Too fast for the geometric arc (odometry ran short): take the robust probe-and-pivot.
  const bool slowEnough = curBase <= vSafeMax;
  if (!safe && cfg::useArcTurns && slowEnough && roomCm >= cfg::arcMinRoomCm &&
      ((wantL && evL) || (wantR && evR))) {
    legOffsetMm = (int16_t)cfg::arcRadiusMm;
    return arcTurn(wantL ? -1 : 1);
  }
  legOffsetMm = 0;
  Probe p;
  if (!probe(p, false, cfg::probePwm)) return false;
  return turnRel(move, p.L, p.R);
}

uint8_t runReplay() {
  const bool safe = jumper(cfg::PIN_SAFE);
  const int16_t vMax = safe ? cfg::safeStraightPwm : cfg::replayStraightPwm;
  const int16_t vBend = safe ? cfg::safeBendPwm : cfg::replayBendPwm;
  const int16_t vTurn = safe ? cfg::safeApproachPwm : cfg::replayApproachPwm;
  const int16_t vPass = safe ? cfg::safeBendPwm : cfg::replayPassPwm;
  const int16_t vArcMax = (int16_t)(vTurn + cfg::arcSpeedSlackPwm);
  const Gains g = safe ? Gains{cfg::exploreKp, cfg::exploreKd} : Gains{cfg::replayKp, cfg::replayKd};
  const Route& r = gRB.route;
  if (r.count == 0) {
    gFault = F_ROUTE;
    return RES_FAULT;
  }
  Serial.println(safe ? F("REPLAY safe") : F("REPLAY"));
  beginMotion();
  uint8_t bendIdx = 0;          // index into r.bendPos2 (corners in driving order)
  // Recorded corner position (cm from its leg start) or -1 if unknown.
  auto cornerAt = [&r](uint8_t k) -> int16_t {
    return (k < r.bendTotal && r.bendPos2[k] != BEND_UNKNOWN) ? (int16_t)(r.bendPos2[k] * 2) : (int16_t)-1;
  };
  int16_t carryMm = 0;          // axle position relative to the node centre at leg start
  for (uint8_t i = 0; i < r.count; i++) {
    const int16_t legCm = (int16_t)r.steps[i].cm;
    uint8_t bendsLeft = stepBends(r.steps[i]);
    const uint8_t next = (i + 1 < r.count) ? stepMove(r.steps[i + 1]) : (uint8_t)MOVE_FINISH;
    int32_t mark = odo - dutyFromMm(carryMm);
    for (bool legDone = false; !legDone;) {
      const int16_t done = cmFromDuty(odo - mark);
      int16_t v;
      if (bendsLeft) {
        const uint8_t p2 = (r.bendTotal && bendIdx < r.bendTotal) ? r.bendPos2[bendIdx] : BEND_UNKNOWN;
        if (p2 == BEND_UNKNOWN) {
          v = vBend;  // corner position not recorded: cruise at corner-safe speed
        } else {
          const int16_t at = (int16_t)(p2 * 2);
          v = brakeProfile((int16_t)(at - at * cfg::replayMarginPct / 100 - done), vMax, vTurn);
        }
      } else if (next == MOVE_FINISH) {
        v = vBend;  // the box is long; arrive at a speed where the finish read is clean
      } else {
        v = brakeProfile((int16_t)(legCm - legCm * cfg::replayMarginPct / 100 - done), vMax,
                         next == MOVE_STRAIGHT ? vPass : vTurn);
      }
      const uint8_t ev = followStep(v, g);
      if (ev == EV_NONE) continue;
      if (ev == EV_ABORT) return RES_ABORT;
      if (ev == EV_LOST) {
        const uint8_t lr = handleLost();
        if (lr == 1) continue;
        if (lr == 2) gFault = F_DESYNC;  // a dead end is never on the optimal route
        return fail();
      }
      // EV_SIDE
      if (bendsLeft && evL != evR) {  // expected forced corner
        const int16_t here = cornerAt(bendIdx);
        const int16_t after = bendsLeft > 1 ? cornerAt((uint8_t)(bendIdx + 1)) : legCm;
        const int16_t room = (here < 0 || after < 0) ? (int16_t)0 : (int16_t)(after - here);
        int16_t off = 0;
        if (!replayTurn(evL ? MOVE_LEFT : MOVE_RIGHT, safe, vArcMax, room, off)) return fail();
        // An arc cuts the corner: the axle path is R(2 - pi/2) shorter than centre-to-centre.
        if (off) mark -= dutyFromMm((int16_t)(cfg::arcRadiusMm * 0.43f));
        bendsLeft--;
        bendIdx++;
        continue;
      }
      if (next == MOVE_FINISH) {
        Probe p;
        if (!probe(p, true, vTurn)) return fail();
        if (p.finish) {
          park();
          Serial.println(F("FINISH replay"));
          return RES_DONE;
        }
        continue;  // not the box after all
      }
      if (bendsLeft) {
        if (logRoom(12)) Serial.println(F("DESYNC"));
        bendIdx = (uint8_t)(bendIdx + bendsLeft);
      }
      if (next == MOVE_STRAIGHT) {
        suppressUntil = odo + dutyFromMm(cfg::passMm);  // roll through the crossbar
        carryMm = (int16_t)-cfg::probeMm;  // axle is still ~8 cm before the node centre
      } else {
        const RouteStep& nx = r.steps[i + 1];
        const int16_t room = stepBends(nx) ? cornerAt(bendIdx) : (int16_t)nx.cm;
        if (!replayTurn(next, safe, vArcMax, room, carryMm)) return fail();
      }
      legDone = true;
    }
  }
  gFault = F_DESYNC;
  return RES_FAULT;
}

// ============================================================================
// Calibration
// ============================================================================
enum : uint8_t { UI_IDLE, UI_CAL_WHITE, UI_CAL_BLACK, UI_FAULT };
uint8_t ui;
bool whiteTaken;

void sampleInto(uint16_t* dst) {
  for (uint8_t i = 0; i < cfg::NUM_SENSORS; i++) {
    uint32_t s = 0;
    for (uint8_t k = 0; k < cfg::calSamples; k++) s += readRaw(i);
    dst[i] = (uint16_t)(s / cfg::calSamples);
  }
}

// Accepts either polarity per channel (white may read lower OR higher than black).
bool finalizeCal() {
  bool ok = true;
  for (uint8_t i = 0; i < cfg::NUM_SENSORS; i++) {
    const int16_t c = (int16_t)gCal.white[i] - (int16_t)gCal.black[i];
    const uint16_t ac = (uint16_t)(c < 0 ? -c : c);
    Serial.print(F("CAL "));
    Serial.print(i);
    Serial.print(F(" w="));
    Serial.print(gCal.white[i]);
    Serial.print(F(" b="));
    Serial.print(gCal.black[i]);
    Serial.print(F(" contrast="));
    Serial.print(ac);
    Serial.println(ac >= cfg::minContrast ? F(" ok") : F(" LOW"));
    if (ac < cfg::minContrast) ok = false;
  }
  if (!ok) return false;
  computeGains();
  saveCal();
  gCalOk = true;
  return true;
}

void startCal() {
  ui = UI_CAL_WHITE;
  whiteTaken = false;
  Serial.println(F("CAL: strip over WHITE, tap D2 or send 'w'"));
}

void calWhite() {
  sampleInto(gCal.white);
  whiteTaken = true;
  ui = UI_CAL_BLACK;
  Serial.println(F("CAL: strip over BLACK, tap D2 or send 'b'"));
}

void calBlack() {
  if (!whiteTaken) {
    startCal();
    return;
  }
  sampleInto(gCal.black);
  if (finalizeCal()) {
    ui = UI_IDLE;
    Serial.println(F("CAL saved"));
  } else {
    gFault = F_CONTRAST;
    ui = UI_FAULT;
    Serial.println(F("CAL rejected: low contrast (check height / wiring)"));
  }
}

// ============================================================================
// UI: button, LEDs, run dispatch
// ============================================================================
enum : uint8_t { BTN_NONE, BTN_TAP, BTN_RECAL, BTN_WIPE };
bool bRaw, bStable;
uint32_t bEdgeMs, bPressMs;
bool pendingTap;
uint32_t tapMs;
uint32_t lastDiagMs;
bool diagStream = true;

uint8_t pollButton(uint32_t now) {
  const bool r = btnRaw();
  if (r != bRaw) {
    bRaw = r;
    bEdgeMs = now;
  }
  if (now - bEdgeMs < cfg::debounceMs || r == bStable) return BTN_NONE;
  bStable = r;
  if (r) {
    bPressMs = now;
    return BTN_NONE;
  }
  const uint32_t held = now - bPressMs;
  if (held >= cfg::holdWipeMs) return BTN_WIPE;
  if (held >= cfg::holdRecalMs) return BTN_RECAL;
  return BTN_TAP;
}

bool interrupted() { return gRun.dryActive && gMapOk; }

void updateLed(uint32_t now) {
  bool on;
  if (bStable) {  // hold feedback
    const uint32_t held = now - bPressMs;
    on = held >= cfg::holdRecalMs && held < cfg::holdWipeMs;
  } else if (ui == UI_CAL_WHITE) {
    on = (now % 1000) < 100;
  } else if (ui == UI_CAL_BLACK) {
    const uint16_t p = (uint16_t)(now % 1000);
    on = p < 100 || (p >= 250 && p < 350);
  } else if (ui == UI_FAULT) {
    on = (now / 50) & 1;
  } else if (interrupted()) {
    on = (now / 125) & 1;
  } else if (gRouteOk) {
    on = true;
  } else {
    on = (now / 500) & 1;
  }
  statusLed(on);
}

enum : uint8_t { RUN_FRESH, RUN_RESUME, RUN_REPLAY };

void startRun(uint8_t kind) {
  statusLed(false);
  redLed(false);
  delay(cfg::startDelayMs);
  gFault = F_NONE;
  uint8_t res;
  if (kind == RUN_REPLAY) {
    res = runReplay();
  } else {
    gRun.dryActive = 1;
    res = runDry(kind == RUN_RESUME);
  }
  setMotors(0, 0);
  if (kind != RUN_REPLAY) gRun.dryActive = res == RES_DONE ? 0 : 1;
  flushMirror();
  if (res == RES_FAULT) {
    ui = UI_FAULT;
    Serial.print(F("FAULT code="));
    Serial.println(gFault);
  } else {
    ui = UI_IDLE;
    if (res == RES_ABORT) Serial.println(F("ABORTED"));
  }
  Serial.print(F("log drops="));
  Serial.println(logDrops);
  // Swallow the abort press so its release is not read as a new tap.
  while (btnRaw()) delay(1);
  delay(cfg::debounceMs);
  bRaw = bStable = false;
  bEdgeMs = millis();
}

void onTap(uint32_t now) {
  switch (ui) {
    case UI_CAL_WHITE:
      calWhite();
      return;
    case UI_CAL_BLACK:
      calBlack();
      return;
    case UI_FAULT:
      gFault = F_NONE;
      if (!gCalOk) startCal();
      else ui = UI_IDLE;
      return;
    default:
      break;
  }
  if (interrupted()) {
    if (pendingTap && now - tapMs <= cfg::doubleTapMs) {
      pendingTap = false;
      startRun(RUN_FRESH);
    } else {
      pendingTap = true;
      tapMs = now;
    }
    return;
  }
  startRun(gRouteOk ? RUN_REPLAY : RUN_FRESH);
}

void serialCommands() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == 'w') {
      if (ui != UI_CAL_WHITE && ui != UI_CAL_BLACK) startCal();
      calWhite();
    } else if (c == 'b') {
      calBlack();
    } else if (c == 's') {
      diagStream = !diagStream;
    } else if (c == 'r') {
      printRoute();
    } else if (c == 'm') {
      printMap();
    }
  }
}

void idleDiag(uint32_t now) {
  if (!diagStream || now - lastDiagMs < cfg::diagPeriodMs) return;
  lastDiagMs = now;
  if (!logRoom(62)) return;
  Serial.print(gCalOk ? F("S") : F("RAW"));
  for (uint8_t i = 0; i < cfg::NUM_SENSORS; i++) {
    Serial.print(' ');
    if (gCalOk) Serial.print(sv[i]);
    else Serial.print(readRaw(i));
  }
  if (gCalOk) {
    Serial.print(F(" m="));
    Serial.print(smask, HEX);
    Serial.print(F(" p="));
    Serial.print(linePos);
  }
  Serial.println();
}

}  // namespace

// ============================================================================
// Entry points
// ============================================================================
void robotSetup() {
  pinMode(cfg::PIN_STBY, OUTPUT);
  pinMode(cfg::PIN_AIN1, OUTPUT);
  pinMode(cfg::PIN_AIN2, OUTPUT);
  pinMode(cfg::PIN_BIN1, OUTPUT);
  pinMode(cfg::PIN_BIN2, OUTPUT);
  pinMode(cfg::PIN_PWMA, OUTPUT);
  pinMode(cfg::PIN_PWMB, OUTPUT);
  pinMode(cfg::PIN_BUTTON, INPUT_PULLUP);
  pinMode(cfg::PIN_SAFE, INPUT_PULLUP);
  pinMode(cfg::PIN_EXPLORE, INPUT_PULLUP);
  pinMode(cfg::PIN_RED_LED, OUTPUT);
  pinMode(cfg::PIN_STATUS_LED, OUTPUT);
  setMotors(0, 0);
  digitalWrite(cfg::PIN_STBY, HIGH);
  redLed(false);
#if defined(ADCSRA)
  ADCSRA = (uint8_t)((ADCSRA & ~0x07) | 0x05);  // ADC clock 16 MHz / 32 = 500 kHz (~26 us/read)
#endif
  Serial.begin(cfg::serialBaud);
  gMap.begin(makeTuning());

  eeRead(EE_CAL, &gCal, sizeof gCal);
  gCalOk = gCal.magic == CAL_MAGIC && gCal.crc == blockCrc(gCal);
  if (gCalOk) computeGains();
  eeRead(EE_RUN, &gRun, sizeof gRun);
  if (gRun.magic != RUN_MAGIC || gRun.crc != blockCrc(gRun)) gRun.dryActive = 0;
  eeRead(EE_ROUTE, &gRB, sizeof gRB);
  gRouteOk = gRB.magic == ROUTE_MAGIC && gRB.crc == blockCrc(gRB) && gRB.route.count > 0 &&
             gRB.route.count <= MAX_ROUTE;
  if (!gRouteOk) gRB.route.count = 0;
  eeRead(EE_MAP, &gMap.data(), sizeof(MapData));
  uint8_t c[2];
  eeRead(EE_MAP_CRC, c, 2);
  gMapCrc = (uint16_t)(c[0] | (c[1] << 8));
  gMapOk = gMapCrc == crc16(reinterpret_cast<const uint8_t*>(&gMap.data()), sizeof(MapData)) &&
           gMap.validate();
  if (!gMapOk) gMap.reset();

  Serial.print(F("Meshmerize cal="));
  Serial.print(gCalOk);
  Serial.print(F(" route="));
  Serial.print(gRB.route.count);
  Serial.print(F(" map="));
  Serial.print(gMapOk);
  Serial.print(F(" dryActive="));
  Serial.print(gRun.dryActive);
  Serial.print(F(" eeprom="));
  Serial.print(EE_END);
  Serial.print(F(" freeRAM="));
  Serial.println(freeRam());
  if (freeRam() >= 0 && freeRam() < 200) Serial.println(F("WARN: SRAM headroom < 200 bytes"));
  Serial.print(F("dutyMsPerCm="));
  Serial.print(cfg::dutyMsPerCm);
  Serial.print(F(" pivot90Ms="));
  Serial.print(cfg::pivot90Ms);
  Serial.print(F(" arcMinMs="));
  Serial.println(cfg::arcMinMs);
  if (gRouteOk) printRoute();

  ui = gCalOk ? UI_IDLE : UI_CAL_WHITE;
  if (!gCalOk) {
    gFault = F_NO_CAL;
    startCal();
  }
  bEdgeMs = millis();
}

void robotLoop() {
  const uint32_t now = millis();
  background();
  if (gCalOk) readSensors();
  serialCommands();
  const uint8_t b = pollButton(now);
  if (b == BTN_WIPE) {
    pendingTap = false;
    wipeRouteAndRun();
    Serial.println(F("WIPED route + dry-run state"));
    startCal();
  } else if (b == BTN_RECAL) {
    pendingTap = false;
    startCal();
  } else if (b == BTN_TAP) {
    onTap(now);
  }
  if (pendingTap && millis() - tapMs > cfg::doubleTapMs) {
    pendingTap = false;
    startRun(RUN_RESUME);
  }
  updateLed(millis());
  idleDiag(millis());
}
