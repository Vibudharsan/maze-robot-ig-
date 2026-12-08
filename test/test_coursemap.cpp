// Desktop unit/simulation test for CourseMap (pure C++).
//   g++ -std=c++11 -Wall -Wextra -Werror -I../Meshmerize test_coursemap.cpp ../Meshmerize/CourseMap.cpp
// Simulates random grid mazes WITH loops, dead ends and forced corners, drives the explorer
// exactly like Robot.cpp does (relative exits, noisy open-loop odometry, pose snapping),
// then checks the saved route on the true maze against the true shortest path.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <queue>
#include <random>
#include <vector>

#include "CourseMap.h"

using namespace maze;

static int failures = 0;
static int gBendChecked = 0, gBendBad = 0;
#define CHECK(c, ...)                         \
  do {                                        \
    if (!(c)) {                               \
      failures++;                             \
      std::printf("FAIL %s:%d ", __FILE__, __LINE__); \
      std::printf(__VA_ARGS__);               \
      std::printf("\n");                      \
    }                                         \
  } while (0)

static const MapTuning kTuning = {{0, 4, 25, 4}, 2, 6, 25, 8, {MOVE_LEFT, MOVE_STRAIGHT, MOVE_RIGHT}, 5};

// ---------------------------------------------------------------------------
// True maze: grid points (x, y), x in [0,W), y in [0,H+2). Row 0 has only START at (0,0),
// connected north to (0,1). Row H+1 has only FINISH at (fx, H+1) connected south.
// ---------------------------------------------------------------------------
struct TrueMaze {
  int W, H;
  double sp;  // cm between grid points
  std::vector<unsigned char> e;  // exit bits per point
  int fx;
  int idx(int x, int y) const { return y * W + x; }
  bool in(int x, int y) const { return x >= 0 && x < W && y >= 0 && y < H + 2; }
  bool has(int x, int y, int d) const { return (e[idx(x, y)] >> d) & 1; }
  void link(int x, int y, int d) {
    const int nx = x + dirDx((uint8_t)d), ny = y + dirDy((uint8_t)d);
    e[idx(x, y)] |= (unsigned char)(1 << d);
    e[idx(nx, ny)] |= (unsigned char)(1 << opposite((uint8_t)d));
  }
};

static TrueMaze makeMaze(std::mt19937& rng, int W, int H, double loopProb) {
  TrueMaze m;
  m.W = W;
  m.H = H;
  m.sp = 30.0;
  m.e.assign((size_t)(W * (H + 2)), 0);
  // DFS spanning tree over rows 1..H
  std::vector<char> vis((size_t)(W * (H + 2)), 0);
  std::vector<std::pair<int, int>> st;
  st.push_back(std::make_pair(0, 1));
  vis[(size_t)m.idx(0, 1)] = 1;
  while (!st.empty()) {
    const int x = st.back().first, y = st.back().second;
    int opts[4], n = 0;
    for (int d = 0; d < 4; d++) {
      const int nx = x + dirDx((uint8_t)d), ny = y + dirDy((uint8_t)d);
      if (nx < 0 || nx >= W || ny < 1 || ny > H || vis[(size_t)m.idx(nx, ny)]) continue;
      opts[n++] = d;
    }
    if (!n) {
      st.pop_back();
      continue;
    }
    const int d = opts[rng() % (unsigned)n];
    m.link(x, y, d);
    const int nx = x + dirDx((uint8_t)d), ny = y + dirDy((uint8_t)d);
    vis[(size_t)m.idx(nx, ny)] = 1;
    st.push_back(std::make_pair(nx, ny));
  }
  // extra links => loops
  std::uniform_real_distribution<double> u(0, 1);
  for (int y = 1; y <= H; y++)
    for (int x = 0; x < W; x++)
      for (int d = 0; d < 2; d++) {  // N, E
        const int nx = x + dirDx((uint8_t)d), ny = y + dirDy((uint8_t)d);
        if (nx >= W || ny > H) continue;
        if (!m.has(x, y, d) && u(rng) < loopProb) m.link(x, y, d);
      }
  m.link(0, 0, DIR_N);  // START stub
  m.fx = (int)(rng() % (unsigned)W);
  m.link(m.fx, H, DIR_N);  // FINISH stub
  return m;
}

static int trueShortest(const TrueMaze& m) {  // BFS hops START -> FINISH
  std::vector<int> dist(m.e.size(), -1);
  std::queue<int> q;
  q.push(m.idx(0, 0));
  dist[(size_t)m.idx(0, 0)] = 0;
  while (!q.empty()) {
    const int c = q.front();
    q.pop();
    const int x = c % m.W, y = c / m.W;
    for (int d = 0; d < 4; d++)
      if (m.has(x, y, d)) {
        const int n = m.idx(x + dirDx((uint8_t)d), y + dirDy((uint8_t)d));
        if (dist[(size_t)n] < 0) {
          dist[(size_t)n] = dist[(size_t)c] + 1;
          q.push(n);
        }
      }
  }
  return dist[(size_t)m.idx(m.fx, m.H + 1)];
}

// ---------------------------------------------------------------------------
// Simulated robot: true pose + noisy odometry, mirroring Robot.cpp's bookkeeping.
// ---------------------------------------------------------------------------
enum { EV_JUNCTION, EV_DEADEND, EV_FINISH };

struct Sim {
  const TrueMaze* m;
  std::mt19937 rng;
  double scale;               // systematic odometry error
  int x, y, h;                // true point & heading
  double ex, ey;              // estimated position (cm)
  double leg, sinceSnap;      // measured cm
  int bends;
  uint16_t bendPos[8];
  int relExits;
  double trueTravel;

  double meas(double cm) {
    std::normal_distribution<double> n(0.0, 0.02);
    return cm * scale * (1.0 + n(rng));
  }
  // drive from current point along heading h until something needs a decision
  int advance() {
    for (int guard = 0; guard < 10000; guard++) {
      const double d = meas(m->sp);
      x += dirDx((uint8_t)h);
      y += dirDy((uint8_t)h);
      ex += dirDx((uint8_t)h) * d;
      ey += dirDy((uint8_t)h) * d;
      leg += d;
      sinceSnap += d;
      trueTravel += m->sp;
      if (y == m->H + 1 && x == m->fx) return EV_FINISH;
      const unsigned char e = m->e[(size_t)m->idx(x, y)];
      const int back = opposite((uint8_t)h);
      const int fwd = e & ~(1 << back) & 0x0F;
      int cnt = 0;
      for (int k = 0; k < 4; k++) cnt += (fwd >> k) & 1;
      if (cnt == 0) return EV_DEADEND;
      if (cnt == 1) {
        if (fwd & (1 << h)) continue;  // plain straight corridor
        if (bends >= 7) {  // firmware: an 8th corner on one leg becomes a 2-exit node
          relExits = 0;
          for (int k = 0; k < 4; k++)
            if (fwd & (1 << k)) relExits |= dbit(relMove((uint8_t)h, (uint8_t)k));
          return EV_JUNCTION;
        }
        for (int k = 0; k < 4; k++)
          if (fwd & (1 << k)) h = k;  // forced corner = bend
        if (bends < 8) bendPos[bends] = (uint16_t)std::lround(leg);
        bends++;
        continue;
      }
      relExits = 0;
      for (int k = 0; k < 4; k++)
        if (fwd & (1 << k)) relExits |= dbit(relMove((uint8_t)h, (uint8_t)k));
      return EV_JUNCTION;
    }
    return -1;
  }
};

struct RunResult {
  bool ok;
  int routeHops;
  int optimalHops;
  int nodes;
  bool mapFull;
};

// Replays a Route on the true maze; returns hops travelled or -1 if it fails.
static int replayOnTruth(const TrueMaze& m, const Route& r) {
  int x = 0, y = 0, h = DIR_N, hops = 0, bi = 0;
  for (int i = 0; i < r.count; i++) {
    int legHops = 0;
    const int mv = stepMove(r.steps[i]);
    if (i == 0 && mv != MOVE_STRAIGHT) return -1;
    h = absDir((uint8_t)h, (uint8_t)mv);
    if (!m.has(x, y, h)) return -1;
    int bends = 0;
    for (;;) {
      x += dirDx((uint8_t)h);
      y += dirDy((uint8_t)h);
      hops++;
      legHops++;
      if (hops > 10000) return -1;
      if (y == m.H + 1 && x == m.fx) return (i == r.count - 1 && bends == stepBends(r.steps[i])) ? hops : -1;
      const int fwd = m.e[(size_t)m.idx(x, y)] & ~(1 << opposite((uint8_t)h)) & 0x0F;
      int cnt = 0;
      for (int k = 0; k < 4; k++) cnt += (fwd >> k) & 1;
      if (cnt == 0) return -1;
      if (cnt == 1) {
        if (!(fwd & (1 << h))) {
          if (bends >= stepBends(r.steps[i])) break;  // corner stored as a node: next step turns
          for (int k = 0; k < 4; k++)
            if (fwd & (1 << k)) h = k;
          bends++;
          if (r.bendTotal && bi < r.bendTotal && r.bendPos2[bi] != BEND_UNKNOWN) {
            const double truth = legHops * m.sp, got = r.bendPos2[bi] * 2.0;
            gBendChecked++;
            if (std::fabs(got - truth) > 0.12 * truth + 4) gBendBad++;
          }
          bi++;
        }
        continue;
      }
      break;  // junction: next step decides
    }
    if (bends != stepBends(r.steps[i]) && bends < 7) return -1;
  }
  return -1;  // ran out of steps before the finish
}


static RunResult runExplore(const TrueMaze& m, unsigned seed, bool keepExploring, int interruptAt) {
  RunResult res = {false, -1, trueShortest(m), 0, false};
  static CourseMap map;  // big object: keep off the stack, like the firmware global
  map.begin(kTuning);
  Sim s;
  s.m = &m;
  s.rng.seed(seed);
  std::uniform_real_distribution<double> sc(0.94, 1.06);
  s.scale = sc(s.rng);
  s.x = 0;
  s.y = 0;
  s.h = DIR_N;
  s.ex = s.ey = 0;
  s.leg = s.sinceSnap = 0;
  s.bends = 0;
  s.trueTravel = 0;
  int events = 0;
  for (int it = 0; it < 4000; it++) {
    const int ev = s.advance();
    events++;
    if (interruptAt >= 0 && events == interruptAt) {
      // Checkpoint restart: power-cycle, reload map from "EEPROM", operator places the robot
      // on the corridor it was driving. Odometry restarts from the last node's coordinates.
      static MapData eeprom;
      std::memcpy(&eeprom, &map.data(), sizeof eeprom);
      const uint16_t crc = crc16((const uint8_t*)&eeprom, sizeof eeprom);
      map.reset();
      std::memcpy(&map.data(), &eeprom, sizeof eeprom);
      CHECK(crc16((const uint8_t*)&map.data(), sizeof eeprom) == crc && map.validate(), "reload");
      map.markResume();
      const Node& n = map.node(map.curNode());
      s.ex = n.x;
      s.ey = n.y;
      s.leg = s.meas(m.sp * 0.4);  // only part of the leg is measured after the restart
      s.ex += dirDx((uint8_t)s.h) * s.leg;
      s.ey += dirDy((uint8_t)s.h) * s.leg;
      s.sinceSnap = s.leg;
    }
    const bool keep = keepExploring;
    if (ev == EV_DEADEND) {
      map.arriveDeadEnd();
      s.h = opposite((uint8_t)s.h);
      s.leg = 0;
      s.bends = 0;
      continue;
    }
    const uint16_t legCm = (uint16_t)std::lround(s.leg);
    const uint16_t drift = (uint16_t)std::lround(s.sinceSnap);
    Arrival a;
    if (ev == EV_FINISH) {
      a = map.arriveFinish((int16_t)std::lround(s.ex), (int16_t)std::lround(s.ey), (uint8_t)s.h, legCm,
                           (uint8_t)s.bends, s.bendPos, keep);
      CHECK(a.status == ARR_OK, "finish status %d", a.status);
      if (a.move == MOVE_FINISH) break;
      CHECK(a.move == MOVE_BACK, "finish continue move %d", a.move);
      s.h = a.heading;
    } else if (ev == EV_JUNCTION) {
      a = map.arriveJunction((int16_t)std::lround(s.ex), (int16_t)std::lround(s.ey), (uint8_t)s.h,
                             (uint8_t)s.relExits, legCm, (uint8_t)s.bends, s.bendPos, drift, keep);
      if (a.status != ARR_OK) {
        res.mapFull = a.status == ARR_MAP_FULL;
        CHECK(res.mapFull, "junction status %d seed %u", a.status, seed);
        return res;  // firmware faults cleanly (no route saved)
      }
      if (a.move == MOVE_FINISH) break;
      CHECK(absDir((uint8_t)s.h, a.move) == a.heading, "heading consistency seed %u", seed);
      if (a.snapped) {
        s.ex = a.x;
        s.ey = a.y;
        s.sinceSnap = 0;
      }
      s.h = a.heading;
      if (!m.has(s.x, s.y, s.h)) {
        CHECK(false, "explorer chose a non-existent exit seed %u", seed);
        return res;
      }
    } else {
      CHECK(false, "sim stuck");
      return res;
    }
    s.leg = 0;
    s.bends = 0;
  }
  Route r;
  if (!map.buildRoute(r)) {
    CHECK(false, "buildRoute seed %u", seed);
    return res;
  }
  res.nodes = map.nodeCount();
  res.routeHops = replayOnTruth(m, r);
  res.ok = res.routeHops > 0;
  CHECK(res.ok, "route does not reach finish on the true maze seed %u", seed);
  return res;
}

static void testCrc() {
  const char* s = "123456789";
  CHECK(crc16((const uint8_t*)s, 9) == 0x6F91, "crc16 check value got %04X", crc16((const uint8_t*)s, 9));
}

static void testHandMaze() {
  // Square loop: START -> J1 ; J1 has W and N ; both lead around a loop to J2 ; J2 N -> FINISH.
  // Short side (via N) 60 cm, long side (via W) 120 cm.
  CourseMap map;
  map.begin(kTuning);
  Arrival a = map.arriveJunction(0, 30, DIR_N, dbit(MOVE_STRAIGHT) | dbit(MOVE_LEFT), 30, 0, nullptr, 30, false);
  CHECK(a.status == ARR_OK && a.created && a.move == MOVE_LEFT, "J1 left-first (move %d)", a.move);
  // long way: W 30, N 60 (one bend), E 30 (bend) -> arrive J2 at (0,90) heading E... J2 exits: N, S
  const uint16_t bp[2] = {30, 90};
  a = map.arriveJunction(0, 90, DIR_E, dbit(MOVE_LEFT) | dbit(MOVE_RIGHT), 120, 2, bp, 150, false);
  CHECK(a.created && a.move == MOVE_LEFT, "J2 new, left (north) first");
  a = map.arriveFinish(0, 120, DIR_N, 30, 0, nullptr, false);
  CHECK(a.move == MOVE_FINISH, "finish");
  Route r;
  CHECK(map.buildRoute(r), "route");
  CHECK(r.count == 3 && stepMove(r.steps[1]) == MOVE_LEFT, "route uses the only known path");
  CHECK(r.bendTotal == 2 && r.bendPos2[0] == 15 && r.bendPos2[1] == 45, "corner positions in route");
  CHECK(map.lastRouteCost() == 30 + 4 + 120 + 2 * 2 + 4 + 30, "cost %u", map.lastRouteCost());
}

int main() {
  testCrc();
  testHandMaze();

  std::mt19937 rng(12345);
  int optimal = 0, total = 0, explOpt = 0, explTotal = 0, maxNodes = 0, resumeOk = 0, resumeFull = 0;
  long sumRatio = 0;
  for (int t = 0; t < 300; t++) {
    const int W = 4 + (int)(rng() % 4), H = 3 + (int)(rng() % 4);
    const TrueMaze m = makeMaze(rng, W, H, 0.25);
    const unsigned seed = (unsigned)rng();
    RunResult r = runExplore(m, seed, false, -1);
    if (r.ok) {
      total++;
      optimal += r.routeHops == r.optimalHops;
      sumRatio += 100L * r.routeHops / r.optimalHops;
      CHECK(r.routeHops >= r.optimalHops, "shorter than optimal?!");
    }
    if (r.nodes > maxNodes) maxNodes = r.nodes;
    RunResult e = runExplore(m, seed, true, -1);
    if (e.ok) {
      explTotal++;
      explOpt += e.routeHops == e.optimalHops;
      CHECK(e.routeHops <= e.optimalHops + 1, "EXPLORE route %d hops vs optimal %d (t=%d)", e.routeHops,
            e.optimalHops, t);
    }
    RunResult c = runExplore(m, seed, false, 2 + (int)(rng() % 6));
    resumeOk += c.ok;
    resumeFull += c.mapFull;
  }
  // Arena-sized stress: 8 x 7 grid (~26 cm pitch fills 230 cm), many loops.
  int bigOk = 0, bigFull = 0, bigOpt = 0, bigMax = 0;
  for (int t = 0; t < 100; t++) {
    const TrueMaze m = makeMaze(rng, 8, 7, 0.35);
    const unsigned seed = (unsigned)rng();
    RunResult e = runExplore(m, seed, true, -1);
    bigOk += e.ok;
    bigFull += e.mapFull;
    bigOpt += e.ok && e.routeHops == e.optimalHops;
    RunResult f = runExplore(m, seed, false, -1);
    if (f.nodes > bigMax) bigMax = f.nodes;
    if (e.nodes > bigMax) bigMax = e.nodes;
  }
  std::printf("arena 8x7 EXPLORE: %d ok, %d optimal, %d map-full, max nodes %d\n", bigOk, bigOpt, bigFull, bigMax);
  std::printf("first-find runs: %d ok, %d optimal, mean length %ld%% of optimal\n", total, optimal,
              total ? sumRatio / total : 0);
  std::printf("EXPLORE runs:    %d ok, %d optimal\n", explTotal, explOpt);
  std::printf("checkpoint-resume runs ok: %d / 300 (map-full clean faults: %d)\n", resumeOk, resumeFull);
  std::printf("max nodes used: %d / %d, sizeof(MapData)=%zu sizeof(CourseMap)=%zu\n", maxNodes, MAX_NODES,
              sizeof(MapData), sizeof(CourseMap));
  std::printf("corner positions checked on replay: %d, off by >12%%+4cm: %d\n", gBendChecked, gBendBad);
  CHECK(gBendChecked > 100 && gBendBad == 0, "corner positions");
  if (failures) {
    std::printf("%d FAILURES\n", failures);
    return 1;
  }
  std::printf("ALL TESTS PASSED\n");
  return 0;
}
