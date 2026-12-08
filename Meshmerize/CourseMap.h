// CourseMap.h — loop-capable maze graph, explorer decisions and shortest-path planner.
// Pure C++ (no Arduino headers, no heap): builds on AVR and on desktop g++ for unit tests.
#ifndef MESHMERIZE_COURSEMAP_H
#define MESHMERIZE_COURSEMAP_H

#include <stddef.h>
#include <stdint.h>

namespace maze {

// Absolute directions in the odometry frame: START heading = N, N = +y, E = +x.
enum : uint8_t { DIR_N = 0, DIR_E = 1, DIR_S = 2, DIR_W = 3 };
// Relative moves are numerically (absDir - heading) & 3, so absDir = (heading + move) & 3.
enum : uint8_t { MOVE_STRAIGHT = 0, MOVE_RIGHT = 1, MOVE_BACK = 2, MOVE_LEFT = 3, MOVE_FINISH = 4 };
// Arrival status codes.
enum : uint8_t { ARR_OK = 0, ARR_MAP_FULL = 1, ARR_EXHAUSTED = 2 };

const uint8_t MAX_NODES = 48;
const uint8_t MAX_EDGES = 64;   // 8x7 arena stress mazes peak at ~35 nodes / ~50 edges
const uint8_t MAX_BENDS = 40;   // recorded corner positions (whole map)
const uint8_t MAX_ROUTE_BENDS = 40;
const uint8_t BEND_UNKNOWN = 0xFF;
const uint8_t MAX_ROUTE = MAX_NODES;
const uint8_t NO_NODE = 0xFF;
const uint16_t COST_INF = 0xFFFF;
const uint8_t MAP_MAGIC = 0xA8;  // bump whenever MapData layout changes

inline uint8_t opposite(uint8_t d) { return (uint8_t)((d + 2) & 3); }
inline uint8_t relMove(uint8_t heading, uint8_t absD) { return (uint8_t)((absD - heading) & 3); }
inline uint8_t absDir(uint8_t heading, uint8_t move) { return (uint8_t)((heading + move) & 3); }
inline int8_t dirDx(uint8_t d) { return d == DIR_E ? 1 : (d == DIR_W ? -1 : 0); }
inline int8_t dirDy(uint8_t d) { return d == DIR_N ? 1 : (d == DIR_S ? -1 : 0); }
inline uint8_t dbit(uint8_t d) { return (uint8_t)(1u << d); }

// CRC-16/CCITT reflected (poly 0x8408) — identical to avr-libc _crc_ccitt_update.
uint16_t crc16(const uint8_t* p, size_t n, uint16_t crc = 0xFFFF);

struct Node {
  int16_t x, y;   // cm, odometry frame
  uint8_t exits;  // bits0-3: exit exists (N,E,S,W); bits4-7: exit explored
  uint8_t flags;  // bits0-3: exit is a dead end; NF_FINISH; NF_START; bits6-7 coordinate frame
};
const uint8_t NF_FINISH = 0x10, NF_START = 0x20;
inline uint8_t nodeFrame(const Node& n) { return (uint8_t)(n.flags >> 6); }

struct Edge {
  uint8_t a, b;
  uint8_t meta;  // bits0-1 dir at a, bits2-3 dir at b, bits4-6 forced bends (sat 7), bit7 approx length
  uint16_t cm;
};

// Position of one forced corner on an edge, in 2 cm units measured from end `a`, in order.
struct BendRec {
  uint8_t edge, pos2;
};

struct MapHeader {
  uint8_t magic, nodeCount, edgeCount, finishNode;
  uint8_t curNode, departDir, state, frame;  // explorer state persists with the map
};
// frame: odometry frame of new nodes. Each checkpoint restart that cannot be re-anchored
// opens a new frame; loop closure only matches nodes of the current frame.
const uint8_t ST_RETURNING = 0x01;  // driving back out of a dead-end branch
const uint8_t ST_LEG_APPROX = 0x02; // current leg length unknown (checkpoint restart)

struct MapData {
  MapHeader h;
  Node nodes[MAX_NODES];
  Edge edges[MAX_EDGES];
  uint8_t bendCount;
  BendRec bendRecs[MAX_BENDS];
};

// One replay step: execute `move` at a node (step 0: leaving START), then drive a leg of
// `cm` containing `bends` forced corners up to the next node (or to the finish box).
struct RouteStep {
  uint8_t moveBends;  // bits0-1 move, bits2-4 bends
  uint16_t cm;
};
inline uint8_t stepMove(const RouteStep& s) { return s.moveBends & 3; }
inline uint8_t stepBends(const RouteStep& s) { return (uint8_t)((s.moveBends >> 2) & 7); }
struct Route {
  uint8_t count;
  RouteStep steps[MAX_ROUTE];
  uint8_t bendTotal;                   // corners on the whole route
  uint8_t bendPos2[MAX_ROUTE_BENDS];   // each corner's distance from its leg start, 2 cm units,
                                       // in driving order; BEND_UNKNOWN if not recorded
};

struct MapTuning {
  uint8_t turnCostCm[4];  // STRAIGHT, RIGHT, BACK, LEFT at a node (cm-equivalent)
  uint8_t bendCostCm;
  uint8_t tolMinCm, tolMaxCm, driftPct;
  uint8_t prefer[3];      // relative order for picking an unexplored exit
  uint8_t pruneMarginCm;
};

struct Arrival {
  uint8_t status;   // ARR_*
  uint8_t node;     // node reached
  uint8_t move;     // MOVE_* to execute now (MOVE_FINISH = stop here)
  uint8_t heading;  // absolute heading after executing move
  bool snapped;     // matched an existing node: robot pose may snap to (x, y)
  bool created;
  int16_t x, y;
};

class CourseMap {
 public:
  void begin(const MapTuning& t);
  void reset();
  bool validate() const;  // sanity after loading from EEPROM

  // --- explorer interface (called by Robot after each physical event) ---
  // relExits: bit(MOVE_STRAIGHT|MOVE_LEFT|MOVE_RIGHT) seen at this junction.
  // bendPosCm: distance of each forced corner from the leg start (may be null).
  Arrival arriveJunction(int16_t x, int16_t y, uint8_t heading, uint8_t relExits, uint16_t legCm,
                         uint8_t bends, const uint16_t* bendPosCm, uint16_t driftCm, bool keepExploring);
  Arrival arriveFinish(int16_t x, int16_t y, uint8_t heading, uint16_t legCm, uint8_t bends,
                       const uint16_t* bendPosCm, bool keepExploring);
  void arriveDeadEnd();
  void markResume() { d_.h.state |= ST_LEG_APPROX; }

  // --- planner ---
  bool buildRoute(Route& r);         // START (heading N) -> finish, written in forward order
  uint16_t lastRouteCost() const { return lastCost_; }
  void solve(uint8_t node, uint8_t heading);              // Dijkstra over (node, heading) states
  uint16_t costTo(uint8_t node, uint8_t* bestState) const;  // after solve()

  // --- accessors ---
  MapData& data() { return d_; }
  const MapData& data() const { return d_; }
  const Node& node(uint8_t i) const { return d_.nodes[i]; }
  uint8_t nodeCount() const { return d_.h.nodeCount; }
  uint8_t edgeCount() const { return d_.h.edgeCount; }
  uint8_t finishNode() const { return d_.h.finishNode; }
  uint8_t curNode() const { return d_.h.curNode; }
  uint8_t departDir() const { return d_.h.departDir; }
  uint8_t unexplored(uint8_t n) const;
  int8_t edgeAt(uint8_t n, uint8_t dir, uint8_t* other, uint8_t* otherDir) const;

 private:
  uint8_t addNode(int16_t x, int16_t y);
  uint8_t match(int16_t x, int16_t y, uint8_t arrDir, uint16_t tol) const;
  uint8_t matchRay(uint16_t measuredCm, uint8_t arrDir) const;
  bool addEdge(uint8_t a, uint8_t da, uint8_t b, uint8_t db, uint16_t cm, uint8_t bends, bool approx,
               const uint16_t* bendPosCm);
  uint16_t tolerance(uint16_t driftCm) const;
  uint8_t decide(uint8_t n, uint8_t heading, bool keep, uint8_t& status);
  bool computeEligible(uint8_t* elig);
  uint8_t firstMove(uint8_t goalState) const;
  uint8_t prevState(uint8_t s) const;
  uint8_t getPrevH(uint8_t s) const { return (uint8_t)((prevH_[s >> 2] >> ((s & 3) * 2)) & 3); }
  void setPrevH(uint8_t s, uint8_t h) {
    const uint8_t sh = (uint8_t)((s & 3) * 2);
    prevH_[s >> 2] = (uint8_t)((prevH_[s >> 2] & ~(3u << sh)) | (uint8_t)(h << sh));
  }

  MapData d_;
  MapTuning t_;
  // Dijkstra scratch: 192 states. prevH packs the predecessor heading in 2 bits/state;
  // the predecessor node is recovered from the unique edge behind each state.
  uint16_t cost_[MAX_NODES * 4];
  uint8_t prevH_[MAX_NODES];
  uint8_t done_[MAX_NODES * 4 / 8];
  uint8_t start_;
  uint16_t lastCost_;
};

}  // namespace maze

#endif
