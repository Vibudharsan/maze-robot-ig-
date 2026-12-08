// CourseMap.cpp — see CourseMap.h. No heap, no Arduino dependencies.
#include "CourseMap.h"

#include <string.h>

namespace maze {

uint16_t crc16(const uint8_t* p, size_t n, uint16_t crc) {
  while (n--) {
    uint8_t d = (uint8_t)(*p++ ^ (uint8_t)crc);
    d = (uint8_t)(d ^ (uint8_t)(d << 4));
    crc = (uint16_t)(((uint16_t)((uint16_t)d << 8) | (uint16_t)(crc >> 8)) ^ (uint8_t)(d >> 4) ^
                     (uint16_t)((uint16_t)d << 3));
  }
  return crc;
}

static inline int16_t iabs16(int16_t v) { return v < 0 ? (int16_t)-v : v; }

void CourseMap::begin(const MapTuning& t) {
  t_ = t;
  reset();
}

void CourseMap::reset() {
  memset(&d_, 0, sizeof d_);
  d_.h.magic = MAP_MAGIC;
  d_.h.nodeCount = 1;
  d_.h.finishNode = NO_NODE;
  d_.h.curNode = 0;
  d_.h.departDir = DIR_N;
  Node& s = d_.nodes[0];  // START: line end at the origin, the only exit points North
  s.x = 0;
  s.y = 0;
  s.exits = (uint8_t)(dbit(DIR_N) | (dbit(DIR_N) << 4));
  s.flags = NF_START;
  lastCost_ = COST_INF;
}

bool CourseMap::validate() const {
  const MapHeader& h = d_.h;
  if (h.magic != MAP_MAGIC || h.nodeCount == 0 || h.nodeCount > MAX_NODES || h.edgeCount > MAX_EDGES)
    return false;
  if (h.curNode >= h.nodeCount || h.departDir > 3) return false;
  if (h.finishNode != NO_NODE && h.finishNode >= h.nodeCount) return false;
  for (uint8_t i = 0; i < h.edgeCount; i++)
    if (d_.edges[i].a >= h.nodeCount || d_.edges[i].b >= h.nodeCount) return false;
  return true;
}

uint8_t CourseMap::unexplored(uint8_t n) const {
  const Node& nd = d_.nodes[n];
  return (uint8_t)(nd.exits & ~(nd.exits >> 4) & ~nd.flags & 0x0F);  // flags bits0-3 = dead ends
}

int8_t CourseMap::edgeAt(uint8_t n, uint8_t dir, uint8_t* other, uint8_t* otherDir) const {
  for (uint8_t i = 0; i < d_.h.edgeCount; i++) {
    const Edge& e = d_.edges[i];
    const uint8_t da = e.meta & 3, db = (uint8_t)((e.meta >> 2) & 3);
    if (e.a == n && da == dir) {
      if (other) *other = e.b;
      if (otherDir) *otherDir = db;
      return (int8_t)i;
    }
    if (e.b == n && db == dir) {
      if (other) *other = e.a;
      if (otherDir) *otherDir = da;
      return (int8_t)i;
    }
  }
  return -1;
}

uint8_t CourseMap::addNode(int16_t x, int16_t y) {
  if (d_.h.nodeCount >= MAX_NODES) return NO_NODE;
  const uint8_t i = d_.h.nodeCount++;
  Node& n = d_.nodes[i];
  n.x = x;
  n.y = y;
  n.exits = 0;
  n.flags = (uint8_t)(d_.h.frame << 6);
  return i;
}

// Odometry drift grows with distance travelled since the pose was last snapped to a
// known node, so the loop-closure radius grows too (capped: real junctions are >= ~30 cm apart).
uint16_t CourseMap::tolerance(uint16_t driftCm) const {
  uint32_t t = t_.tolMinCm + (uint32_t)driftCm * t_.driftPct / 100u;
  if (t > t_.tolMaxCm) t = t_.tolMaxCm;
  return (uint16_t)t;
}

// Find the existing junction we most plausibly re-entered: within tolerance, the arrival
// slot must be free (no other corridor already ends there) and not a known dead end.
// A node whose first visit missed this exit is accepted only on a tight spatial match.
uint8_t CourseMap::match(int16_t x, int16_t y, uint8_t arrDir, uint16_t tol) const {
  uint8_t best = NO_NODE;
  uint16_t bestD = 0xFFFF;
  for (uint8_t i = 0; i < d_.h.nodeCount; i++) {
    const Node& n = d_.nodes[i];
    if (n.flags & NF_FINISH) continue;
    if (nodeFrame(n) != d_.h.frame) continue;  // coordinates of another frame are not comparable
    const uint16_t dx = (uint16_t)iabs16((int16_t)(n.x - x));
    const uint16_t dy = (uint16_t)iabs16((int16_t)(n.y - y));
    if (dx > tol || dy > tol) continue;
    if (n.flags & dbit(arrDir)) continue;
    if (edgeAt(i, arrDir, 0, 0) >= 0) continue;
    const uint16_t dd = (uint16_t)(dx + dy);
    if (!(n.exits & dbit(arrDir)) && dd * 2u > tol) continue;
    if (dd < bestD) {
      bestD = dd;
      best = i;
    }
  }
  return best;
}

// After a checkpoint restart the distance already covered on the current corridor is
// unknown, so the position is only known up to a shift along departDir. If the corridor
// had no corners it is a straight ray from curNode: the node we reached is the nearest
// node on that ray (beyond what we measured) whose arrival slot is open.
uint8_t CourseMap::matchRay(uint16_t measuredCm, uint8_t arrDir) const {
  const MapHeader& h = d_.h;
  const Node& c = d_.nodes[h.curNode];
  const uint8_t d = h.departDir;
  uint8_t best = NO_NODE;
  int16_t bestAlong = 0x7FFF;
  for (uint8_t i = 0; i < h.nodeCount; i++) {
    const Node& n = d_.nodes[i];
    if (i == h.curNode || (n.flags & NF_FINISH) || (n.flags & dbit(arrDir))) continue;
    const int16_t dx = (int16_t)(n.x - c.x), dy = (int16_t)(n.y - c.y);
    const int16_t along = (int16_t)(dx * dirDx(d) + dy * dirDy(d));
    const int16_t perp = (int16_t)(dx * dirDy(d) - dy * dirDx(d));
    if (iabs16(perp) > t_.tolMinCm || along + (int16_t)t_.tolMinCm < (int16_t)measuredCm) continue;
    if (!(n.exits & dbit(arrDir)) || edgeAt(i, arrDir, 0, 0) >= 0) continue;
    if (along < bestAlong) {
      bestAlong = along;
      best = i;
    }
  }
  return best;
}

// Non-destructive: an existing corridor is refined (averaged), never rewired.
bool CourseMap::addEdge(uint8_t a, uint8_t da, uint8_t b, uint8_t db, uint16_t cm, uint8_t bends,
                        bool approx, const uint16_t* bendPosCm) {
  if (bends > 7) bends = 7;
  uint8_t o = 0, od = 0;
  const int8_t ea = edgeAt(a, da, &o, &od);
  if (ea >= 0 && (o != b || od != db)) return true;  // conflicting reading: keep the old corridor
  const int8_t eb = edgeAt(b, db, &o, &od);
  if (eb >= 0 && (o != a || od != da)) return true;
  const int8_t i = ea >= 0 ? ea : eb;
  if (i >= 0) {
    Edge& e = d_.edges[i];
    const bool wasApprox = (e.meta & 0x80) != 0;
    if (approx) {
      if (wasApprox && cm > e.cm) e.cm = cm;  // partial legs underestimate: keep the longest
    } else if (wasApprox) {
      e.cm = cm;
      e.meta &= 0x7F;
    } else {
      e.cm = (uint16_t)(((uint32_t)e.cm + cm + 1) / 2);
    }
    return true;
  }
  if (d_.h.edgeCount >= MAX_EDGES) return false;
  // Corner positions are kept from the first clean traversal (from end a). A partial leg after a
  // checkpoint restart has no usable origin, so its corners stay unknown (replay slows there).
  if (!approx && bendPosCm && bends && d_.bendCount + bends <= MAX_BENDS) {
    for (uint8_t k = 0; k < bends; k++) {
      BendRec& r = d_.bendRecs[d_.bendCount++];
      r.edge = d_.h.edgeCount;
      const uint16_t p2 = (uint16_t)(bendPosCm[k] / 2);
      r.pos2 = (uint8_t)(p2 > 254 ? 254 : p2);
    }
  }
  Edge& e = d_.edges[d_.h.edgeCount++];
  e.a = a;
  e.b = b;
  e.meta = (uint8_t)((da & 3) | ((db & 3) << 2) | (bends << 4) | (approx ? 0x80 : 0));
  e.cm = cm;
  return true;
}

// ---------------------------------------------------------------------------
// Planner: Dijkstra over (node, arrival heading) states so turn costs are exact.
// O(S^2) with S <= 192 states: ~25 ms on a 16 MHz AVR, run only while stopped at a node.
// ---------------------------------------------------------------------------
void CourseMap::solve(uint8_t n0, uint8_t h0) {
  const uint8_t S = (uint8_t)(d_.h.nodeCount * 4);
  for (uint8_t s = 0; s < S; s++) cost_[s] = COST_INF;
  memset(done_, 0, sizeof done_);
  memset(prevH_, 0, sizeof prevH_);
  start_ = (uint8_t)(n0 * 4 + h0);
  cost_[start_] = 0;
  for (;;) {
    uint16_t best = COST_INF;
    uint8_t s = 0xFF;
    for (uint8_t i = 0; i < S; i++)
      if (!(done_[i >> 3] & (1u << (i & 7))) && cost_[i] < best) {
        best = cost_[i];
        s = i;
      }
    if (s == 0xFF) break;
    done_[s >> 3] = (uint8_t)(done_[s >> 3] | (1u << (s & 7)));
    const uint8_t u = (uint8_t)(s >> 2), h = (uint8_t)(s & 3);
    const Node& nu = d_.nodes[u];
    for (uint8_t dir = 0; dir < 4; dir++) {
      if (!(nu.exits & dbit(dir)) || (nu.flags & dbit(dir))) continue;
      uint8_t v = 0, dv = 0;
      const int8_t e = edgeAt(u, dir, &v, &dv);
      if (e < 0) continue;
      const Edge& ed = d_.edges[e];
      uint32_t c = (uint32_t)best + t_.turnCostCm[relMove(h, dir)] + ed.cm +
                   (uint32_t)((ed.meta >> 4) & 7) * t_.bendCostCm;
      if (c >= COST_INF) c = COST_INF - 1;
      const uint8_t t = (uint8_t)(v * 4 + opposite(dv));
      if (!(done_[t >> 3] & (1u << (t & 7))) && c < cost_[t]) {
        cost_[t] = (uint16_t)c;
        setPrevH(t, h);
      }
    }
  }
}

uint16_t CourseMap::costTo(uint8_t n, uint8_t* bestState) const {
  uint16_t best = COST_INF;
  for (uint8_t h = 0; h < 4; h++) {
    const uint8_t s = (uint8_t)(n * 4 + h);
    if (cost_[s] < best) {
      best = cost_[s];
      if (bestState) *bestState = s;
    }
  }
  return best;
}

uint8_t CourseMap::prevState(uint8_t s) const {
  uint8_t u = 0, du = 0;
  edgeAt((uint8_t)(s >> 2), opposite((uint8_t)(s & 3)), &u, &du);
  return (uint8_t)(u * 4 + getPrevH(s));
}

uint8_t CourseMap::firstMove(uint8_t g) const {
  uint8_t s = g;
  for (uint8_t guard = 0; guard <= MAX_ROUTE; guard++) {
    uint8_t u = 0, du = 0;
    if (edgeAt((uint8_t)(s >> 2), opposite((uint8_t)(s & 3)), &u, &du) < 0) break;
    const uint8_t hu = getPrevH(s);
    const uint8_t p = (uint8_t)(u * 4 + hu);
    if (p == start_) return relMove(hu, du);
    s = p;
  }
  return MOVE_BACK;  // unreachable for a solved state
}

bool CourseMap::buildRoute(Route& r) {
  r.count = 0;
  r.bendTotal = 0;
  const uint8_t f = d_.h.finishNode;
  if (f == NO_NODE) return false;
  solve(0, DIR_N);
  uint8_t g = 0;
  const uint16_t c = costTo(f, &g);
  if (c == COST_INF) return false;
  uint8_t n = 0;
  uint16_t totalBends = 0;
  for (uint8_t s = g; s != start_; s = prevState(s)) {
    if (++n > MAX_ROUTE) return false;
    const int8_t e = edgeAt((uint8_t)(s >> 2), opposite((uint8_t)(s & 3)), 0, 0);
    totalBends = (uint16_t)(totalBends + ((d_.edges[e].meta >> 4) & 7));
  }
  r.count = n;
  const bool bendsFit = totalBends <= MAX_ROUTE_BENDS;
  r.bendTotal = (uint8_t)(bendsFit ? totalBends : 0);
  uint8_t i = n, s = g;
  uint8_t j = (uint8_t)r.bendTotal;
  while (s != start_) {
    uint8_t u = 0, du = 0;
    const int8_t e = edgeAt((uint8_t)(s >> 2), opposite((uint8_t)(s & 3)), &u, &du);
    const uint8_t hu = getPrevH(s);
    const Edge& ed = d_.edges[e];
    const uint8_t nb = (uint8_t)((ed.meta >> 4) & 7);
    RouteStep& st = r.steps[--i];
    st.moveBends = (uint8_t)(relMove(hu, du) | (nb << 2));
    st.cm = ed.cm;
    if (bendsFit && nb) {
      j = (uint8_t)(j - nb);
      // Records of this edge, in the order they were driven from end a.
      uint8_t rec[7], found = 0;
      for (uint8_t k = 0; k < d_.bendCount && found < 7; k++)
        if (d_.bendRecs[k].edge == (uint8_t)e) rec[found++] = d_.bendRecs[k].pos2;
      const bool fromA = ed.a == u && (ed.meta & 3) == du;
      const uint8_t half = (uint8_t)(ed.cm / 2 > 254 ? 254 : ed.cm / 2);
      for (uint8_t k = 0; k < nb; k++) {
        uint8_t p = BEND_UNKNOWN;
        if (found == nb) p = fromA ? rec[k] : (uint8_t)(half > rec[nb - 1 - k] ? half - rec[nb - 1 - k] : 0);
        r.bendPos2[j + k] = p;
      }
    }
    s = (uint8_t)(u * 4 + hu);
  }
  lastCost_ = c;
  return true;
}

// A frontier (node with an unexplored exit) is worth visiting if, before the finish is
// known, it exists at all; after the finish is known, only if an admissible lower bound
// (cost START->node + Manhattan(node, finish), lines are axis-aligned) beats the best route.
bool CourseMap::computeEligible(uint8_t* elig) {
  memset(elig, 0, MAX_NODES / 8);
  const uint8_t f = d_.h.finishNode;
  uint16_t best = COST_INF;
  if (f != NO_NODE) {
    solve(0, DIR_N);
    best = costTo(f, 0);
  }
  bool any = false;
  for (uint8_t n = 0; n < d_.h.nodeCount; n++) {
    if (!unexplored(n)) continue;
    if (f != NO_NODE) {
      const uint16_t g = costTo(n, 0);
      if (g == COST_INF) continue;
      if (best != COST_INF) {
        int32_t man = (int32_t)iabs16((int16_t)(d_.nodes[n].x - d_.nodes[f].x)) +
                      iabs16((int16_t)(d_.nodes[n].y - d_.nodes[f].y)) - t_.tolMaxCm;
        if (man < 0) man = 0;
        if ((int32_t)g + man + t_.pruneMarginCm >= (int32_t)best) continue;
      }
    }
    elig[n >> 3] = (uint8_t)(elig[n >> 3] | (1u << (n & 7)));
    any = true;
  }
  return any;
}

uint8_t CourseMap::decide(uint8_t n, uint8_t heading, bool keep, uint8_t& status) {
  status = ARR_OK;
  const uint8_t f = d_.h.finishNode;
  if (f == NO_NODE || keep) {
    uint8_t elig[MAX_NODES / 8];
    if (computeEligible(elig)) {
      const uint8_t un = unexplored(n);
      if (un && (elig[n >> 3] & (1u << (n & 7)))) {
        for (uint8_t k = 0; k < 3; k++)
          if (un & dbit(absDir(heading, t_.prefer[k]))) return t_.prefer[k];
        for (uint8_t mv = 0; mv < 4; mv++)
          if (un & dbit(absDir(heading, mv))) return mv;
      }
      solve(n, heading);
      uint16_t best = COST_INF;
      uint8_t bs = 0xFF;
      for (uint8_t m = 0; m < d_.h.nodeCount; m++) {
        if (m == n || !(elig[m >> 3] & (1u << (m & 7)))) continue;
        uint8_t s = 0;
        const uint16_t c = costTo(m, &s);
        if (c < best) {
          best = c;
          bs = s;
        }
      }
      if (bs != 0xFF) return firstMove(bs);
    }
  }
  if (f != NO_NODE) {
    if (n == f) return MOVE_FINISH;
    solve(n, heading);
    uint8_t s = 0;
    if (costTo(f, &s) != COST_INF) return firstMove(s);
  }
  status = ARR_EXHAUSTED;
  return MOVE_BACK;
}

Arrival CourseMap::arriveJunction(int16_t x, int16_t y, uint8_t heading, uint8_t relExits,
                                  uint16_t legCm, uint8_t bends, const uint16_t* bendPosCm,
                                  uint16_t driftCm, bool keep) {
  Arrival a;
  memset(&a, 0, sizeof a);
  MapHeader& h = d_.h;
  const bool returning = (h.state & ST_RETURNING) != 0;
  uint8_t n = NO_NODE;

  // 1) Where are we? Known corridors and dead-end returns are certain; else loop-closure match.
  if (returning) {
    n = h.curNode;
    heading = opposite(h.departDir);  // retraced the branch: heading is exactly reversed
  } else {
    uint8_t v = 0, dv = 0;
    if (edgeAt(h.curNode, h.departDir, &v, &dv) >= 0) {
      n = v;
      heading = opposite(dv);  // trust the map over accumulated heading errors
    }
  }
  const uint8_t arr = opposite(heading);
  bool newFrame = false;
  if (n == NO_NODE) {
    if (h.state & ST_LEG_APPROX) {
      // Checkpoint restart. Prefer a provable re-anchor; otherwise open a new coordinate
      // frame: duplicated junctions only cost time, a false merge would corrupt the route.
      if (bends == 0) n = matchRay(legCm, arr);
      if (n == NO_NODE) newFrame = true;
    } else {
      n = match(x, y, arr, tolerance(driftCm));
    }
  }
  if (n == NO_NODE) {
    if (newFrame && h.frame < 3) h.frame++;
    n = addNode(x, y);
    if (n == NO_NODE) {
      a.status = ARR_MAP_FULL;
      return a;
    }
    a.created = true;
  } else {
    a.snapped = true;
  }

  // 2) Merge what we saw (union: a missed exit on one visit is recovered on the next).
  uint8_t exitsAbs = dbit(arr);
  for (uint8_t mv = 0; mv < 4; mv++)
    if (relExits & dbit(mv)) exitsAbs = (uint8_t)(exitsAbs | dbit(absDir(heading, mv)));
  Node& nd = d_.nodes[n];
  nd.exits = (uint8_t)(nd.exits | exitsAbs);
  if (!returning &&
      !addEdge(h.curNode, h.departDir, n, arr, legCm, bends, (h.state & ST_LEG_APPROX) != 0,
               bendPosCm)) {
    a.status = ARR_MAP_FULL;
    return a;
  }
  nd.exits = (uint8_t)(nd.exits | (dbit(arr) << 4));
  h.state = 0;
  h.curNode = n;

  // 3) Decide.
  uint8_t st = ARR_OK;
  const uint8_t mv = decide(n, heading, keep, st);
  a.node = n;
  a.x = nd.x;
  a.y = nd.y;
  a.status = st;
  a.move = mv;
  if (st != ARR_OK || mv == MOVE_FINISH) return a;
  const uint8_t dd = absDir(heading, mv);
  nd.exits = (uint8_t)(nd.exits | (dbit(dd) << 4));
  h.departDir = dd;
  a.heading = dd;
  return a;
}

Arrival CourseMap::arriveFinish(int16_t x, int16_t y, uint8_t heading, uint16_t legCm, uint8_t bends,
                                const uint16_t* bendPosCm, bool keep) {
  Arrival a;
  memset(&a, 0, sizeof a);
  MapHeader& h = d_.h;
  uint8_t v = 0, dv = 0;
  if (!(h.state & ST_RETURNING) && edgeAt(h.curNode, h.departDir, &v, &dv) >= 0) heading = opposite(dv);
  const uint8_t arr = opposite(heading);
  uint8_t n = h.finishNode;  // only one finish box: always the same node
  if (n == NO_NODE) {
    n = addNode(x, y);
    if (n == NO_NODE) {
      a.status = ARR_MAP_FULL;
      return a;
    }
    d_.nodes[n].flags = (uint8_t)(d_.nodes[n].flags | NF_FINISH);
    h.finishNode = n;
    a.created = true;
  }
  Node& nd = d_.nodes[n];
  nd.exits = (uint8_t)(nd.exits | dbit(arr) | (dbit(arr) << 4));
  if (!(h.state & ST_RETURNING) &&
      !addEdge(h.curNode, h.departDir, n, arr, legCm, bends, (h.state & ST_LEG_APPROX) != 0,
               bendPosCm)) {
    a.status = ARR_MAP_FULL;
    return a;
  }
  h.state = 0;
  h.curNode = n;
  a.node = n;
  a.x = nd.x;
  a.y = nd.y;
  uint8_t st = ARR_OK;
  a.move = keep ? decide(n, heading, true, st) : (uint8_t)MOVE_FINISH;
  if (st != ARR_OK) a.move = MOVE_FINISH;  // nothing reachable: we are at the finish anyway
  if (a.move != MOVE_FINISH) {
    const uint8_t dd = absDir(heading, a.move);
    h.departDir = dd;
    a.heading = dd;
  }
  return a;
}

void CourseMap::arriveDeadEnd() {
  MapHeader& h = d_.h;
  // A dead end confirmed over ~3 cm of black is physical truth. Marking it even on a corridor
  // the map believes in stops the explorer from ever re-driving it (no livelock); the planner
  // then routes around it.
  d_.nodes[h.curNode].flags = (uint8_t)(d_.nodes[h.curNode].flags | dbit(h.departDir));
  h.state = (uint8_t)((h.state | ST_RETURNING) & ~ST_LEG_APPROX);
}

}  // namespace maze
