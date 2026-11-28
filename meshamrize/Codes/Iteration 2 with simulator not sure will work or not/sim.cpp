// Host physics simulator for the Meshmerize firmware.
// The real .ino is #included below and driven through simulated pins, ADC, mux,
// motors, buttons and clock.  Build:  g++ -O2 -I stubs -include ard.h sim.cpp
#include <vector>
#include <random>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <string>
#include <queue>
#include <map>
#include <set>
#include <functional>
#include <EEPROM.h>

// ---------------------------------------------------------------- world
struct Rect { double x0, y0, x1, y1; };
struct Seg  { double x1, y1, x2, y2; };
static std::vector<Seg> segs;
static std::vector<Rect> rects;
static Rect boxR;
static bool lineBlack = false;
static const double LINE_W = 30.0;      // mm

static void buildRects() {
  rects.clear();
  for (auto &s : segs) {
    Rect r{std::min(s.x1, s.x2) - LINE_W / 2, std::min(s.y1, s.y2) - LINE_W / 2,
           std::max(s.x1, s.x2) + LINE_W / 2, std::max(s.y1, s.y2) + LINE_W / 2};
    rects.push_back(r);
  }
  rects.push_back(boxR);
}
static inline bool onLineMat(double x, double y) {
  for (auto &r : rects) if (x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1) return true;
  return false;
}

// ---------------------------------------------------------------- robot
static const double PITCH = 9.0;        // mm between centre sensors
static double D_AXLE = 80.0;            // sensor centre row ahead of axle
static double TRACK_W = 100.0;          // wheel separation
static double K_SPEED = 4.5, DEADBAND = 25;   // mm/s per PWM above deadband
static double rx, ry, rphi;             // axle centre
static double vL = 0, vR = 0, odo = 0;
static uint8_t pinVal[40]; static int pwmVal[40];
static bool btnDown[3] = {false, false, false};   // order: A0 select, A1 down, A2 up
static uint64_t simUs = 0, physPend = 0;
uint8_t ADCSRA = 0;
uint8_t eeprom_mem[1024];
EEPROMClass EEPROM;

static const double SENS_U[14] = {-68,-61,-50,-35,-25,-15,-5,5,15,25,35,50,61,68};
static const double SETBACK[14] = {4.5,2.6,1.3,0,0,0,0,0,0,0,0,1.3,2.6,4.5};
static double darkL[14], brightL[14];
static std::mt19937 rng(1);
static double noiseSigma = 6.0;

static void sensorWorld(int i, double &sx, double &sy) {
  double f = D_AXLE - SETBACK[i] * PITCH;
  double r = SENS_U[i] / 10.0 * PITCH;
  sx = rx + cos(rphi) * f + sin(rphi) * r;
  sy = ry + sin(rphi) * f - cos(rphi) * r;
}
static int sensorADC(int i) {
  double sx, sy; sensorWorld(i, sx, sy);
  static const double off[5][2] = {{0,0},{2.5,0},{-2.5,0},{0,2.5},{0,-2.5}};
  int c = 0;
  for (auto &o : off) if (onLineMat(sx + o[0], sy + o[1])) c++;
  double cov = c / 5.0;
  double refl = lineBlack ? (brightL[i] - cov * (brightL[i] - darkL[i]))   // black line on white
                          : (darkL[i] + cov * (brightL[i] - darkL[i]));    // white line on black
  std::normal_distribution<double> nd(0, noiseSigma);
  double v = refl + nd(rng);
  if (v < 0) v = 0; if (v > 1023) v = 1023;
  return (int)v;
}

static double motorTarget(int fwd, int bwd, int pwm, double &tau) {
  bool f = pinVal[fwd], b = pinVal[bwd];
  if (f && b) { tau = 0.008; return 0; }
  if (!f && !b) { tau = 0.06; return 0; }
  double sp = K_SPEED * std::max(0, pwm - (int)DEADBAND);
  tau = 0.025;
  return f ? sp : -sp;
}
static void integrate(double dt) {
  double tl, tr, tauL, tauR;
  tl = motorTarget(3, 9, pwmVal[5], tauL);
  tr = motorTarget(10, 11, pwmVal[6], tauR);
  vL += (tl - vL) * (1 - exp(-dt / tauL));
  vR += (tr - vR) * (1 - exp(-dt / tauR));
  double v = (vL + vR) / 2, w = (vR - vL) / TRACK_W;
  double mid = rphi + w * dt / 2;
  rx += v * cos(mid) * dt; ry += v * sin(mid) * dt; rphi += w * dt;
  odo += fabs(v) * dt;
}
static void flushPhys() {
  double left = physPend * 1e-6; physPend = 0;
  while (left > 1e-9) { double d = std::min(left, 0.001); integrate(d); left -= d; }
}
// ---- explored-edge oracle: which maze edges did the dry run actually drive?
struct GEdge { int a, b; double len; bool vis; };
static std::vector<std::pair<double,double>> gpts;
static std::vector<GEdge> gedges;
static void buildEdgeGraph() {
  gpts.clear(); gedges.clear();
  auto addp = [&](double x, double y) { for (auto &p : gpts) if (fabs(p.first - x) < 1 && fabs(p.second - y) < 1) return; gpts.push_back({x, y}); };
  for (auto &s : segs) { addp(s.x1, s.y1); addp(s.x2, s.y2); }
  for (auto &a : segs) for (auto &b : segs) {
    bool av = fabs(a.x1 - a.x2) < 1e-6, bv = fabs(b.x1 - b.x2) < 1e-6;
    if (av == bv) continue;
    const Seg &v = av ? a : b, &h = av ? b : a;
    double X = v.x1, Y = h.y1;
    if (X >= std::min(h.x1, h.x2) - 1 && X <= std::max(h.x1, h.x2) + 1 && Y >= std::min(v.y1, v.y2) - 1 && Y <= std::max(v.y1, v.y2) + 1) addp(X, Y);
  }
  int n = gpts.size();
  for (auto &s : segs) {
    std::vector<std::pair<double,int>> on;
    bool horiz = fabs(s.y1 - s.y2) < 1e-6;
    for (int i = 0; i < n; i++) {
      double x = gpts[i].first, y = gpts[i].second;
      bool inx = x >= std::min(s.x1, s.x2) - 1 && x <= std::max(s.x1, s.x2) + 1;
      bool iny = y >= std::min(s.y1, s.y2) - 1 && y <= std::max(s.y1, s.y2) + 1;
      if (inx && iny && ((horiz && fabs(y - s.y1) < 1) || (!horiz && fabs(x - s.x1) < 1))) on.push_back({horiz ? x : y, i});
    }
    std::sort(on.begin(), on.end());
    for (size_t k = 0; k + 1 < on.size(); k++) gedges.push_back({on[k].second, on[k + 1].second, on[k + 1].first - on[k].first, false});
  }
}
static void markVisited() {
  for (auto &e : gedges) {
    if (e.vis) continue;
    double x1 = gpts[e.a].first, y1 = gpts[e.a].second, x2 = gpts[e.b].first, y2 = gpts[e.b].second;
    double dx = x2 - x1, dy = y2 - y1, L2 = dx * dx + dy * dy;
    double t = ((rx - x1) * dx + (ry - y1) * dy) / L2;
    if (t < 0.15 || t > 0.85) continue;
    double px = x1 + t * dx, py = y1 + t * dy;
    if (hypot(rx - px, ry - py) < 30) e.vis = true;
  }
}
static double exploredShortest(double sx, double sy, double ex, double ey, bool onlyVisited) {
  int n = gpts.size();
  std::vector<std::vector<std::pair<int,double>>> adj(n);
  for (auto &e : gedges) if (!onlyVisited || e.vis) { adj[e.a].push_back({e.b, e.len}); adj[e.b].push_back({e.a, e.len}); }
  auto nearest = [&](double x, double y) { int b = 0; double bd = 1e18; for (int i = 0; i < n; i++) { double d = hypot(gpts[i].first - x, gpts[i].second - y); if (d < bd) { bd = d; b = i; } } return b; };
  int s = nearest(sx, sy), e = nearest(ex, ey);
  std::vector<double> dist(n, 1e18); dist[s] = 0;
  std::priority_queue<std::pair<double,int>, std::vector<std::pair<double,int>>, std::greater<>> pq; pq.push({0, s});
  while (!pq.empty()) { auto [d, u] = pq.top(); pq.pop(); if (d > dist[u]) continue; for (auto &[w, c] : adj[u]) if (d + c < dist[w]) { dist[w] = c + d; pq.push({dist[w], w}); } }
  return dist[e] > 1e17 ? -1 : dist[e];
}
static double truthEndX = 0, truthEndY = 0, truthStartX = 0, truthStartY = 0, exTruth = -1;
static void hookScript();
static void advance(uint32_t us) { simUs += us; physPend += us; if (physPend >= 250) flushPhys(); hookScript(); }

void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t p, uint8_t v) { pinVal[p] = v; advance(4); }
void analogWrite(uint8_t p, int v) { pwmVal[p] = v; advance(4); }
int digitalRead(uint8_t p) {
  advance(3);
  if (p == A0) return btnDown[0] ? LOW : HIGH;
  if (p == A1) return btnDown[1] ? LOW : HIGH;
  if (p == A2) return btnDown[2] ? LOW : HIGH;
  return pinVal[p];
}
int analogRead(uint8_t p) {
  if (p != A7) return 0;
  flushPhys();
  int ch = pinVal[4] | (pinVal[7] << 1) | (pinVal[8] << 2) | (pinVal[12] << 3);
  advance(28);
  return (ch < 14) ? sensorADC(ch) : 0;
}
uint32_t millis() { return (uint32_t)(simUs / 1000); }
uint32_t micros() { advance(3); return (uint32_t)simUs; }
void delay(uint32_t ms) { advance(ms * 1000); }
void delayMicroseconds(uint32_t us) { advance(us); }

static double nodePhysX[64], nodePhysY[64];
static void simNodePhys(int id);
#define SIM_DEBUG 1
#define SIMLOG(...) do { if (getenv("GLOG")) fprintf(stderr, __VA_ARGS__); } while (0)
// ---------------------------------------------------------------- firmware under test
#include FIRMWARE

static void simNodePhys(int id) { nodePhysX[id] = rx + cos(rphi) * D_AXLE; nodePhysY[id] = ry + sin(rphi) * D_AXLE; }
// ---------------------------------------------------------------- scenario helpers
struct Pose { double x, y, phi; };
static Pose startPose;           // AXLE pose at START
static double truthLen = 0;
static std::string scName = "sample";

static void placeRobot(const Pose &p) { rx = p.x; ry = p.y; rphi = p.phi; vL = vR = 0; }
static bool insideBoxAtSensors(double margin) {
  double sx = rx + cos(rphi) * D_AXLE, sy = ry + sin(rphi) * D_AXLE;
  return sx >= boxR.x0 - margin && sx <= boxR.x1 + margin && sy >= boxR.y0 - margin && sy <= boxR.y1 + margin;
}

// ---- results
struct Res {
  bool calOK = false; int ref = 0;
  bool dryEnd = false; double dryT = 0, dryOdo = 0; std::string dryPath, kind; int nodes = 0; bool amb = false, bad = false;
  bool actEnd = false; double actT = 0, actOdo = 0; bool mism = false;
  int ledViol = 0; bool ledOnBoxDry = false, ledOnBoxAct = false;
  bool timeout = false; int why = 0;
} R;

static bool trace = false;
static int ovr[40]; static bool ovrSet[40];
static bool allDone = false;
static double simT() { return simUs * 1e-6; }
static bool prevLed = false;
static int lastNodeCount = -1;

static void report() {
  exTruth = exploredShortest(truthStartX, truthStartY, truthEndX, truthEndY, true) - 30;
  printf("%s ref=%d | DRY %s t=%.1fs odo=%.0fmm kind=%s nodes=%d amb=%d bad=%d(%d) path=%s | ACT %s t=%.1fs odo=%.0fmm ratio=%.2f mism=%d | truth=%.0fmm exTruth=%.0fmm ratioEx=%.2f ledViol=%d ledOnBox=%d/%d%s\n",
         scName.c_str(), R.ref, R.dryEnd ? "OK" : "FAIL", R.dryT, R.dryOdo, R.kind.c_str(), R.nodes, R.amb, R.bad, R.why, R.dryPath.c_str(),
         R.actEnd ? "OK" : "FAIL", R.actT, R.actOdo, truthLen > 0 ? R.actOdo / truthLen : 0.0, R.mism, truthLen, exTruth, exTruth > 0 ? R.actOdo / exTruth : 0.0, R.ledViol,
         R.ledOnBoxDry, R.ledOnBoxAct, R.timeout ? " TIMEOUT" : "");
  fflush(stdout);
}
static void finishNow() { report(); exit(0); }
static double releaseAt[3] = {0, 0, 0};
static void tapBtn(int b, double hold = 0.12) { btnDown[b] = true; releaseAt[b] = simT() + hold; }
static int phase = 0; static double phaseT0 = 0;
static void gotoPhase(int p) { phase = p; phaseT0 = simT(); }
static bool boostOnArg = false;

static void hookScript() {
  double t = simT();
  for (int b = 0; b < 3; b++) if (btnDown[b] && t >= releaseAt[b]) btnDown[b] = false;
  if (endLedOn && !prevLed) { if (!insideBoxAtSensors(25.0)) R.ledViol++; }
  prevLed = endLedOn;
  if (trace && (int)nodeCount != lastNodeCount) {
    lastNodeCount = nodeCount;
    fprintf(stderr, "t=%.2f node#%d J=%d pos=(%.0f,%.0f) phi=%.0f graph=%d bad=%d(%d) hd=%d g=(%d,%d) path=%.*s\n", t, (int)nodeCount, junctionCount,
            rx, ry, rphi * 57.2958, nNodes, graphBad, graphWhy, gHead, gX, gY, pathLen, path);
  }
  if (getenv("TWIN")) { static double lastP=0; double a=atof(getenv("TWIN")), b=atof(getenv("TWIN")+strcspn(getenv("TWIN"),",")+1); if (t>=a && t<=b && t-lastP>0.03) { lastP=t; char bb[15]; for(int i=0;i<14;i++) bb[i]=(actMask>>i&1)?'1':'0'; bb[14]=0; fprintf(stderr,"  t=%.2f pos=(%.0f,%.0f) phi=%.0f mask=%s cnt=%d state=%d armed=%d spd=%d\n",t,rx,ry,rphi*57.2958,bb,actCnt,(int)state,nodeArmed,curSpeed);} }
  if (state == STATE_DRY_RUN && !gedges.empty()) markVisited();
  if (t > 520) { R.timeout = true; finishNow(); }
  double pt = t - phaseT0;
  switch (phase) {
    case 0:                                           // boot, overrides, start calibration
      if (t > 0.3) {
        for (int i = 0; i < 40; i++) if (ovrSet[i]) cfg[i] = ovr[i];
        if (boostOnArg) boostMode = true;
        placeRobot(startPose); tapBtn(0); gotoPhase(1);
      } break;
    case 1:                                           // CAL1: centred on the line
      if (scr == SCR_CAL1) { placeRobot(startPose); if (pt > 1.5) { tapBtn(0); gotoPhase(2); } else if (pt > 3.0) {} }
      else if (pt > 5) { finishNow(); }
      break;
    case 2:                                           // CAL2: wait for screen, then rock the bot
      if (scr == SCR_CAL2) {
        static double t2 = -1; if (t2 < 0) t2 = t;
        double tt = t - t2;
        double lat = 58.0 * sin(2 * M_PI * tt / 2.3), rot = 0.55 * sin(2 * M_PI * tt / 3.1 + 0.8);
        rx = startPose.x - sin(startPose.phi) * lat; ry = startPose.y + cos(startPose.phi) * lat;
        rphi = startPose.phi + rot; vL = vR = 0;
        if (tt > 8.0) { tapBtn(0); gotoPhase(3); }
      } break;
    case 3:                                           // wait for lock -> menu, then choose DRY
      if (state == STATE_IDLE && scr == SCR_MENU && pt > 2.5) {
        R.calOK = calValid; R.ref = refWidth; placeRobot(startPose);
        if (!calValid) { finishNow(); return; }
        tapBtn(1); gotoPhase(4);
      } break;
    case 4:
      if (pt > 0.6) { tapBtn(0); odo = 0; gotoPhase(5); } break;
    case 5:                                           // dry run in progress
      if (state == STATE_FINISHED) {
        R.dryEnd = true; R.dryT = runFinalMs / 1000.0; R.kind = std::string(1, pathKind);
        R.dryPath = std::string(path, pathLen); R.nodes = nNodes; R.amb = graphAmbig; R.bad = graphBad; R.why = graphWhy; R.dryOdo = odo;
        R.ledOnBoxDry = insideBoxAtSensors(25); gotoPhase(6);
      } else if (state == STATE_IDLE && pt > 3) { R.dryPath = std::string(path, pathLen); finishNow(); }
      else if (pt > 215) { R.dryPath = std::string(path, pathLen); finishNow(); }
      break;
    case 6: if (pt > 0.4) { tapBtn(0); gotoPhase(7); } break;       // leave FINISHED
    case 7: if (state == STATE_IDLE && pt > 0.8) { placeRobot(startPose); tapBtn(1); gotoPhase(8); } break;
    case 8: if (pt > 0.6) { tapBtn(0); odo = 0; gotoPhase(9); } break;
    case 9:                                           // actual run
      if (state == STATE_FINISHED) {
        R.actEnd = true; R.actT = runFinalMs / 1000.0; R.actOdo = odo; R.mism = mismatchFlag;
        R.ledOnBoxAct = insideBoxAtSensors(25); finishNow();
      } else if (state == STATE_IDLE && pt > 3) { R.mism = mismatchFlag; finishNow(); }
      else if (pt > 170) { R.mism = mismatchFlag; finishNow(); }
      break;
  }
}

// ---- cleaner scripted driver (replaces the above phases 3..6 logic with explicit sequencing)
static void waitSim(double sec) { double t0 = simT(); while (simT() - t0 < sec && !allDone) { loop(); advance(200); } }
static bool waitState(State s, double maxSec) {
  double t0 = simT();
  while (state != s && simT() - t0 < maxSec && !allDone) { loop(); advance(200); }
  return state == s;
}

// ---------------------------------------------------------------- maps
static void addSeg(double x1, double y1, double x2, double y2) { segs.push_back({x1, y1, x2, y2}); }

// rulebook arena (Fig. 1) re-created from the PDF image: px -> mm
static double PX(double px) { return (px - 150) / 2.8 * 10.0; }
static double PY(double py) { return (py - 322) / 2.73 * 10.0; }
static void H(double y, double xa, double xb) { addSeg(PX(xa), -PY(y), PX(xb), -PY(y)); }
static void V(double x, double ya, double yb) { addSeg(PX(x), -PY(ya), PX(x), -PY(yb)); }
static void buildSample() {
  segs.clear();
  H(383, 205, 745); V(205, 383, 497); H(497, 205, 290); V(290, 383, 680); H(597, 205, 480);
  V(370, 597, 760); H(680, 370, 478); V(390, 383, 497); H(497, 390, 480); V(480, 383, 597);
  V(563, 383, 565); H(480, 563, 745); V(745, 383, 655); H(568, 648, 745); V(648, 480, 568);
  H(655, 563, 745); V(650, 655, 762); H(762, 507, 730); V(507, 762, 842); V(590, 762, 948);
  H(870, 590, 668); H(680, 205, 290); V(205, 680, 872); H(872, 205, 288);
  // END box 40x40cm at px x 288..393, y 818..925
  boxR = {PX(288), -PY(925), PX(393), -PY(818)};
  // START: stub end at px 668 heading west.  sensor row 30mm inside the line end.
  double sx = PX(668) - 15.0 - 15.0, sy = -PY(870);     // line end cap is 15mm beyond px 668
  startPose = {sx + D_AXLE, sy, M_PI};                  // axle is behind (east of) the sensors
}

// ---- random maze generator (grid with random spacing, loops, dead ends) ---
struct MazeGen {
  std::mt19937 g;
  MazeGen(int seed) : g(seed) {}
  double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); }
  int I(int a, int b) { return std::uniform_int_distribution<int>(a, b)(g); }
};
static bool genMaze(int seed, double loopP) {
  MazeGen mg(seed * 7919 + 13);
  for (int attempt = 0; attempt < 400; attempt++) {
    int nx = mg.I(4, 6), ny = mg.I(4, 6);
    std::vector<double> xs(nx), ys(ny);
    double x = 200; for (int i = 0; i < nx; i++) { xs[i] = x; x += mg.U(130, 380); }
    double y = 200; for (int j = 0; j < ny; j++) { ys[j] = y; y += mg.U(130, 380); }
    if (xs[nx - 1] > 2100 || ys[ny - 1] > 2100) continue;
    auto id = [&](int i, int j) { return j * nx + i; };
    std::vector<std::pair<int,int>> edges, tree, extra;
    for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) {
      if (i + 1 < nx) edges.push_back({id(i, j), id(i + 1, j)});
      if (j + 1 < ny) edges.push_back({id(i, j), id(i, j + 1)});
    }
    std::shuffle(edges.begin(), edges.end(), mg.g);
    std::vector<int> par(nx * ny); for (int k = 0; k < nx * ny; k++) par[k] = k;
    std::function<int(int)> fd = [&](int a) { return par[a] == a ? a : par[a] = fd(par[a]); };
    for (auto &e : edges) { int a = fd(e.first), b = fd(e.second); if (a != b) { par[a] = b; tree.push_back(e); } else extra.push_back(e); }
    std::vector<std::pair<int,int>> use = tree;
    for (auto &e : extra) if (mg.U(0, 1) < loopP) use.push_back(e);
    // degree
    std::vector<int> deg(nx * ny, 0);
    for (auto &e : use) { deg[e.first]++; deg[e.second]++; }
    std::vector<int> leaves; for (int k = 0; k < nx * ny; k++) if (deg[k] == 1) leaves.push_back(k);
    if (leaves.size() < 2) continue;
    segs.clear();
    for (auto &e : use) {
      int a = e.first, b = e.second;
      addSeg(xs[a % nx], ys[a / nx], xs[b % nx], ys[b / nx]);
    }
    buildRects();
    std::shuffle(leaves.begin(), leaves.end(), mg.g);
    // pick END leaf with room for the box
    int endLeaf = -1; double edx = 0, edy = 0;
    for (int lf : leaves) {
      int i = lf % nx, j = lf / nx; double px = xs[i], py = ys[j];
      // direction of its only edge
      int nb = -1; for (auto &e : use) { if (e.first == lf) nb = e.second; if (e.second == lf) nb = e.first; }
      double dx = xs[nb % nx] - px, dy = ys[nb / nx] - py; double L = hypot(dx, dy); dx /= L; dy /= L;
      double ox = -dx, oy = -dy;                       // box goes opposite to the edge
      Rect b;
      if (fabs(ox) > 0.5) { b = {ox > 0 ? px : px - 400, py - 200, ox > 0 ? px + 400 : px, py + 200}; }
      else                { b = {px - 200, oy > 0 ? py : py - 400, px + 200, oy > 0 ? py + 400 : py}; }
      if (b.x0 < 10 || b.y0 < 10 || b.x1 > 2290 || b.y1 > 2290) continue;
      bool clash = false;
      for (auto &r : rects) {
        Rect e2{r.x0 - 130, r.y0 - 130, r.x1 + 130, r.y1 + 130};
        // allow touching only the leaf's own segment end region
        bool ov = !(b.x1 < e2.x0 || b.x0 > e2.x1 || b.y1 < e2.y0 || b.y0 > e2.y1);
        if (ov) {
          // is r the leaf's own segment? (contains leaf point)
          bool own = (px >= r.x0 - 1 && px <= r.x1 + 1 && py >= r.y0 - 1 && py <= r.y1 + 1);
          if (!own) { clash = true; break; }
        }
      }
      if (clash) continue;
      endLeaf = lf; boxR = b; edx = dx; edy = dy; break;
    }
    if (endLeaf < 0) continue;
    // start leaf: any other leaf
    int startLeaf = -1; for (int lf : leaves) if (lf != endLeaf) { startLeaf = lf; break; }
    if (startLeaf < 0) continue;
    {
      int i = startLeaf % nx, j = startLeaf / nx; double px = xs[i], py = ys[j];
      int nb = -1; for (auto &e : use) { if (e.first == startLeaf) nb = e.second; if (e.second == startLeaf) nb = e.first; }
      double dx = xs[nb % nx] - px, dy = ys[nb / nx] - py; double L = hypot(dx, dy); dx /= L; dy /= L;
      truthStartX = px; truthStartY = py;
      double sx = px + dx * 30.0, sy = py + dy * 30.0;                  // sensors 30mm inside the line end
      double phi = atan2(dy, dx);
      startPose = {sx - cos(phi) * D_AXLE, sy - sin(phi) * D_AXLE, phi};
    }
    truthEndX = xs[endLeaf % nx]; truthEndY = ys[endLeaf / nx];
    // truth shortest length (Dijkstra on the grid graph)
    {
      std::vector<std::vector<std::pair<int,double>>> adj(nx * ny);
      for (auto &e : use) {
        double L = hypot(xs[e.first % nx] - xs[e.second % nx], ys[e.first / nx] - ys[e.second / nx]);
        adj[e.first].push_back({e.second, L}); adj[e.second].push_back({e.first, L});
      }
      std::vector<double> dist(nx * ny, 1e18); dist[startLeaf] = 0;
      std::priority_queue<std::pair<double,int>, std::vector<std::pair<double,int>>, std::greater<>> pq; pq.push({0, startLeaf});
      while (!pq.empty()) { auto [d, u] = pq.top(); pq.pop(); if (d > dist[u]) continue; for (auto &[w, c] : adj[u]) if (d + c < dist[w]) { dist[w] = d + c; pq.push({dist[w], w}); } }
      truthLen = dist[endLeaf] - 30.0;
    }
    buildRects();
    (void)edx; (void)edy;
    return true;
  }
  return false;
}

// truth length for the sample map: Dijkstra on the segment graph
static double truthFromSegs(double sx, double sy, double ex, double ey) {
  std::vector<std::pair<double,double>> pts;
  auto addp = [&](double x, double y) { for (auto &p : pts) if (fabs(p.first - x) < 1 && fabs(p.second - y) < 1) return; pts.push_back({x, y}); };
  for (auto &s : segs) { addp(s.x1, s.y1); addp(s.x2, s.y2); }
  for (auto &a : segs) for (auto &b : segs) {
    bool av = fabs(a.x1 - a.x2) < 1e-6, bv = fabs(b.x1 - b.x2) < 1e-6;
    if (av == bv) continue;
    const Seg &v = av ? a : b, &h = av ? b : a;
    double X = v.x1, Y = h.y1;
    if (X >= std::min(h.x1, h.x2) - 1 && X <= std::max(h.x1, h.x2) + 1 && Y >= std::min(v.y1, v.y2) - 1 && Y <= std::max(v.y1, v.y2) + 1) addp(X, Y);
  }
  int n = pts.size();
  std::vector<std::vector<std::pair<int,double>>> adj(n);
  for (auto &s : segs) {
    std::vector<std::pair<double,int>> on;
    for (int i = 0; i < n; i++) {
      double x = pts[i].first, y = pts[i].second;
      bool inx = x >= std::min(s.x1, s.x2) - 1 && x <= std::max(s.x1, s.x2) + 1;
      bool iny = y >= std::min(s.y1, s.y2) - 1 && y <= std::max(s.y1, s.y2) + 1;
      bool horiz = fabs(s.y1 - s.y2) < 1e-6;
      if (inx && iny && ((horiz && fabs(y - s.y1) < 1) || (!horiz && fabs(x - s.x1) < 1))) on.push_back({horiz ? x : y, i});
    }
    std::sort(on.begin(), on.end());
    for (size_t k = 0; k + 1 < on.size(); k++) { double L = on[k + 1].first - on[k].first; adj[on[k].second].push_back({on[k + 1].second, L}); adj[on[k + 1].second].push_back({on[k].second, L}); }
  }
  auto nearest = [&](double x, double y) { int b = 0; double bd = 1e18; for (int i = 0; i < n; i++) { double d = hypot(pts[i].first - x, pts[i].second - y); if (d < bd) { bd = d; b = i; } } return b; };
  int s = nearest(sx, sy), e = nearest(ex, ey);
  std::vector<double> dist(n, 1e18); dist[s] = 0;
  std::priority_queue<std::pair<double,int>, std::vector<std::pair<double,int>>, std::greater<>> pq; pq.push({0, s});
  while (!pq.empty()) { auto [d, u] = pq.top(); pq.pop(); if (d > dist[u]) continue; for (auto &[w, c] : adj[u]) if (d + c < dist[w]) { dist[w] = d + c; pq.push({dist[w], w}); } }
  return dist[e];
}


// ---------------------------------------------------------------- main
int main(int argc, char **argv) {
  std::string mapName = "sample"; int seed = 1; double loopP = 0.3; int planner = -1;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--map" && i + 1 < argc) mapName = argv[++i];
    else if (a == "--seed" && i + 1 < argc) seed = atoi(argv[++i]);
    else if (a == "--loop" && i + 1 < argc) loopP = atof(argv[++i]);
    else if (a == "--black") lineBlack = true;
    else if (a == "--trace") trace = true;
    else if (a == "--boost") {}
    else if (a == "--set" && i + 2 < argc) { int idx = atoi(argv[++i]); ovr[idx] = atoi(argv[++i]); ovrSet[idx] = true; }
    else if (a == "--noise" && i + 1 < argc) noiseSigma = atof(argv[++i]);
    else if (a == "--daxle" && i + 1 < argc) D_AXLE = atof(argv[++i]);
  }
  (void)planner;
  memset(eeprom_mem, 0xFF, sizeof(eeprom_mem));
  rng.seed(seed + 100);
  std::uniform_real_distribution<double> ud(0, 1);
  for (int i = 0; i < 14; i++) { darkL[i] = 60 + ud(rng) * 100; brightL[i] = 650 + ud(rng) * 250; }

  if (mapName == "sample") {
    buildSample(); buildRects();
    // true shortest path: START stub end -> END box left edge attach (px 288, 872)
    truthLen = truthFromSegs(PX(668), -PY(870), PX(288), -PY(872)) - 30;
    truthStartX = PX(668); truthStartY = -PY(870); truthEndX = PX(288); truthEndY = -PY(872);
  } else {
    if (!genMaze(seed, loopP)) { printf("GENFAIL seed=%d\n", seed); return 1; }
  }
  if (getenv("DUMPMAP")) { fprintf(stderr,"START axle=(%.0f,%.0f) phi=%.0f deg  box=[%.0f..%.0f]x[%.0f..%.0f] truth=%.0f\n",startPose.x,startPose.y,startPose.phi*57.2958,boxR.x0,boxR.x1,boxR.y0,boxR.y1,truthLen); for(auto&sg:segs) fprintf(stderr,"SEG %.0f,%.0f -> %.0f,%.0f\n",sg.x1,sg.y1,sg.x2,sg.y2);} 
  scName = mapName + (mapName == "sample" ? "" : ("#" + std::to_string(seed)));
  buildEdgeGraph();
  placeRobot(startPose);
  setup();

  for (int i = 1; i < argc; i++) if (std::string(argv[i]) == "--boost") boostOnArg = true;
  for (int i = 1; i < argc; i++) if (std::string(argv[i]) == "--settingstest") {
    phase = 99;
    auto tapb = [&](int b, double hold = 0.12) { tapBtn(b, hold); double t0 = simT(); while (simT() - t0 < hold) { loop(); advance(200); } btnDown[b] = false; double t1 = simT(); while (simT() - t1 < 0.25) { loop(); advance(200); } };
    for (int k = 0; k < 10; k++) { loop(); advance(50000); }
    printf("DEFAULTS: KP=%.1f KD=%d UTURN_PWM=%d DRY=%d ACT=%d BOOST_SPD=%d boostMode=%d explore=%d boostInDry=%d nodeCreep=%d planner=%d\n", cfg[P_KP10]/10.0, cfg[P_KD], cfg[P_UTURN_PWM], cfg[P_DRY_SPD], cfg[P_ACT_SPD], cfg[P_BOOST_SPD], boostMode, cfg[P_EXPLORE], cfg[P_BOOST_DRY], cfg[P_NODE_CREEP], cfg[P_PLANNER]);
    for (int k = 0; k < 5; k++) tapb(1);              // DOWN x5 -> SETTINGS item
    printf("after 5xDOWN: menuItem=%d state=%d\n", menuItem, (int)state);
    tapb(0);                                          // SELECT -> settings screen (KP)
    printf("after SELECT: menuItem=%d state=%d cfgSel=%d\n", menuItem, (int)state, cfgSel);
    for (int k = 0; k < 3; k++) tapb(2);              // UP x3  : KP 50 -> 53
    tapb(0);                                          // SELECT short -> next param (KD)
    for (int k = 0; k < 2; k++) tapb(2);              // UP x2  : KD 100 -> 110
    tapb(0, 1.1);                                     // SELECT hold -> save & exit
    for (int k = 0; k < 5; k++) tapb(1);              // DOWN x5 -> EXPLORE item
    tapb(0);                                          // SELECT -> toggle explore ON (saved)
    printf("AFTER EDIT: KP=%.1f KD=%d explore=%d state=%d\n", cfg[P_KP10]/10.0, cfg[P_KD], cfg[P_EXPLORE], (int)state);
    memset(cfg, 0, sizeof(cfg)); boostMode = true; setup();       // simulate power cycle (EEPROM persists)
    printf("AFTER REBOOT: KP=%.1f KD=%d explore=%d (EEPROM restored)\n", cfg[P_KP10]/10.0, cfg[P_KD], cfg[P_EXPLORE]);
    return 0;
  }
  while (!allDone) { loop(); advance(200); }
  if (!R.calOK) { printf("%s CALFAIL good=%d ref=%d valid=%d\n", scName.c_str(), goodCnt, refWidth, calValid); return 2; }
  report();
  return 0;
}
