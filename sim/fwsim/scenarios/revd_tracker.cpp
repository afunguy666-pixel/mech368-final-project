// Scenarios for the RevD firmware (firmware/revd/CarMain + firmware/revd/Remote),
// unmodified, on the handout field (sim/worlds/course.world). The vehicle file
// sim/vehicles/revd_tracker.vehicle models the RevD board around the sketch:
// 74HC4051 sensor mux, emitter switch Q1 (ambient/lit difference), DRV8833
// driven by mbed::PwmOut, and the ARM + 74HC74 motor latch.
//
// Operator steps, as in firmware/revd/README.md:
//   1. 'k' on the car's serial port, then push the car sideways by hand for
//      3 s so every probe crosses the tape and the floor (CALIBRATE_MS);
//   2. put the car back on the start of the track;
//   3. hold START on the remote for 1 s (ARM AUTO).
#include "Simulation.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

using namespace fwsim;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kArm = D10;       // CarMain PIN_ARM
constexpr int kRemoteStart = D3;  // Remote PIN_START
constexpr double kArmAutoMs = 6000;  // START pressed; ARM AUTO is sent 1 s later

void revdCar(Simulation& sim, bool cones) {
  sim.loadWorld("sim/worlds/course.world");
  sim.loadVehicle("sim/vehicles/revd_tracker.vehicle");
  sim.useSketch(Robot, "revd/CarMain");
  sim.useSketch(Remote, "revd/Remote", 300);
  if (!cones) sim.at(0, [](Simulation& s) { s.world().circles.clear(); }, "cones removed");

  // Calibration: the sketch samples for 3 s after 'k'. The operator slides the
  // car +-60 mm across the tape, twice, then puts it back on the start pose.
  sim.serialInput(Robot, 1500, "k");
  for (int ms = 1600; ms <= 4500; ms += 20) {
    sim.at(ms, [ms](Simulation& s) {
      Pose2 p = s.world().start;
      const double lateral = 0.060 * std::sin(2 * kPi * (ms - 1600) / 1450.0);
      p.x += lateral * std::sin(p.yaw);  // perpendicular to the heading
      p.y -= lateral * std::cos(p.yaw);
      s.vehicle().pose = p;
    });
  }
  sim.at(4800, [](Simulation& s) { s.vehicle().pose = s.world().start; }, "car put back on the start of the track");
  sim.setInput(Remote, kArmAutoMs, kRemoteStart, LOW);  // long press = ARM AUTO
  sim.setInput(Remote, kArmAutoMs + 1300, kRemoteStart, HIGH);
}

// Distance along the track polyline of the point nearest to p, and the
// distance from p to it.
std::pair<double, double> trackProgress(const World& w, Vec2 p) {
  const auto& pts = w.lines.at(0).pts;
  double bestD = 1e9, bestS = 0, s0 = 0;
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    const Vec2 a = pts[i], b = pts[i + 1];
    const double dx = b.x - a.x, dy = b.y - a.y, len = std::hypot(dx, dy);
    double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / (len * len);
    t = std::max(0.0, std::min(1.0, t));
    const double d = std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
    if (d < bestD) { bestD = d; bestS = s0 + t * len; }
    s0 += len;
  }
  return {bestS, bestD};
}

double serialTime(Simulation& sim, BoardId id, const std::string& text, double fromMs = 0) {
  for (const auto& l : sim.board(id).serialOut)
    if (l.t >= fromMs * 1000 && l.text.find(text) != std::string::npos) return l.t / 1000.0;
  return -1;
}

double speedAt(const Simulation& sim, double ms) {
  const auto& s = sim.samples();
  for (size_t i = 1; i < s.size(); ++i)
    if (s[i].t >= ms * 1000) {
      const double dt = (s[i].t - s[i - 1].t) / 1e6;
      return std::hypot(s[i].pose.x - s[i - 1].pose.x, s[i].pose.y - s[i - 1].pose.y) / dt;
    }
  return 0;
}

struct Run {
  double armedMs = -1, stoppedMs = -1;  // [ARMED] AUTO, then the first stop
  double progress = 0, length = 0;      // furthest point reached along the track (m)
  int corners = 0;                      // track corners passed
  // Sensor bar from the centreline while armed: on the straights (more than
  // 12 cm from a corner, 8 cm from the end) and through the corners.
  double straightOffset = 0, cornerOffset = 0;
  double restMs = -1;                   // first time at rest within 15 cm of the track end
  std::string stop = "(still armed)";
};

// Track progress only counts while the sensor bar stays within 6 cm of the
// line, so cutting across to another leg is not credited.
Run summarise(Simulation& sim) {
  Run r;
  r.armedMs = serialTime(sim, Robot, "[ARMED] AUTO");
  const auto& pts = sim.world().lines.at(0).pts;
  std::vector<double> cornerS;
  double s0 = 0;
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    s0 += std::hypot(pts[i + 1].x - pts[i].x, pts[i + 1].y - pts[i].y);
    if (i + 2 < pts.size()) cornerS.push_back(s0);
  }
  r.length = s0;
  for (const auto& l : sim.board(Robot).serialOut)
    if (r.armedMs >= 0 && l.t > r.armedMs * 1000 &&
        (l.text.rfind("[DISARMED]", 0) == 0 || l.text.rfind("[ESTOP]", 0) == 0)) {
      r.stoppedMs = l.t / 1000.0;
      r.stop = l.text;
      break;
    }
  if (r.armedMs < 0) return r;
  const VehicleConfig& vc = sim.vehicleConfig();
  double bx = 0, by = 0;
  for (const auto& s : vc.lineSensors) { bx += s.x; by += s.y; }
  bx /= vc.lineSensors.size();
  by /= vc.lineSensors.size();
  for (const auto& s : sim.samples()) {
    if (s.t < r.armedMs * 1000) continue;
    if (r.stoppedMs >= 0 && s.t > r.stoppedMs * 1000) break;
    const double c = std::cos(s.pose.yaw), sn = std::sin(s.pose.yaw);
    const Vec2 bar{s.pose.x + c * bx - sn * by, s.pose.y + sn * bx + c * by};
    const auto pr = trackProgress(sim.world(), bar);
    const Vec2 end = pts.back();
    if (r.restMs < 0 && std::hypot(s.pose.x - end.x, s.pose.y - end.y) < 0.15 && speedAt(sim, s.t / 1000.0) < 0.005 &&
        std::abs(s.omegaL) + std::abs(s.omegaR) < 0.1)
      r.restMs = s.t / 1000.0;
    if (pr.second > 0.06) continue;
    if (pr.first > r.progress) r.progress = pr.first;
    if (pr.first > r.length - 0.08) continue;
    const bool nearCorner = std::any_of(cornerS.begin(), cornerS.end(),
                                        [&](double c) { return std::abs(pr.first - c) < 0.12; });
    double& worst = nearCorner ? r.cornerOffset : r.straightOffset;
    worst = std::max(worst, pr.second);
  }
  r.corners = static_cast<int>(std::count_if(cornerS.begin(), cornerS.end(),
                                             [&](double s) { return r.progress > s + 0.05; }));
  return r;
}

void logRun(Simulation& sim, const Run& r) {
  char buf[300];
  std::snprintf(buf, sizeof buf,
                "armed AUTO at %.2f s; reached %.2f of %.2f m (%.0f%%), %d of %zu corners; "
                "max line offset %.1f mm on straights, %.1f mm in corners; at rest at the end %.2f s; "
                "first stop %.2f s: %s; collisions %d",
                r.armedMs / 1000, r.progress, r.length, 100 * r.progress / r.length, r.corners,
                sim.world().lines.at(0).pts.size() - 2, r.straightOffset * 1000, r.cornerOffset * 1000,
                r.restMs / 1000, r.stoppedMs / 1000, r.stop.c_str(), sim.vehicle().collisions);
  sim.log("check", buf);
}

void startupChecks(Simulation& sim) {
  FWSIM_CHECK(sim, sim.serialContains(Robot, "line cal OK"), "hand sweep calibrates all four line probes");
  FWSIM_CHECK(sim, sim.steady(Robot, kArm, LOW, 50, kArmAutoMs), "ARM stays low until the remote arms AUTO");
  FWSIM_CHECK(sim, serialTime(sim, Robot, "[ARMED] AUTO") > kArmAutoMs + 900,
              "remote START held 1 s arms AUTO over BLE");
}
}  // namespace

FWSIM_SCENARIO(revd_track_serpentine, "RevD CarMain + Remote: handout field without cones, start to end") {
  revdCar(sim, false);
  sim.runUntil(80000);
  const Run r = summarise(sim);
  logRun(sim, r);
  startupChecks(sim);
  FWSIM_CHECK(sim, r.progress > r.length - 0.10, "follows the line to within 10 cm of the end");
  FWSIM_CHECK(sim, r.corners == 6, "takes all six 90-degree corners");
  FWSIM_CHECK(sim, r.straightOffset < 0.015, "sensor bar within 15 mm of the line centre on the straights");
  FWSIM_CHECK(sim, r.cornerOffset < 0.04, "sensor bar within 40 mm of the line centre through the corners");
  FWSIM_CHECK(sim, sim.vehicle().collisions == 0, "no collisions with the border");
  // CarMain has no end-of-track logic: it stops either because the obstacle
  // pair sees the field border (obstacleStep, still armed) or by "line lost".
  FWSIM_CHECK(sim, r.restMs > 0 && r.restMs < 60000, "comes to rest within 15 cm of the end, inside 60 s");
  FWSIM_CHECK(sim, speedAt(sim, 79900) < 0.01, "robot still at rest at 80 s");
}

FWSIM_SCENARIO(revd_track_cones, "RevD CarMain + Remote: handout field with cones; obstacleStep() stops and waits") {
  revdCar(sim, true);
  sim.runUntil(40000);
  const Run r = summarise(sim);
  logRun(sim, r);
  startupChecks(sim);
  const auto& cone = sim.world().circles.at(0);  // cone_left_leg, first on the track
  const Pose2 p = sim.vehicle().pose;
  const double nose = std::hypot(p.x + 0.07825 * std::cos(p.yaw) - cone.c.x,
                                 p.y + 0.07825 * std::sin(p.yaw) - cone.c.y) - cone.r;
  char buf[120];
  std::snprintf(buf, sizeof buf, "sensor line stopped %.1f cm from the first cone", nose * 100);
  sim.log("check", buf);
  FWSIM_CHECK(sim, sim.vehicle().collisions == 0, "no collision with the first cone");
  FWSIM_CHECK(sim, nose > 0.02 && nose < 0.15, "waits 2-15 cm in front of the first cone");
  FWSIM_CHECK(sim, speedAt(sim, 39900) < 0.01 && sim.levelAt(Robot, kArm, 39900) == HIGH,
              "still armed in AUTO, stopped (the sketch has no detour)");
}

FWSIM_SCENARIO(revd_remote_power_off, "RevD: remote loses power in AUTO; the car must drop ARM within 500 ms") {
  revdCar(sim, false);
  sim.powerOff(Remote, 12000);
  sim.runUntil(14000);
  const double last = sim.lastCommandDelivered(12000);
  double low = -1;
  for (const auto& pin : sim.board(Robot).pinLog)
    if (pin.pin == kArm && pin.value == LOW && pin.t >= last * 1000) { low = pin.t / 1000.0; break; }
  char buf[160];
  std::snprintf(buf, sizeof buf, "last delivered command %.2f ms, ARM low %.2f ms, elapsed %.2f ms", last, low,
                low - last);
  sim.log("check", buf);
  startupChecks(sim);
  FWSIM_CHECK(sim, sim.levelAt(Robot, kArm, 11900) == HIGH && speedAt(sim, 11900) > 0.05,
              "car was running in AUTO before the remote died");
  FWSIM_CHECK(sim, low > 0 && low - last <= 520, "ARM low within 500 ms (+1 control tick) of the last command");
  FWSIM_CHECK(sim, sim.serialContains(Robot, "[ESTOP] BLE link lost"), "reason reported as BLE link lost");
  FWSIM_CHECK(sim, speedAt(sim, 13900) < 0.01, "wheels at rest");
}
