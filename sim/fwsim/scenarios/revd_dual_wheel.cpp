// firmware/revd/RevD_DualWheelBench, unmodified, against the motor and floor
// model identified from the 2026-12-02 trials (sim/vehicles/revd_dual_wheel.vehicle,
// data in sim/data/revd-20261202, write-up in docs/REVD_DUAL_WHEEL_SIM.zh-CN.md).
//
// Each scenario types the same serial lines as trials/Run-Trial.ps1:
//   h, pid <left gains>, cpr 2775.6666666666665, [axis 1 for turns], <command>
// and reads back the CSV the sketch prints when the trial ends. The checks are
// the behaviour the firmware must show; the numbers that are compared with the
// real car are printed as "metric" lines and in the .log.
#include "Simulation.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

using namespace fwsim;

namespace {
constexpr int kArm = D10;  // PIN_ARM
constexpr double kCommandMs = 700;  // when the trial command is typed

struct Row { double ms, tl, wl, tr, wr, pl, pr, yaw, gz; };
struct Trial {
  std::vector<Row> rows;
  std::string end;          // text after "# end "
  double acceptedMs = -1;   // virtual time of "# accepted"
  double endMs = -1;        // virtual time of "# end"
  bool complete() const { return end.rfind("complete", 0) == 0; }
  std::string reason() const { return end.substr(0, end.find(' ')); }
  // Index of the first drive sample (first non-zero target), or -1.
  int driveStart() const {
    for (size_t i = 0; i < rows.size(); ++i)
      if (rows[i].tl != 0 || rows[i].tr != 0) return static_cast<int>(i);
    return -1;
  }
  int driveEnd() const {
    for (size_t i = rows.size(); i-- > 0;)
      if (rows[i].tl != 0 || rows[i].tr != 0) return static_cast<int>(i);
    return -1;
  }
  double yawAt(double msAfterDrive) const {  // linear interpolation
    const int i0 = driveStart();
    if (i0 < 0) return NAN;
    const double t = rows[i0].ms + msAfterDrive;
    for (size_t i = i0 + 1; i < rows.size(); ++i)
      if (rows[i].ms >= t) {
        const Row &a = rows[i - 1], &b = rows[i];
        return a.yaw + (b.yaw - a.yaw) * (t - a.ms) / (b.ms - a.ms);
      }
    return NAN;
  }
  double maxAbsYaw() const {
    double m = 0;
    for (const auto& r : rows) if (std::isfinite(r.yaw)) m = std::max(m, std::abs(r.yaw));
    return m;
  }
};

Trial readTrial(Simulation& sim) {
  Trial t;
  bool inTable = false;
  for (const auto& l : sim.board(Robot).serialOut) {
    const std::string& s = l.text;
    if (s.rfind("# accepted", 0) == 0) t.acceptedMs = l.t / 1000.0;
    if (s.rfind("ms,targetL", 0) == 0) { inTable = true; t.rows.clear(); continue; }
    if (s.rfind("# end ", 0) == 0) { t.end = s.substr(6); t.endMs = l.t / 1000.0; inTable = false; continue; }
    if (!inTable) continue;
    Row r{};
    std::string field;
    std::stringstream ss(s);
    double v[9];
    int n = 0;
    while (n < 9 && std::getline(ss, field, ',')) v[n++] = field == "nan" ? NAN : std::strtod(field.c_str(), nullptr);
    if (n < 8) continue;
    r = Row{v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], n > 8 ? v[8] : NAN};
    t.rows.push_back(r);
  }
  return t;
}

// Power the board, type the Run-Trial.ps1 sequence, run until the sketch has
// printed its log. `setup` may change the vehicle (lifted wheels, faults).
Trial runTrial(Simulation& sim, const std::string& command, const std::string& gains, bool turn,
               double runMs, std::function<void(Simulation&)> setup = nullptr) {
  sim.loadVehicle("sim/vehicles/revd_dual_wheel.vehicle");
  sim.useSketch(Robot, "revd/RevD_DualWheelBench");
  // loop() is only tick() plus a Serial poll: on the Nano it repeats every few
  // tens of microseconds, so the 20 ms control period hardly jitters. The
  // default 1 ms loop cost would add +-5% noise to the encoder speed.
  sim.board(Robot).loopCostUs = 100;
  sim.board(Robot).loopJitterUs = 50;
  if (setup) setup(sim);
  sim.serialInput(Robot, 300, "h\n");
  sim.serialInput(Robot, 400, "pid " + gains + "\n");
  sim.serialInput(Robot, 500, "cpr 2775.6666666666665\n");
  if (turn) sim.serialInput(Robot, 600, "axis 1\n");
  sim.serialInput(Robot, kCommandMs, command + "\n");
  sim.runUntil(runMs);
  Trial t = readTrial(sim);
  char buf[160];
  std::snprintf(buf, sizeof buf, "end=%s rows=%zu", t.end.c_str(), t.rows.size());
  sim.log("metric", buf);
  return t;
}

void metric(Simulation& sim, const char* name, double value, const char* unit) {
  char buf[128];
  std::snprintf(buf, sizeof buf, "%s=%.3f %s", name, value, unit);
  sim.log("metric", buf);
}

void straightMetrics(Simulation& sim, const Trial& t) {
  const int i1 = t.driveEnd();
  metric(sim, "yaw_0p5s", t.yawAt(500), "deg");
  metric(sim, "yaw_max_abs", t.maxAbsYaw(), "deg");
  if (i1 >= 0) metric(sim, "yaw_drive_end", t.rows[i1].yaw, "deg");
  if (!t.rows.empty()) metric(sim, "yaw_final", t.rows.back().yaw, "deg");
}

// Time (ms after the first drive sample) at which a wheel first exceeds 0.3 rad/s.
double launchMs(const Trial& t, bool left) {
  const int i0 = t.driveStart();
  if (i0 < 0) return NAN;
  for (size_t i = i0; i < t.rows.size(); ++i)
    if (std::abs(left ? t.rows[i].wl : t.rows[i].wr) > 0.3) return t.rows[i].ms - t.rows[i0].ms;
  return NAN;
}

double armOffAfter(Simulation& sim, double fromMs) {
  // First time ARM (motor enable) is LOW at or after fromMs, sampled per ms.
  for (double ms = fromMs; ms < sim.nowMs(); ms += 1)
    if (sim.levelAt(Robot, kArm, ms) == 0) return ms;
  return -1;
}
}  // namespace

// --------------------------------------------------------------- bench ---
FWSIM_SCENARIO(revd_dw_bench_left_step,
               "RevD dual-wheel bench: left wheel in the air, pid 20 150 0, run 5 0 3000 (left-cal-20-*)") {
  Trial t = runTrial(sim, "run 5 0 3000", "20 150 0", false, 6500,
                     [](Simulation& s) { s.vehicleConfig().lifted = true; });
  const int i0 = t.driveStart(), i1 = t.driveEnd();
  FWSIM_CHECK(sim, t.complete(), "trial ends 'complete'");
  if (i0 < 0 || i1 < 0) return;
  double peak = 0, tail = 0, settle = 0;
  int n = 0;
  for (int i = i0; i <= i1; ++i) {
    peak = std::max(peak, t.rows[i].wl);
    if (t.rows[i1].ms - t.rows[i].ms < 500) { tail += t.rows[i].wl; ++n; }
    if (std::abs(t.rows[i].wl - 5.0) > 0.25) settle = t.rows[std::min(i + 1, i1)].ms - t.rows[i0].ms;
  }
  tail /= std::max(n, 1);
  metric(sim, "overshoot_pct", 100 * (peak - 5) / 5, "%");
  metric(sim, "settle_5pct", settle / 1000, "s");
  metric(sim, "tail_mean", tail, "rad/s");
  FWSIM_CHECK(sim, peak < 5.25, "overshoot below 5% (real 2.03%)");
  FWSIM_CHECK(sim, settle <= 750, "inside +-5% within 0.75 s (real 0.50-0.54 s; the model settles about 0.1 s later)");
  FWSIM_CHECK(sim, std::abs(tail - 5) < 0.05, "last 0.5 s mean within 1% of 5 rad/s");
}

FWSIM_SCENARIO(revd_dw_bench_forward,
               "RevD dual-wheel bench: both wheels in the air, run 3 3 1800 (bench-forward)") {
  Trial t = runTrial(sim, "run 3 3 1800", "20 150 0", false, 5000,
                     [](Simulation& s) { s.vehicleConfig().lifted = true; });
  FWSIM_CHECK(sim, t.complete(), "trial ends 'complete'");
  metric(sim, "launch_left", launchMs(t, true), "ms");
  metric(sim, "launch_right", launchMs(t, false), "ms");
  FWSIM_CHECK(sim, launchMs(t, true) > launchMs(t, false) + 100,
              "left (fast decay) breaks away later than right (slow decay), as on the bench (0.22 s vs 0.02 s)");
}

// --------------------------------------------------------------- floor ---
FWSIM_SCENARIO(revd_dw_straight_baseline,
               "RevD dual-wheel floor: ramp 3 3 4000, equal targets, no heading hold (demo-straight-4s)") {
  Trial t = runTrial(sim, "ramp 3 3 4000", "20 150 0", false, 8500);
  FWSIM_CHECK(sim, t.complete(), "trial ends 'complete'");
  straightMetrics(sim, t);
  metric(sim, "launch_left", launchMs(t, true), "ms");
  metric(sim, "launch_right", launchMs(t, false), "ms");
  FWSIM_CHECK(sim, t.yawAt(500) > 2.0, "launch turns the car left (real +6.81 deg at 0.5 s)");
}

FWSIM_SCENARIO(revd_dw_straight_heading,
               "RevD dual-wheel floor: straight 3 3 4000, launch trim + gyro heading hold (straight-heading-retry)") {
  Trial t = runTrial(sim, "straight 3 3 4000", "20 150 0", false, 8500);
  FWSIM_CHECK(sim, t.complete(), "trial ends 'complete'");
  straightMetrics(sim, t);
  FWSIM_CHECK(sim, t.maxAbsYaw() < 5.0, "heading stays within 5 deg (real max 2.08 deg)");
}

void turnScenario(Simulation& sim, double angle) {
  char cmd[32];
  std::snprintf(cmd, sizeof cmd, "turn %g 3 2", angle);
  Trial t = runTrial(sim, cmd, "20 150 0", true, 7500);
  FWSIM_CHECK(sim, t.complete(), "trial ends 'complete'");
  if (t.rows.empty()) return;
  const double final = t.rows.back().yaw;
  metric(sim, "yaw_final", final, "deg");
  metric(sim, "turn_error", final - angle, "deg");
  const int i1 = t.driveEnd();
  if (i1 >= 0) metric(sim, "yaw_drive_end", t.rows[i1].yaw, "deg");
  FWSIM_CHECK(sim, std::abs(final - angle) < 3.0, "final angle within 3 deg of the command");
}
FWSIM_SCENARIO(revd_dw_turn_left, "RevD dual-wheel floor: turn 90 3 2 (mounted-left90-*, demo-left)") {
  turnScenario(sim, 90);
}
FWSIM_SCENARIO(revd_dw_turn_right, "RevD dual-wheel floor: turn -90 3 2 (mounted-right90-*, demo-right)") {
  turnScenario(sim, -90);
}

// ---------------------------------------------------------- encoder loss ---
// Left A/B edges are never seen (as in straight-heading-4s: LA_edges=0
// LB_edges=0); the wheel itself still turns. The sketch must disarm.
void dropoutScenario(Simulation& sim, double deadAfterDriveMs, bool motorToo = false) {
  // The drive starts BASELINE_MS (1 s) after the command is accepted.
  const double deadAt = kCommandMs + 1000 + deadAfterDriveMs;
  Trial t = runTrial(sim, "straight 3 3 4000", "20 150 0", false, 8500, [deadAt, motorToo](Simulation& s) {
    s.at(deadAt, [motorToo](Simulation& x) {
      x.vehicle().encoderDead[0] = true;
      x.vehicle().motorDead[0] = motorToo;
    }, motorToo ? "left encoder A/B and left motor lost" : "left encoder A/B lost");
  });
  FWSIM_CHECK(sim, t.reason() == "encoder-stalled-or-reversed", "trial ends 'encoder-stalled-or-reversed'");
  const int i0 = t.driveStart();
  if (i0 < 0 || t.rows.empty()) return;
  const double driveStartMs = t.rows[i0].ms, lastMs = t.rows.back().ms;
  const double stopAfterLoss = lastMs - (driveStartMs + deadAfterDriveMs);
  metric(sim, "stop_after_drive_start", (lastMs - driveStartMs) / 1000, "s");
  metric(sim, "stop_after_loss", stopAfterLoss / 1000, "s");
  metric(sim, "yaw_at_stop", t.rows.back().yaw, "deg");
  metric(sim, "yaw_max_abs", t.maxAbsYaw(), "deg");
  const double armOff = armOffAfter(sim, t.acceptedMs + 1000);
  FWSIM_CHECK(sim, armOff > 0, "ARM (motor enable) goes LOW");
  FWSIM_CHECK(sim, stopAfterLoss < 900, "motors stop within 0.9 s of the loss (600 ms stall window + ramp to 15% duty)");
  sim.runUntil(sim.nowMs() + 500);
  FWSIM_CHECK(sim, sim.vehicle().omegaL == 0 && sim.vehicle().omegaR == 0, "both wheels at rest 0.5 s later");
}
FWSIM_SCENARIO(revd_dw_encoder_dropout,
               "RevD dual-wheel floor: straight 3 3 4000 with the left encoder dead from the start (straight-heading-4s)") {
  dropoutScenario(sim, 0);
}
FWSIM_SCENARIO(revd_dw_encoder_dropout_midrun,
               "RevD dual-wheel floor: straight 3 3 4000, left encoder lost 2 s into the drive (not tried on the car)") {
  dropoutScenario(sim, 2000);
}
// Diagnosis for straight-heading-4s: its gyro yaw rate (15-21 deg/s) matches
// the right wheel driving alone, so this variant also takes the left motor
// out (as an open J3 lead would).
FWSIM_SCENARIO(revd_dw_encoder_motor_dropout,
               "RevD dual-wheel floor: straight 3 3 4000 with the left encoder and left motor both dead from the start") {
  dropoutScenario(sim, 0, true);
}
