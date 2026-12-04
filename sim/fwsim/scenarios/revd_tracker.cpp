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
#include <Arduino_APDS9960.h>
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

void revdCar(Simulation& sim, bool cones, bool sweep = true) {
  sim.loadWorld("sim/worlds/course.world");
  sim.loadVehicle("sim/vehicles/revd_tracker.vehicle");
  sim.useSketch(Robot, "revd/CarMain");
  sim.useSketch(Remote, "revd/Remote", 300);
  if (!cones) sim.at(0, [](Simulation& s) { s.world().circles.clear(); }, "cones removed");

  // Calibration: the sketch samples for 3 s after 'k'. The operator slides the
  // car +-60 mm across the tape, twice, then puts it back on the start pose.
  sim.serialInput(Robot, 1500, "k");
  for (int ms = 1600; sweep && ms <= 4500; ms += 20) {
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

double serialTime(Simulation& sim, BoardId id, const std::string& text, double fromMs = 0) {
  for (const auto& l : sim.board(id).serialOut)
    if (l.t >= fromMs * 1000 && l.text.find(text) != std::string::npos) return l.t / 1000.0;
  return -1;
}

void startupChecks(Simulation& sim) {
  FWSIM_CHECK(sim, sim.serialContains(Robot, "line cal OK"), "hand sweep calibrates all four line probes");
  FWSIM_CHECK(sim, sim.steady(Robot, kArm, LOW, 50, kArmAutoMs), "ARM stays low until the remote arms AUTO");
  FWSIM_CHECK(sim, serialTime(sim, Robot, "[ARMED] AUTO") > kArmAutoMs + 900,
              "remote START held 1 s arms AUTO over BLE");
}
int count(Simulation& sim, const std::string& text) {
  int n = 0;
  for (const auto& line : sim.board(Robot).serialOut)
    if (line.text.find(text) != std::string::npos) ++n;
  return n;
}

void lap(Simulation& sim, bool cones) {
  // The controller never sees the map. These ordered spatial gates on the
  // axle reject shortcuts and accidental stops on a different leg. The bypass
  // around the bottom cone joins leg three above the blocked elbow.
  std::vector<Vec2> gates{{.4425,.22}, {.4425,1.2875}, {.8275,1.2875}, {.8275,cones ? .300 : .1925},
                          {1.2175,cones ? .56 : .1925}, {1.2175,1.2875}, {1.6075,1.2875},
                          {1.6075,.215}};
  for (int ms = 8000; ms <= 180000 && !sim.aborted(); ms += 1000) {
    sim.runUntil(ms);
    if (serialTime(sim, Robot, "[DISARMED]", 7060) >= 0 ||
        serialTime(sim, Robot, "[ESTOP]", 7060) >= 0) {
      sim.runUntil(ms + 1500);
      break;
    }
  }
  startupChecks(sim);
  const auto& v = sim.vehicleConfig();
  const auto& w = sim.world();
  const double start = serialTime(sim, Robot, "[ARMED] AUTO");
  const double stop = serialTime(sim, Robot, "[DISARMED]", start);
  const int rejoined = count(sim, "[NAV] rejoined");
  const auto end = w.lines.at(0).pts.back();
  const auto& car = sim.vehicle();
  const auto bar = car.sensorPosition(v.lineSensors.at(0).x, 0);
  const double finish = std::hypot(bar.x - end.x, bar.y - end.y);
  size_t gate = 0, samples = 0;
  const double minCone = car.minCone, minWall = car.minWall;
  double followSq = 0, worst = 0;
  // Only score following between manoeuvres. The bar intentionally leaves
  // the tape during a pivot or bypass. Include every Follow sample on a leg
  // at least 15 cm from a vertex, even when the bar misses the tape.
  auto it = sim.board(Robot).serialOut.begin();
  bool following = false;
  for (const auto& s : sim.samples()) {
    if (s.t < start * 1000) continue;
    const auto p = s.pose;
    while (it != sim.board(Robot).serialOut.end() && it->t <= s.t) {
      if (it->text.find("[phase] ") != std::string::npos)
        following = it->text.find("[phase] follow") != std::string::npos;
      ++it;
    }
    if (gate < gates.size() && std::hypot(p.x - gates[gate].x, p.y - gates[gate].y) < .085) ++gate;
    const double c = std::cos(p.yaw), sn = std::sin(p.yaw);
    if (!following || s.t > stop * 1000) continue;
    Vec2 sensor{p.x + v.lineSensors[0].x*c, p.y + v.lineSensors[0].x*sn};
    bool straight = true;
    for (const auto& vertex : w.lines[0].pts)
      if (std::hypot(sensor.x - vertex.x, sensor.y - vertex.y) < .15) straight = false;
    if (straight) {
      ++samples;
      followSq += s.lineOffset * s.lineOffset;
      worst = std::max(worst, s.lineOffset);
    }
  }
  const double rms = std::sqrt(followSq / std::max<size_t>(1, samples));
  char buf[480];
  std::snprintf(buf, sizeof buf,
      "lap_s=%.3f gates=%u rejoined=%d collisions=%d cone_mm=%.2f wall_mm=%.2f "
      "follow_rms_mm=%.2f follow_max_mm=%.2f follow_samples=%u finish_bar_mm=%.2f",
      stop > start ? (stop-start)/1000 : -1, static_cast<unsigned>(gate), rejoined, car.collisions,
      cones ? minCone*1000 : -1, minWall*1000, rms*1000, worst*1000, static_cast<unsigned>(samples), finish*1000);
  sim.log("metrics", buf);
  FWSIM_CHECK(sim, gate == gates.size(), "visits all eight axle gates in order");
  FWSIM_CHECK(sim, samples > 100 && rms < .012 && worst < .030, "straight following RMS below 12 mm and peak below 30 mm");
  FWSIM_CHECK(sim, car.collisions == 0 && minWall > 0 && minCone > 0, "body clears cones and border");
  FWSIM_CHECK(sim, count(sim, "[NAV] detour") == (cones ? 3 : 0) && rejoined == (cones ? 3 : 0),
              "one detour and return per cone");
  FWSIM_CHECK(sim, count(sim, "[ARMED] AUTO") == 1 && count(sim, "[NAV] end") == 1 &&
              !sim.serialContains(Robot, "[ESTOP]") && !sim.serialContains(Robot, "[NAV] blocked"),
              "one autonomous run to tape end without intervention");
  FWSIM_CHECK(sim, stop > start && finish < .070 && sim.steady(Robot, kArm, LOW, stop+10, sim.nowMs()) &&
              std::abs(car.omegaL) + std::abs(car.omegaR) < .05, "ends disarmed and at rest near the tape end");
}

void stopped(Simulation& sim, double event, double deadline, const char* message) {
  startupChecks(sim);
  FWSIM_CHECK(sim, sim.levelAt(Robot, kArm, event - 10) == HIGH, "armed before fault");
  FWSIM_CHECK(sim, sim.serialContains(Robot, message, event), "expected stop reason");
  FWSIM_CHECK(sim, sim.steady(Robot, kArm, LOW, event + deadline, sim.nowMs()), "ARM low through recovery");
  FWSIM_CHECK(sim, sim.vehicle().collisions == 0 &&
              std::abs(sim.vehicle().omegaL) + std::abs(sim.vehicle().omegaR) < .05, "rests without collision");
}
}  // namespace

FWSIM_SCENARIO(revd_track_serpentine, "Six right-angle corners and tape end") {
  revdCar(sim, false);
  lap(sim, false);
}

FWSIM_SCENARIO(revd_track_cones, "Three cone detours on the handout course") {
  revdCar(sim, true);
  lap(sim, true);
}

FWSIM_SCENARIO(revd_reverse_contrast, "Opposite tape contrast on all four channels") {
  revdCar(sim, true);
  for (auto& s : sim.vehicleConfig().lineSensors) std::swap(s.onVolts, s.offVolts);
  lap(sim, true);
}

FWSIM_SCENARIO(revd_short_range, "Both obstacle response curves shifted 10 mm nearer") {
  revdCar(sim, true);
  for (auto& d : sim.vehicleConfig().distance) { d.maxRange -= .010; d.fullRange -= .010; }
  lap(sim, true);
}

FWSIM_SCENARIO(revd_long_range, "Both obstacle response curves shifted 10 mm farther") {
  revdCar(sim, true);
  for (auto& d : sim.vehicleConfig().distance) { d.maxRange += .010; d.fullRange += .010; }
  lap(sim, true);
}

FWSIM_SCENARIO(revd_loaded, "Effective track +7.5%, unequal rolling radii and gyro bias") {
  revdCar(sim, true);
  auto& v = sim.vehicleConfig();
  v.trackWidth *= 1.075;
  v.leftScale = .99;
  v.rightScale = 1.01;
  v.gyroBiasDps = 1.5;
  lap(sim, true);
}

FWSIM_SCENARIO(revd_bad_calibration, "Stationary calibration misses contrast") {
  revdCar(sim, false, false);
  sim.runUntil(9000);
  FWSIM_CHECK(sim, sim.serialContains(Robot, "arm refused: calibrate"), "rejects incomplete sweep");
  FWSIM_CHECK(sim, sim.steady(Robot, kArm, LOW, 100, 9000), "cannot move without calibration");
}

FWSIM_SCENARIO(revd_not_centred, "Arm attempted beside tape after successful sweep") {
  revdCar(sim, false);
  sim.at(5000, [](Simulation& s) { s.vehicle().pose.x += .09; }, "placed off tape");
  sim.runUntil(9000);
  FWSIM_CHECK(sim, sim.serialContains(Robot, "line cal OK") && sim.serialContains(Robot, "arm refused: centre"),
              "rejects missing centre pattern");
  FWSIM_CHECK(sim, sim.steady(Robot, kArm, LOW, 100, 9000), "stays disarmed");
}

FWSIM_SCENARIO(revd_link_silence, "Silent command link during detour, followed by resumed traffic") {
  revdCar(sim, true);
  sim.block(true, 13000, 14300);
  sim.runUntil(17000);
  const double last = sim.lastCommandDelivered(13500);
  double low = -1;
  for (const auto& pin : sim.board(Robot).pinLog)
    if (pin.pin == kArm && pin.value == LOW && pin.t >= last * 1000) { low = pin.t / 1000.0; break; }
  sim.log("metrics", "watchdog_ms=" + std::to_string(low-last));
  FWSIM_CHECK(sim, count(sim, "[NAV] detour") == 1 && last > 12800 && low > last && low-last <= 500,
              "ARM low within 500 ms of last delivery during bypass");
  stopped(sim, 13000, 500, "[ESTOP] BLE link lost");
}

FWSIM_SCENARIO(revd_estop, "Remote stop during bypass stays latched until a local UP gesture") {
  revdCar(sim, true);
  sim.serialInput(Remote, 13000, "e");
  sim.serialInput(Remote, 13700, "c");
  sim.serialInput(Robot, 14000, "c");
  sim.gesture(14400, GESTURE_RIGHT);
  sim.gesture(15000, GESTURE_UP);
  sim.runUntil(16500);
  stopped(sim, 13000, 200, "[ESTOP] remote e-stop");
  FWSIM_CHECK(sim, count(sim, "[NAV] detour") == 1 && serialTime(sim, Robot, "[DISARMED]", 13000) >= 15000 &&
              sim.serialContains(Robot, "gesture UP: clear e-stop"), "only the local UP gesture clears the stop");
}

FWSIM_SCENARIO(revd_gyro_dropout, "Gyro stops updating in AUTO") {
  revdCar(sim, true);
  sim.at(13000, [](Simulation& s) { s.board(Robot).gyroAvailable = false; }, "gyro dropout");
  sim.runUntil(15000);
  stopped(sim, 13000, 200, "[NAV] gyro lost");
}

FWSIM_SCENARIO(revd_blocked, "Unexpected second obstacle across bypass") {
  revdCar(sim, true);
  sim.at(13000, [](Simulation& s) {
    const auto& car = s.vehicle();
    s.world().circles.push_back({car.sensorPosition(.237,0), .032, "new obstacle"});
  }, "new obstacle ahead");
  sim.runUntil(15500);
  stopped(sim, 13000, 300, "[NAV] blocked");
}

FWSIM_SCENARIO(revd_shifted, "Slight placement error and independently shifted cones") {
  revdCar(sim, true);
  auto& cones = sim.world().circles;
  cones[0].c.y += .025;
  cones[1].c.x -= .005;
  cones[2].c.x -= .005;
  sim.at(4900, [](Simulation& s) {
    s.vehicle().pose.x += .002;
    s.vehicle().pose.yaw += kPi / 180;
  }, "2 mm lateral and 1 degree yaw placement error");
  lap(sim, true);
}

FWSIM_SCENARIO(revd_missing_tape, "Unexpected tape loss on the first straight") {
  revdCar(sim, false);
  sim.at(9000, [](Simulation& s) { s.world().lines[0].pts = {{.44,.12}, {.44,.18}}; },
         "tape disappears");
  sim.runUntil(11000);
  stopped(sim, 9000, 300, "[DISARMED]");
}

FWSIM_SCENARIO(revd_footprint, "Oriented body contact through a pivot and across a narrow wall") {
  sim.loadWorld("sim/worlds/course.world");
  sim.loadVehicle("sim/vehicles/revd_tracker.vehicle");
  auto& world = sim.world();
  auto& vehicle = sim.vehicle();
  world.walls.clear();
  world.circles = {{{.5,.64}, .006, "nose target"}};
  std::string name;
  FWSIM_CHECK(sim, !vehicle.contact({.5,.5,0},name), "clear at start of pivot");
  FWSIM_CHECK(sim, vehicle.contact({.5,.5,kPi/2},name), "rotated nose touches cone");
  world.circles = {{{.55,.585}, .003, "outside body"}};
  FWSIM_CHECK(sim, !vehicle.contact({.5,.5,0},name), "empty space inside broad-phase circle stays clear");
  world.circles.clear();
  world.walls = {{{.58,.2},{.58,.7},"crossing wall"}};
  FWSIM_CHECK(sim, vehicle.contact({.5,.5,0},name), "wall crosses body with both endpoints outside");
  vehicle.pose = {.5,.5,0};
  sim.runUntil(50);  // show this final contact in the replay
}

FWSIM_SCENARIO(revd_obstacle_calibration, "Measure clear space and a flat target 65 mm ahead") {
  sim.loadWorld("sim/worlds/course.world");
  sim.loadVehicle("sim/vehicles/revd_tracker.vehicle");
  sim.useSketch(Robot, "revd/CarMain");
  sim.serialInput(Robot, 1200, "o");
  sim.serialInput(Robot, 2300, "b");
  sim.serialInput(Robot, 3000, "o");  // still empty, must reject
  sim.at(3800, [](Simulation& s) {
    const auto& car = s.vehicle();
    const double x = car.cfg.distance[0].x + .065;
    s.world().walls.push_back({car.sensorPosition(x,-.080),car.sensorPosition(x,.080),"calibration target"});
  }, "insert target");
  sim.serialInput(Robot, 4100, "o");
  sim.runUntil(4950);
  const char* weak = "obstacle calibration refused: weak";
  const char* result = "obstacle thresholds L/R=";
  FWSIM_CHECK(sim, sim.serialContains(Robot, "obstacle calibration refused: send b first"),
              "rejects target before baseline");
  FWSIM_CHECK(sim, serialTime(sim, Robot, weak) > 3400 && serialTime(sim, Robot, weak) < 3800,
              "rejects an empty target scan");
  int left = 0, right = 0;
  for (const auto& line : sim.board(Robot).serialOut)
    if (line.text.find(result) == 0)
      std::sscanf(line.text.c_str(), "obstacle thresholds L/R=%d/%d", &left, &right);
  FWSIM_CHECK(sim, serialTime(sim, Robot, result) > 4500 && count(sim, result) == 1 &&
              left > 640 && left < 1040 && right > 640 && right < 1040,
              "only a valid scan sets both thresholds near the model prediction of 838 counts");
  FWSIM_CHECK(sim, sim.steady(Robot, kArm, LOW, 100, sim.nowMs()), "calibration never arms motors");
}
