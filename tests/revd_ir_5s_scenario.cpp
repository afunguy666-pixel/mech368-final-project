// Integration checks using the project's feature/sil-sim host firmware simulator.
// Apply the bench wheel polarities and rounded encoder scales to its RevD vehicle.
#include "Simulation.h"
#include <cmath>
using namespace fwsim;

namespace {
void pattern(Simulation& sim, int ms, unsigned mask) {
  sim.at(ms, [mask](Simulation& s) {
    const int ch[4] = {0, 1, 3, 4};
    for (unsigned i = 0; i < 4; ++i) {
      for (auto& input : s.vehicle().cfg.fixedInputs)
        if (input.pin == kMuxPinBase + ch[i]) input.volts = (mask & (1u << i)) ? 3.28 : 1.2;
    }
  });
}
void prepare(Simulation& s) {
  s.loadWorld("sim/worlds/course.world");
  s.world().circles.clear();
  s.loadVehicle("sim/vehicles/revd_tracker.vehicle");
  auto& cfg = s.vehicleConfig();
  cfg.right.invert = cfg.encRight.invert = true;
  cfg.encLeft.ppr = 694; cfg.encRight.ppr = 678;
  cfg.irEnable = -1;  // J5 directly grounded IR emitters
  cfg.distance.clear(); // J6 is empty
  for (int ch : {0,1,3,4}) cfg.fixedInputs.push_back({kMuxPinBase + ch, 1.2});
  s.useSketch(Robot, "RevD_IR_5s"); // intentionally no remote
}
bool allStopsSay(Simulation& sim, const char* reason) {
  unsigned rows = 0;
  const std::string suffix = std::string(" reason=") + reason;
  for (const auto& line : sim.board(Robot).serialOut) {
    if (line.text.find("IR ") != 0) continue;
    if (line.text.find("IR STOP ") != 0) {
      if (line.text.find(" reason=") != std::string::npos) return false;
      continue;
    }
    ++rows;
    if (line.text.size() < suffix.size() ||
        line.text.compare(line.text.size() - suffix.size(), suffix.size(), suffix) != 0) return false;
  }
  return rows >= 2;
}
void oneShot(Simulation& sim, unsigned mask) {
  prepare(sim);
  pattern(sim, 997, mask);
  pattern(sim, 1016, 0); // 19 ms pulse: only the sample at ~1000 ms can start it
  pattern(sim, 4900, 1); // continued/new detection must not restart it
  sim.runUntil(8100);
  FWSIM_CHECK(sim, sim.steady(Robot,D10,LOW,30,996), "white floor stays disarmed");
  int rise = -1, fall = -1;
  for (int ms = 997; ms <= 8000; ++ms) {
    const auto high = sim.levelAt(Robot,D10,ms) == HIGH;
    if (rise < 0 && high) rise = ms;
    else if (rise >= 0 && !high) { fall = ms; break; }
  }
  FWSIM_CHECK(sim, rise >= 997 && rise <= 1016, "starts on the first and only black sample");
  FWSIM_CHECK(sim, fall - rise >= 4998 && fall - rise <= 5002, "hardware ARM held 5.000 s within 2 ms");
  bool forward = false;
  for (const auto& s : sim.samples())
    if (s.t > 2500000 && s.t < 4000000 && s.omegaL > 1.0 && s.omegaR > 1.0 &&
        std::fabs(s.omegaL - s.omegaR) < 0.35) forward = true;
  FWSIM_CHECK(sim, forward, "both wheels turn forward together");
  FWSIM_CHECK(sim, sim.serialContains(Robot,"[STOPPED] 5 s complete"), "normal timed stop");
  FWSIM_CHECK(sim, allStopsSay(sim,"5 s complete"), "each stopped row retains normal completion");
  FWSIM_CHECK(sim, sim.steady(Robot,D10,LOW,6100,8000), "stays stopped with line present");
  FWSIM_CHECK(sim, sim.steady(Robot,D11,LOW,30,8000), "J5 readings need no D11 switching");
  char trigger[] = "T=0000";
  for (unsigned i = 0; i < 4; ++i)
    if (mask & (1u << i)) trigger[2+i] = '1';
  const std::string expected = std::string("B=0000 ") + trigger;
  FWSIM_CHECK(sim, sim.serialContains(Robot, expected), "live mask clears but the triggering sensors remain visible");
  FWSIM_CHECK(sim, sim.serialContains(Robot, "IR RUN S1="), "streams live raw data during motion");
}
}
FWSIM_SCENARIO(ir5_once, "S1 alone triggers one five-second run") { oneShot(sim,1); }
FWSIM_SCENARIO(ir5_s2, "S2 alone triggers one five-second run") { oneShot(sim,2); }
FWSIM_SCENARIO(ir5_s3, "S3 alone triggers one five-second run") { oneShot(sim,4); }
FWSIM_SCENARIO(ir5_s4, "S4 alone triggers one five-second run") { oneShot(sim,8); }
FWSIM_SCENARIO(ir5_split, "separated sensors also trigger") { oneShot(sim,5); }
FWSIM_SCENARIO(ir5_all, "all black also triggers") { oneShot(sim,15); }
FWSIM_SCENARIO(ir5_monitor, "automatic live readings, pause/resume and disarmed sensor check") {
  prepare(sim);
  sim.serialInput(Robot,350,"x");
  sim.serialInput(Robot,650,"s");
  pattern(sim,800,9);
  sim.serialInput(Robot,1350,"s");
  sim.runUntil(2100);
  FWSIM_CHECK(sim, sim.serialContains(Robot,"IR WAIT S1=1489 S2=1489 S3=1489 S4=1489 B=0000 T=0000 mm=--"), "white readings stream before any command");
  FWSIM_CHECK(sim, sim.serialContains(Robot,"IR STOP S1=4070 S2=1489 S3=1489 S4=4070 B=1001 T=0000 mm=--"), "outer sensors over tape visible after stopping without arming");
  FWSIM_CHECK(sim, sim.steady(Robot,D10,LOW,30,2050), "sensor-only check keeps hardware disarmed");
  bool printedWhilePaused = false;
  unsigned afterResume = 0;
  for (const auto& line : sim.board(Robot).serialOut) {
    if (line.text.find("IR ") != 0) continue;
    if (line.t > 675000 && line.t < 1325000) printedWhilePaused = true;
    if (line.t > 1350000) ++afterResume;
  }
  FWSIM_CHECK(sim, !printedWhilePaused && afterResume >= 3, "s pauses and resumes the stream");
  FWSIM_CHECK(sim, allStopsSay(sim,"serial"), "serial stop persists across pause, resume and changing IR");
}
FWSIM_SCENARIO(ir5_local_stop, "local button cuts a running trial") {
  prepare(sim); pattern(sim, 300, 2);
  sim.setInput(Robot,1500,D12,LOW); sim.setInput(Robot,1570,D12,HIGH);
  sim.runUntil(3000);
  FWSIM_CHECK(sim, sim.levelAt(Robot,D10,1450)==HIGH, "running before SW2");
  FWSIM_CHECK(sim, sim.steady(Robot,D10,LOW,1510,2950) && sim.serialContains(Robot,"[STOPPED] SW2"), "press stops and release does not rearm");
  FWSIM_CHECK(sim, allStopsSay(sim,"SW2"), "button stop persists after release");
}
FWSIM_SCENARIO(ir5_fault, "driver fault cuts the timed trial") {
  prepare(sim); pattern(sim,300,8);
  sim.setAnalog(Robot,1300,A6,0); sim.runUntil(2500);
  FWSIM_CHECK(sim, sim.levelAt(Robot,D10,1250)==HIGH, "running before driver fault");
  FWSIM_CHECK(sim, sim.steady(Robot,D10,LOW,1320,2450) && sim.serialContains(Robot,"[STOPPED] driver fault"), "fault stops early and latches");
  FWSIM_CHECK(sim, allStopsSay(sim,"driver fault"), "driver fault persists in every stopped row");
}
FWSIM_SCENARIO(ir5_low, "low A7 readings do not block or interrupt the timed trial") {
  prepare(sim);
  // Keep the motor rail and its hardware latch healthy; vary only the A7 input.
  sim.setAnalog(Robot,100,A7,0.0); pattern(sim,300,15);
  sim.setAnalog(Robot,800,A7,1.75); sim.setAnalog(Robot,1200,A7,0.0);
  sim.runUntil(6400);
  FWSIM_CHECK(sim, sim.steady(Robot,D10,HIGH,350,5280), "arms with A7 low and stays enabled when it drops again");
  FWSIM_CHECK(sim, sim.steady(Robot,D10,LOW,5350,6300) && allStopsSay(sim,"5 s complete"), "only the five-second timer stops this trial");
}
FWSIM_SCENARIO(ir5_latch_fail, "latch feedback missing during arming") {
  prepare(sim); sim.vehicleConfig().fixedInputs.push_back({kMuxPinBase+7,0.0});
  pattern(sim,300,15); sim.serialInput(Robot,900,"x"); sim.runUntil(2000);
  FWSIM_CHECK(sim, allStopsSay(sim,"latch failed") && sim.serialContains(Robot,"B=1111 T=0000 mm=-- reason=latch failed"), "a later stop request cannot overwrite the startup fault");
}
FWSIM_SCENARIO(ir5_latch_clear, "latch feedback lost while driving") {
  prepare(sim); pattern(sim,300,2);
  sim.at(1000,[](Simulation& s){s.vehicle().cfg.fixedInputs.push_back({kMuxPinBase+7,0.0});});
  sim.runUntil(2300);
  FWSIM_CHECK(sim, allStopsSay(sim,"latch cleared") && sim.levelAt(Robot,D10,900)==HIGH, "distinguishes loss during motion from failure to arm");
}
FWSIM_SCENARIO(ir5_stall, "no left encoder feedback") {
  prepare(sim); sim.vehicleConfig().encLeft.ppr=0; pattern(sim,300,1); sim.runUntil(3000);
  FWSIM_CHECK(sim, allStopsSay(sim,"wheel not tracking") && sim.levelAt(Robot,D10,2900)==LOW, "longest stop reason fits without truncation");
}
