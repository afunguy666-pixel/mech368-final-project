#include "Simulation.h"
using namespace fwsim;

namespace {
const int channels[] = {0,1,3,4};
// Synthetic samples for a new calibration run, not the vehicle's bench record.
const int floorCounts[] = {3800,3900,3910,3840};
void prepare(Simulation& sim) {
  sim.loadWorld("sim/worlds/course.world"); sim.loadVehicle("sim/vehicles/revd_tracker.vehicle");
  sim.vehicleConfig().irEnable = -1;  // continuously powered emitters on J5
  sim.vehicleConfig().distance.clear();  // J6 is empty
  for (int i = 0; i < 4; ++i)
    sim.vehicleConfig().fixedInputs.push_back({kMuxPinBase+channels[i], floorCounts[i]*3.3/4095});
  sim.useSketch(Robot,"RevD_IR_Calibration");
}
void adc(Simulation& sim, int ms, int sensor, int val) {
  sim.at(ms,[sensor,val](Simulation& s) {
    for (auto& f : s.vehicle().cfg.fixedInputs)
      if (f.pin == kMuxPinBase+channels[sensor]) f.volts = val*3.3/4095;
  });
}
}
FWSIM_SCENARIO(ircal_capture,"white floor, four individual tape captures and live verification") {
  prepare(sim); sim.serialInput(Robot,300,"w\r\n"); sim.serialInput(Robot,500,"1");
  const int tape[] = {4010,4040,4050,4030};
  for (int i=0; i<4; ++i) {
    const int ms=2600+i*2300;
    adc(sim,ms,i,tape[i]); sim.serialInput(Robot,ms+60,std::string(1,char('1'+i)));
    adc(sim,ms+2180,i,floorCounts[i]);
  }
  adc(sim,12000,2,3960); // above saved S3=3941 but below the newly computed S3=3980
  sim.serialInput(Robot,12500,"3"); sim.serialInput(Robot,12700,"x"); sim.serialInput(Robot,12800,"p");
  sim.runUntil(13500);
  FWSIM_CHECK(sim,sim.serialContains(Robot,"BUSY: wait for DONE"),"serial input cannot replace an active capture");
  FWSIM_CHECK(sim,sim.serialContains(Robot,"constexpr uint16_t thresholds[count] = {3905, 3970, 3980, 3935};",12750),"correct four thresholds survive a cancelled retake");
  FWSIM_CHECK(sim,sim.serialContains(Robot,"S3=3960 S4=3840 old=0010 new=0000",12000),"old and proposed masks reflect the current raw values");
  for(int pin : {D6,D7,D8,D9,D10,D11})
    FWSIM_CHECK(sim,sim.steady(Robot,pin,LOW,20,13400),"motor, arm and IR-enable pins stay low");
}
FWSIM_SCENARIO(ircal_invalid,"overlapping and reversed samples do not generate a threshold array") {
  prepare(sim); sim.serialInput(Robot,300,"W"); sim.serialInput(Robot,2600,"1");
  adc(sim,4800,1,3800); sim.serialInput(Robot,4900,"2"); sim.runUntil(7300);
  FWSIM_CHECK(sim,sim.serialContains(Robot,"gap=0 OVERLAP"),"identical tape and floor rejected");
  FWSIM_CHECK(sim,sim.serialContains(Robot,"gap=-100 BLACK_LOWER"),"reversed polarity reported");
  FWSIM_CHECK(sim,!sim.serialContains(Robot,"constexpr uint16_t thresholds"),"no array for invalid or missing sensors");
}
