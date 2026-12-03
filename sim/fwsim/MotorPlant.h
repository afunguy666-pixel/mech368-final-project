// Brushed DC gear motor behind one H-bridge half of a DRV8833 (or any IN/IN
// driver), averaged over the PWM period. Used by the vehicle model and by the
// bench-identification tools (scripts/revd-motor-fit.py) so both run the same
// equations.
//
// The decay mode follows the pins, as on the chip:
//   one input held LOW, the other PWM  -> off-state both LOW  = coast (fast decay)
//   one input held HIGH, the other PWM -> off-state both HIGH = brake (slow decay)
// In slow decay the winding sees the average voltage u*V all the time, so the
// average current is (u*V - e)/R and the speed follows u almost linearly. In
// fast decay at 20 kHz the current mostly dies out in each off-time
// (discontinuous conduction): the average current is ~ beta*(u-u0)^n*(V-e)/(V+e)
// (u0 = 0, n = 2 for an ideal inductor; both fitted per motor)
// (V/R units), far weaker at low duty, so the wheel needs a much larger duty
// to break away and drops more under load.
//
// Normalised: x = w/w0 (w0 = no-load speed at full duty, slow decay),
// I = average current in V/R units, dw/dt = (w0/tau)*I - friction.
#ifndef FWSIM_MOTOR_PLANT_H
#define FWSIM_MOTOR_PLANT_H

#include <algorithm>
#include <cmath>

namespace fwsim {

struct DcMotorParams {
  double w0 = 20.0;    // rad/s, no-load wheel speed at full duty (slow decay)
  double tau = 0.08;   // s, mechanical time constant (back-EMF damping)
  double beta = 0.3;   // fast-decay discontinuous-conduction factor (T*R/L)
  double f = 10.0;     // rad/s^2, kinetic (Coulomb) friction at the wheel
  double fs = 10.0;    // rad/s^2, breakaway friction from rest
  double fastExp = 2.0;  // duty exponent in fast decay (2 for ideal DCM)
  double fastOffset = 0.0;  // duty below which fast decay gives no net current
};

enum class Decay { Coast, Fast, Slow };

// Drive acceleration (rad/s^2) for signed drive fraction u (-1..1, sign =
// driver direction) at wheel speed w (same sign convention).
inline double dcMotorDrive(const DcMotorParams& p, double w, double u, Decay mode) {
  if (mode == Decay::Coast || u == 0.0) return 0.0;
  const double x = w / p.w0;
  double current = 0.0;
  if (mode == Decay::Slow) {
    current = u - x;
  } else {
    const double s = u > 0 ? 1.0 : -1.0, a = std::abs(u);
    const double xs = std::min(std::max(s * x, -0.9), 0.999);
    current = s * std::max({p.beta * std::pow(std::max(0.0, a - p.fastOffset), p.fastExp) * (1.0 - xs) / (1.0 + xs), 2.0 * a - 1.0 - xs, 0.0});
  }
  return p.w0 / p.tau * current;
}

// One explicit step of length dt (keep dt <= 1 ms). `load` adds friction
// (rad/s^2) from the floor, e.g. rolling resistance or pivot scrub.
inline double dcMotorStep(const DcMotorParams& p, double w, double u, Decay mode, double load, double dt) {
  const double a = dcMotorDrive(p, w, u, mode);
  const double fk = p.f + load, fs = std::max(p.fs, p.f) + load;
  if (w == 0.0) {
    if (std::abs(a) <= fs) return 0.0;
    const double s = a > 0 ? 1.0 : -1.0;
    const double next = (a - s * fk) * dt;
    return next * s > 0 ? next : 0.0;
  }
  const double s = w > 0 ? 1.0 : -1.0;
  const double next = w + (a - s * fk) * dt;
  return next * s > 0 ? next : 0.0;  // friction stops the wheel, never reverses it
}

// Decay mode and signed drive fraction of an IN/IN bridge from its two inputs
// (each 0..1: PWM duty or a static level).
inline Decay inInDecay(double in1, double in2, double& u) {
  u = in1 - in2;
  if (std::abs(u) < 1e-9) { u = 0.0; return Decay::Coast; }
  return (in1 >= 0.999 || in2 >= 0.999) ? Decay::Slow : Decay::Fast;
}

}  // namespace fwsim
#endif
