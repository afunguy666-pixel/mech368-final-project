#include "tilt_drive.h"
#include <cassert>
#include <cmath>
#include <limits>

// Physical pitch/roll in degrees -> synthetic acceleration in g.
static WheelCommand hold(TiltDrive& tilt, uint32_t& ms, int samples, float pitch, float roll) {
  const float p = pitch * 0.017453293f, r = roll * 0.017453293f;
  WheelCommand out;
  for (int i = 0; i < samples; ++i) {
    ms += 10;
    tilt.sample(ms, -std::sin(p), std::sin(r) * std::cos(p), std::cos(r) * std::cos(p));
    out = tilt.command(ms);
  }
  return out;
}

int main() {
  TiltDrive tilt;
  uint32_t ms = UINT32_MAX - 250;
  hold(tilt, ms, 100, 18, 0);
  assert(!tilt.calibrated());
  hold(tilt, ms, 40, 0, 0);
  ms += 200;
  hold(tilt, ms, 20, 0, 0);
  assert(!tilt.calibrated());  // Zeroing requires consecutive samples.
  hold(tilt, ms, 50, 0, 0);
  assert(tilt.neutral(ms));
  auto out = hold(tilt, ms, 1, 22, 0);
  assert(out.left >= 0 && out.left <= 2);
  out = hold(tilt, ms, 100, 22, 0);
  assert(out.left == 100 && out.right == 100);
  out = hold(tilt, ms, 100, -22, 0);
  assert(out.left == -100 && out.right == -100);
  out = hold(tilt, ms, 100, 0, 22);
  assert(out.left == 100 && out.right == -100);
  out = hold(tilt, ms, 100, 0, -22);
  assert(out.left == -100 && out.right == 100);
  out = hold(tilt, ms, 100, 22, 22);
  assert(out.left == 100 && out.right == 0);
  ms += 100;
  out = tilt.command(ms);
  assert(!tilt.ready(ms) && out.left == 0 && out.right == 0);
  out = hold(tilt, ms, 60, 22, 0);
  assert(!tilt.ready(ms) && out.left == 0 && out.right == 0);
  hold(tilt, ms, 60, 0, 0);
  assert(tilt.neutral(ms));
  tilt.sample(ms, 0, std::numeric_limits<float>::quiet_NaN(), 1);
  assert(!tilt.ready(ms));
  hold(tilt, ms, 10, 0, 0);
  tilt.sample(ms, 0, 0, -1);
  assert(!tilt.ready(ms));
  tilt.requestZero();
  assert(!tilt.calibrated() && !tilt.neutral(ms));
}
