#include "j4_speed_loop.h"
#include <cassert>
#include <cmath>
#include <cstdint>

namespace {
constexpr float kX2 = 1356.1f;
constexpr float kX4 = 2712.2f;
constexpr float kFiveRadPerSec = 5.0f / 8.0f;
constexpr float kTwoPi = 6.28318530718f;

void expectDuty(float actual, float expected) {
  assert(std::fabs(actual - expected) < 0.00001f);
}

void stepStopAndReverse() {
  J4SpeedLoop loop(kX2);
  expectDuty(loop.update(kFiveRadPerSec, 100, 0), 0);
  // At rest, P = 25 * 5 and I = 150 * 5 * 0.020 PWM counts.
  const float firstDuty = 140.0f / 255.0f;
  expectDuty(loop.update(kFiveRadPerSec, 100, 20000), firstDuty);
  expectDuty(loop.update(kFiveRadPerSec, 104, 30000), firstDuty);
  expectDuty(loop.update(0, 104, 31000), 0);
  expectDuty(loop.update(kFiveRadPerSec, 106, 32000), 0);
  expectDuty(loop.update(kFiveRadPerSec, 106, 52000), firstDuty);

  // A reversal between samples must release the old drive immediately.
  expectDuty(loop.update(-kFiveRadPerSec, 106, 53000), 0);
  expectDuty(loop.update(-kFiveRadPerSec, 106, 73000), -firstDuty);
  const float reverseError = 5.0f - 20.0f * kTwoPi / (kX2 * 0.020f);
  expectDuty(loop.update(-kFiveRadPerSec, 86, 93000),
             -(15.0f + 28.0f * reverseError) / 255.0f);
  expectDuty(loop.update(-0.005f, 86, 94000), 0);
  expectDuty(loop.update(-kFiveRadPerSec, 86, 95000), 0);
  expectDuty(loop.update(-kFiveRadPerSec, 86, 115000), -firstDuty);
  loop.reset();
  expectDuty(loop.update(-kFiveRadPerSec, 88, 116000), 0);
  expectDuty(loop.update(-kFiveRadPerSec, 88, 136000), -firstDuty);
}

void saturationAndRecovery() {
  J4SpeedLoop loop(kX2);
  expectDuty(loop.update(1, 0, 0), 0);
  for (uint32_t t = 20000; t <= 200000; t += 20000) {
    expectDuty(loop.update(1, 0, t), 0.70f);
  }
  // A lower same-direction target exposes any charge accumulated at the cap.
  expectDuty(loop.update(kFiveRadPerSec, 0, 220000), 140.0f / 255.0f);
  // Overspeed drives duty to zero. The stored +15 PWM counts survive.
  expectDuty(loop.update(kFiveRadPerSec, 60, 240000), 0);
  expectDuty(loop.update(kFiveRadPerSec, 120, 260000), 0);
  expectDuty(loop.update(kFiveRadPerSec, 120, 280000), 155.0f / 255.0f);
}

void timingAndEncoderScale() {
  const uint32_t start = UINT32_MAX - 5000U;
  J4SpeedLoop x2(kX2);
  J4SpeedLoop x4(kX4);
  // Both sample time and x2 encoder count cross their respective wrap points.
  expectDuty(x2.update(kFiveRadPerSec, INT32_MAX - 11, start), 0);
  expectDuty(x4.update(kFiveRadPerSec, 100, start), 0);
  const uint32_t sample = start + 24000U;
  const float error = 5.0f - 20.0f * kTwoPi / (kX2 * 0.024f);
  const float expected = (25.0f + 150.0f * 0.024f) * error / 255.0f;
  expectDuty(x2.update(kFiveRadPerSec, INT32_MIN + 8, sample), expected);
  expectDuty(x4.update(kFiveRadPerSec, 140, sample), expected);
  // A sample delayed by more than five periods starts a fresh window.
  expectDuty(x4.update(kFiveRadPerSec, 300, sample + 105000U), 0);
  expectDuty(x4.update(kFiveRadPerSec, 300, sample + 125000U), 140.0f / 255.0f);
}


void feedforward() {
  // 20 PWM counts static + 2 PWM counts per rad/s: 30 counts at 5 rad/s.
  J4SpeedLoop loop(kX2, 20.0f, 2.0f);
  expectDuty(loop.update(kFiveRadPerSec, 0, 0), 0);
  expectDuty(loop.update(kFiveRadPerSec, 0, 20000), 170.0f / 255.0f);
  expectDuty(loop.update(-kFiveRadPerSec, 0, 21000), 0);
  expectDuty(loop.update(-kFiveRadPerSec, 0, 41000), -170.0f / 255.0f);

  // Feedforward counts toward saturation, so the capped samples store no integral.
  J4SpeedLoop capped(kX2, 20.0f, 2.0f);
  expectDuty(capped.update(1, 0, 0), 0);
  for (uint32_t t = 20000; t <= 200000; t += 20000) {
    expectDuty(capped.update(1, 0, t), 0.70f);
  }
  expectDuty(capped.update(kFiveRadPerSec, 0, 220000), 170.0f / 255.0f);
}

void leftWheelAndStall() {
  J4SpeedLoop left(8327.0f / 3.0f, 0, 0, 20);
  left.update(kFiveRadPerSec, 0, 0);
  expectDuty(left.update(kFiveRadPerSec, 0, 20000), 115.0f / 255.0f);
  for (uint32_t t = 40000; t < 600000; t += 20000) {
    left.update(kFiveRadPerSec, 0, t);
    assert(!left.trackingFault());
  }
  left.update(kFiveRadPerSec, 0, 600000);
  assert(left.trackingFault());
  left.reset();
  assert(!left.trackingFault());
}

void configuredPwmLimit() {
  // A 100-count cap holds duty at 100/255 under saturation in both directions.
  J4SpeedLoop loop(kX2, 0, 0, 25.0f, 100.0f);
  expectDuty(loop.update(1, 0, 0), 0);
  for (uint32_t t = 20000; t <= 200000; t += 20000) {
    expectDuty(loop.update(1, 0, t), 100.0f / 255.0f);
  }
  expectDuty(loop.update(-1, 0, 201000), 0);
  expectDuty(loop.update(-1, 0, 221000), -100.0f / 255.0f);
}
}

int main() {
  stepStopAndReverse();
  saturationAndRecovery();
  timingAndEncoderScale();
  feedforward();
  leftWheelAndStall();
  configuredPwmLimit();
}
