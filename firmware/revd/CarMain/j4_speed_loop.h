#pragma once
#include <math.h>
#include <stdint.h>

// RevD J4 bench PI. One unit of normalized wheel command requests 8 rad/s.
class J4SpeedLoop {
 public:
  explicit J4SpeedLoop(float countsPerRev) : countsPerRev_(countsPerRev) {}

  void reset() {
    direction_ = 0;
    integralPwm_ = 0;
    duty_ = 0;
  }

  float update(float command, int32_t count, uint32_t nowUs) {
    constexpr uint32_t periodUs = 20000;
    if (fabsf(command) < 0.01f) {
      reset();
      return 0;
    }

    const int direction = command > 0 ? 1 : -1;
    const uint32_t elapsedUs = nowUs - previousUs_;
    if (direction != direction_ || elapsedUs > 5 * periodUs) {
      reset();
      direction_ = direction;
      previousCount_ = count;
      previousUs_ = nowUs;
      nextUs_ = nowUs + periodUs;
      return 0;
    }
    if (static_cast<int32_t>(nowUs - nextUs_) < 0) return duty_;

    const float dt = elapsedUs * 1e-6f;
    const int32_t delta = static_cast<int32_t>(static_cast<uint32_t>(count) - previousCount_);
    const float omega = delta * 6.28318530718f / (countsPerRev_ * dt);
    previousCount_ = count;
    previousUs_ = nowUs;
    nextUs_ += periodUs;
    if (static_cast<int32_t>(nowUs - nextUs_) >= 0) nextUs_ = nowUs + periodUs;

    constexpr float maxRadS = 8.0f;  // signed command range in the bench sketch
    constexpr float kp = 25.0f, ki = 150.0f;  // rad/s error to PWM units; Kd = 0
    constexpr float fullPwm = 255.0f, limit = 0.70f * fullPwm;
    const float error = fminf(fabsf(command), 1.0f) * maxRadS - direction * omega;
    const float p = kp * error;
    const float candidateI = fmaxf(-limit, fminf(limit, integralPwm_ + ki * error * dt));
    const float candidate = p + candidateI;
    if (!((candidate > limit && error > 0) || (candidate < 0 && error < 0))) {
      integralPwm_ = candidateI;
    }
    // Overspeed may coast to zero. Only a command reversal changes drive direction.
    duty_ = direction * fmaxf(0.0f, fminf(limit, p + integralPwm_)) / fullPwm;
    return duty_;
  }

 private:
  const float countsPerRev_;
  int direction_ = 0;
  float integralPwm_ = 0, duty_ = 0;
  uint32_t previousCount_ = 0, previousUs_ = 0, nextUs_ = 0;
};
