#pragma once
#include <math.h>
#include <stdint.h>

// RevD J4 bench PI. One unit of normalized wheel command requests 8 rad/s.
// Optional feedforward adds staticPwm + pwmPerRadS * target (PWM counts) so the
// integral only has to absorb the model error. Both default to 0 (pure PI).
// pwmLimit caps the drive in PWM counts (0-255); the integral clamps to it too.
class J4SpeedLoop {
 public:
  explicit J4SpeedLoop(float countsPerRev, float ffStaticPwm = 0, float ffPwmPerRadS = 0,
                       float kp = 25.0f, float pwmLimit = 0.70f * 255.0f)
      : countsPerRev_(countsPerRev), ffStaticPwm_(ffStaticPwm), ffPwmPerRadS_(ffPwmPerRadS), kp_(kp),
        limit_(pwmLimit) {}

  void reset() {
    direction_ = 0;
    integralPwm_ = 0;
    duty_ = 0;
    trackingFault_ = false;
  }

  bool trackingFault() const { return trackingFault_; }

  float update(float command, int32_t count, uint32_t nowUs, float launchPwm = 0) {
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
      lastMotionUs_ = nowUs;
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
    constexpr float ki = 150.0f;  // rad/s error to PWM units; Kd = 0
    constexpr float fullPwm = 255.0f;
    const float limit = fminf(fmaxf(limit_, 0.0f), fullPwm);
    const float target = fminf(fabsf(command), 1.0f) * maxRadS;
    const float error = target - direction * omega;
    const float ff = ffStaticPwm_ + ffPwmPerRadS_ * target + launchPwm;
    const float p = kp_ * error;
    const float candidateI = fmaxf(-limit, fminf(limit, integralPwm_ + ki * error * dt));
    const float candidate = ff + p + candidateI;
    if (!((candidate > limit && error > 0) || (candidate < 0 && error < 0))) {
      integralPwm_ = candidateI;
    }
    // Overspeed may coast to zero. Only a command reversal changes drive direction.
    duty_ = direction * fmaxf(0.0f, fminf(limit, ff + p + integralPwm_)) / fullPwm;
    // Dual-wheel bench watchdog. Allow coasting during a commanded reversal.
    if (direction * omega > 0.1f || fabsf(duty_) < 0.15f) lastMotionUs_ = nowUs;
    trackingFault_ = nowUs - lastMotionUs_ >= 600000;
    return duty_;
  }

 private:
  const float countsPerRev_;
  const float ffStaticPwm_, ffPwmPerRadS_, kp_, limit_;
  int direction_ = 0;
  float integralPwm_ = 0, duty_ = 0;
  uint32_t previousCount_ = 0, previousUs_ = 0, nextUs_ = 0;
  uint32_t lastMotionUs_ = 0;
  bool trackingFault_ = false;
};
