// Host stand-in for the parts of the mbed OS API that sketches use directly on
// the Nano 33 BLE. Only mbed::PwmOut is provided: its duty cycle is routed to
// the same simulated pin state as analogWrite().
#ifndef FWSIM_MBED_H
#define FWSIM_MBED_H

#include <Arduino.h>

void fwsimPwmWrite(PinName pin, float duty);  // Runtime.cpp

namespace mbed {
class PwmOut {
 public:
  explicit PwmOut(PinName pin) : pin_(pin) {}
  void period_us(int us) { periodUs_ = us; }
  void period_ms(int ms) { periodUs_ = ms * 1000; }
  void period(float seconds) { periodUs_ = static_cast<int>(seconds * 1e6f); }
  void pulsewidth_us(int us) { write(periodUs_ > 0 ? static_cast<float>(us) / periodUs_ : 0.0f); }
  void write(float duty) {
    duty_ = duty < 0.0f ? 0.0f : (duty > 1.0f ? 1.0f : duty);
    fwsimPwmWrite(pin_, duty_);
  }
  float read() const { return duty_; }
  PwmOut& operator=(float duty) { write(duty); return *this; }
  operator float() const { return duty_; }

 private:
  PinName pin_;
  int periodUs_ = 20000;
  float duty_ = 0.0f;
};
}  // namespace mbed

#endif
