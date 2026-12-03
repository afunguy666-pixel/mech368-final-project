#include "config.h"
#include "sensors.h"

constexpr int ADC_MAX_COUNT = 4095;

void Sensors::begin() {
  pinMode(PIN_BTN, INPUT_PULLUP);
  analogReadResolution(12);
  // The only mux signal this test needs is channel 7 (LATCHQ).
  for (uint8_t pin : {PIN_MUX_S0, PIN_MUX_S1, PIN_MUX_S2}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }
  delayMicroseconds(20);
}

bool Sensors::latchSet() {
  return analogRead(PIN_MUX_Z) > ADC_MAX_COUNT / 2;
}

bool Sensors::driverFault() {
  return analogRead(PIN_FAULT) < ADC_MAX_COUNT / 3;
}

float Sensors::batteryVolts() {
  return analogRead(PIN_VBAT) * (3.3f / ADC_MAX_COUNT) * 3.2f;  // 22k/10k divider
}
