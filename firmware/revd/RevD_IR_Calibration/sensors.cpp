#include "sensors.h"

namespace {
  void selectChannel(uint8_t ch) {
    digitalWrite(PIN_MUX_S0, ch & 1);
    digitalWrite(PIN_MUX_S1, (ch >> 1) & 1);
    digitalWrite(PIN_MUX_S2, (ch >> 2) & 1);
  }
}

void Sensors::begin() {
  analogReadResolution(12);
  pinMode(PIN_MUX_S0, OUTPUT); pinMode(PIN_MUX_S1, OUTPUT); pinMode(PIN_MUX_S2, OUTPUT);
  pinMode(PIN_MUX_Z, INPUT);
  pinMode(PIN_IREN, OUTPUT); digitalWrite(PIN_IREN, LOW);  // emitters are directly grounded
}

void Sensors::readLine(uint16_t (&raw)[4]) {
  static const uint8_t channels[] = {0, 1, 3, 4}; // S1..S4 on J5-4/5/7/8
  for (uint8_t i = 0; i < 4; ++i) {
    selectChannel(channels[i]);
    delayMicroseconds(100);
    analogRead(PIN_MUX_Z);
    uint32_t sum = 0;
    for (uint8_t j = 0; j < 10; ++j) sum += analogRead(PIN_MUX_Z);
    raw[i] = sum / 10;
  }
}

bool Sensors::latchSet() {
  selectChannel(7);
  delayMicroseconds(100);
  analogRead(PIN_MUX_Z);
  return analogRead(PIN_MUX_Z) > 4095 / 2;
}

bool Sensors::driverFault() { return analogRead(PIN_FAULT) < 4095 / 3; }
