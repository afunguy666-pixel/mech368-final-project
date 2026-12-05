#pragma once
// RevD pins, encoder polarities and bench constants from feature/revd-tilt-remote.
#include <Arduino.h>
#define PIN_L_IN1 6
#define PIN_L_IN2 7
#define PIN_R_IN1 9
#define PIN_R_IN2 8
#define PIN_ARM 10
#define PIN_IREN 11
#define PIN_BTN 12
#define PIN_ENC_LA 2
#define PIN_ENC_LB 3
#define PIN_ENC_RA 4
#define PIN_ENC_RB 5
#define PIN_MUX_S0 A0
#define PIN_MUX_S1 A1
#define PIN_MUX_S2 A2
#define PIN_MUX_Z A3
#define PIN_FAULT A6
#define HAS_LATCH 1
#define MOTOR_L_INVERT 0
#define MOTOR_R_INVERT 1
#define ENC_X4 1
#define ENC_L_INVERT 0
#define ENC_R_INVERT 1
#define PWM_FREQ_HZ 20000
#define MOTOR_DEADBAND 0.02f

namespace Trial {
  constexpr uint32_t runMs = 5000;
  constexpr uint32_t sampleUs = 20000;
  constexpr float targetRadS = 1.5f; // forward for both wheels
  constexpr float loopFullScaleRadS = 8.0f;
  constexpr float leftCPR = 8327.0f / 3.0f, rightCPR = 2712.2f;
  constexpr float leftKp = 20.0f, rightKp = 25.0f;
}
