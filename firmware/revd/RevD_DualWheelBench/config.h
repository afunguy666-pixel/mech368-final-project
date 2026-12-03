#pragma once
#include <Arduino.h>

// MECH 368 RevD Y12, Nano 33 BLE Sense Rev2
constexpr uint8_t PIN_L_IN1 = 6, PIN_L_IN2 = 7;  // J3
constexpr uint8_t PIN_R_IN1 = 9, PIN_R_IN2 = 8;  // J4
constexpr uint8_t PIN_ARM = 10, PIN_BTN = 12;
constexpr uint8_t PIN_ENC_LA = 2, PIN_ENC_LB = 3;
constexpr uint8_t PIN_ENC_RA = 4, PIN_ENC_RB = 5;
constexpr uint8_t PIN_MUX_S0 = A0, PIN_MUX_S1 = A1, PIN_MUX_S2 = A2;
constexpr uint8_t PIN_MUX_Z = A3, PIN_FAULT = A6, PIN_VBAT = A7;

constexpr unsigned PWM_FREQ_HZ = 20000;
constexpr float MOTOR_DEADBAND = 0.02f;
#define HAS_LATCH 1
#define MOTOR_L_INVERT 0  // J3 forward confirmed in the dual-motor test.
#define MOTOR_R_INVERT 1  // J4 polarity from the right-wheel bench test.
#define ENC_X4 1
#define ENC_L_INVERT 0    // Three forward wheel revolutions produced +8327 counts.
#define ENC_R_INVERT 1
