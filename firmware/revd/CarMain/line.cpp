#include "line.h"

namespace {
  uint16_t lo[NUM_LINE];
  uint16_t hi[NUM_LINE];
  bool calibrated = false;
  bool lowTape = LINE_IS_DARK;
  const uint16_t MIN_SPAN = 200;  // 每一路黑白差至少这么多计数才算校准成功
}

void Line::resetCalibration() {
  for (uint8_t i = 0; i < NUM_LINE; i++) { lo[i] = ADC_MAX; hi[i] = 0; }
  calibrated = false;
}

void Line::addCalibrationSample(const uint16_t* refl) {
  bool ok = true;
  for (uint8_t i = 0; i < NUM_LINE; i++) {
    if (refl[i] < lo[i]) lo[i] = refl[i];
    if (refl[i] > hi[i]) hi[i] = refl[i];
    if (hi[i] < lo[i] + MIN_SPAN) ok = false;
  }
  calibrated = ok;
}

bool Line::isCalibrated() { return calibrated; }

namespace {
  float normalized(uint8_t i, uint16_t sample) {
    const float base = calibrated ? lo[i] : 0.0f;
    const float span = calibrated ? float(hi[i] - lo[i]) : float(ADC_MAX);
    return constrain((sample - base) / span, 0.0f, 1.0f);
  }
  float strength(uint8_t i, uint16_t sample) {
    const float n = normalized(i, sample);
    return lowTape ? 1.0f - n : n;
  }
}

// Start centred over 50 mm tape. The two middle spots must see tape and
// both outer spots floor. Black tape can reflect MORE near-IR than wood.
bool Line::selectTape(const uint16_t* refl) {
  if (!calibrated || NUM_LINE != 4) return false;
  uint8_t high = 0;
  for (uint8_t i = 0; i < NUM_LINE; ++i) {
    const float n = normalized(i, refl[i]);
    if (n > 0.35f && n < 0.65f) return false;
    if (n >= 0.65f) high |= 1u << i;
  }
  if (high != 6 && high != 9) return false;
  lowTape = high == 9;
  Serial.println(lowTape ? "tape=low" : "tape=high");
  return true;
}

uint8_t Line::mask(const uint16_t* refl) {
  uint8_t bits = 0;
  for (uint8_t i = 0; i < NUM_LINE; ++i)
    if (strength(i, refl[i]) >= LINE_FOUND_THRESH) bits |= 1u << i;
  return bits;
}

bool Line::position(const uint16_t* refl, float& pos) {
  float sum = 0, wsum = 0, best = 0;
  for (uint8_t i = 0; i < NUM_LINE; i++) {
    float d = strength(i, refl[i]);
    if (d > best) best = d;
    d = max(0.0f, d - LINE_NOISE_FLOOR);
    float x = (NUM_LINE > 1) ? (2.0f * i / (NUM_LINE - 1) - 1.0f) : 0.0f;
    sum += d * x;
    wsum += d;
  }
  if (best < LINE_FOUND_THRESH || wsum <= 0) return false;
  pos = sum / wsum;
  return true;
}

void Line::printCalibration(Stream& s) {
  s.print(calibrated ? "line cal OK  " : "line cal INCOMPLETE  ");
  for (uint8_t i = 0; i < NUM_LINE; i++) {
    s.print(lo[i]); s.print('-'); s.print(hi[i]); s.print(' ');
  }
  s.println();
}
