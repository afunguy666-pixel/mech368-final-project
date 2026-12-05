#pragma once
#include <stdint.h>

namespace Cal {
constexpr uint16_t frames = 100;
struct Range {
  uint16_t low = 4095, high = 0, n = 0;
  uint32_t sum = 0;
  void add(uint16_t v) {
    if (v < low) low = v;
    if (v > high) high = v;
    sum += v;
    ++n;
  }
};
enum class Result { Missing, Reversed, Overlap, Valid };

inline Result threshold(const Range& floor, const Range& tape, uint16_t& out) {
  if (floor.n != frames || tape.n != frames) return Result::Missing;
  if (tape.high < floor.low) return Result::Reversed;
  if (floor.high >= tape.low) return Result::Overlap;
  // Drive uses raw > threshold. Even with a one-count gap this separates
  // every observed floor value from every observed tape value.
  out = floor.high + (tape.low - floor.high) / 2;
  return Result::Valid;
}
}
