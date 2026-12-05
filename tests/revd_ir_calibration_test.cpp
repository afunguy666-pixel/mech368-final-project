#include "calibration.h"
#include <cassert>

static Cal::Range range(uint16_t lo, uint16_t hi) {
  Cal::Range a;
  for (unsigned i = 0; i < Cal::frames; ++i) a.add(i & 1 ? hi : lo);
  assert(a.n == Cal::frames && a.low == lo && a.high == hi);
  assert(a.sum == (uint32_t(lo) + hi) * (Cal::frames / 2));
  return a;
}

int main() {
  uint16_t t = 123;
  Cal::Range floor = range(3920, 3978), tape = range(4000, 4060);
  assert(Cal::threshold(floor, tape, t) == Cal::Result::Valid && t == 3989);
  assert(Cal::threshold(range(4000,4040),range(4041,4095),t) == Cal::Result::Valid && t == 4040);
  assert(Cal::threshold(range(0,0),range(4095,4095),t) == Cal::Result::Valid && t == 2047);
  assert(Cal::threshold(range(3950,4010),range(4000,4040),t) == Cal::Result::Overlap);
  assert(Cal::threshold(range(3950,4000),range(4000,4040),t) == Cal::Result::Overlap);
  assert(Cal::threshold(tape,floor,t) == Cal::Result::Reversed);
  assert(Cal::threshold(Cal::Range(),tape,t) == Cal::Result::Missing);
  --tape.n;
  assert(Cal::threshold(floor,tape,t) == Cal::Result::Missing);
}
