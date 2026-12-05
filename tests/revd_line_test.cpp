#include "line_reading.h"
#include <cassert>
#include <cmath>
#include <cstring>

int main() {
  using namespace Line;
  const int X = 100;
  const int expectedMm[16] = {X, -30, -10, -20, 10, X, 0, -10,
                              30, X, X, X, 20, X, 10, X};
  const uint16_t supplied[4] = {3822, 3930, 3941, 3872};
  for (uint8_t mask = 0; mask < 16; ++mask) {
    uint16_t raw[4];
    for (unsigned i = 0; i < 4; ++i) {
      assert(RevD::thresholds[i] == supplied[i]);
      raw[i] = supplied[i] + ((mask >> i) & 1);
    }
    Reading r = RevD::evaluate(raw);
    assert(r.blackMask == mask);
    assert(r.anyBlack() == (mask != 0));
    if (!mask) assert(r.status == Status::Lost);
    else if (expectedMm[mask] == X) assert(r.status == Status::Ambiguous);
    else {
      assert(r.status == Status::Found);
      const float mm = r.position * RevD::outerMm;
      assert(std::fabs(mm - expectedMm[mask]) < 0.001f);
      const int e = expectedMm[mask];
      const char* label = e <= -20 ? "TURN LEFT" : e < 0 ? "SLIGHT LEFT" :
                          e >= 20 ? "TURN RIGHT" : e > 0 ? "SLIGHT RIGHT" : "GO STRAIGHT";
      assert(std::strcmp(RevD::direction(mm), label) == 0);
    }
  }
}
