#pragma once
#include <stdint.h>

namespace Line {
  enum class Status : uint8_t { Lost, Ambiguous, Found };
  struct Reading {
    Status status = Status::Lost;
    uint8_t blackMask = 0;  // bit 0 is S1 (far left)
    float position = 0;     // normalized position, valid only when status is Found
    bool anyBlack() const { return blackMask != 0; }
  };

  namespace RevD {
    constexpr uint8_t count = 4;
    constexpr uint16_t thresholds[count] = {3822, 3930, 3941, 3872};
    constexpr int8_t positionsMm[count] = {-30, -10, 10, 30};
    constexpr float outerMm = 30.0f;

    inline Reading evaluate(const uint16_t* raw) {
      Reading r;
      int sumMm = 0;
      uint8_t black = 0;
      bool gap = false, separated = false;
      for (uint8_t i = 0; i < count; ++i) {
        if (raw[i] > thresholds[i]) {
          r.blackMask |= static_cast<uint8_t>(1U << i);
          if (gap) separated = true;
          sumMm += positionsMm[i];
          ++black;
        } else if (black) gap = true;
      }
      if (!black) return r;
      if (black == count || separated) {
        r.status = Status::Ambiguous;
        return r;
      }
      r.status = Status::Found;
      r.position = (static_cast<float>(sumMm) / black) / outerMm;
      return r;
    }

    inline const char* direction(float mm) {
      if (mm <= -20) return "TURN LEFT";
      if (mm < 0) return "SLIGHT LEFT";
      if (mm >= 20) return "TURN RIGHT";
      if (mm > 0) return "SLIGHT RIGHT";
      return "GO STRAIGHT";
    }
  }
}
