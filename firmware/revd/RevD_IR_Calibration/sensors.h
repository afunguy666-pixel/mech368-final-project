#pragma once
#include "config.h"

namespace Sensors {
  void begin();
  void readLine(uint16_t (&raw)[4]);
  bool latchSet();
  bool driverFault();
}
