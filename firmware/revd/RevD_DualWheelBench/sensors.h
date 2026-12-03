#pragma once

namespace Sensors {
  void begin();
  bool latchSet();
  bool driverFault();
  float batteryVolts();
}
