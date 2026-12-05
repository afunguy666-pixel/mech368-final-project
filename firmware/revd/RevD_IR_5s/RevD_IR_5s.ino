// One standalone RevD test. Any J5 sensor seeing black triggers one five-second
// straight run per reset. No remote, J6 input, navigation or gesture required.
#include "config.h"
#include "sensors.h"
#include "motors.h"
#include "encoders.h"
#include "j4_speed_loop.h"
#include "line_reading.h"
#include <stdio.h>
#if defined(ARDUINO_ARCH_MBED) && defined(SERIAL_CDC)
#include "USB/PluggableUSBSerial.h"
#endif

enum class Phase : uint8_t { Waiting, Running, Stopped };
static Phase phase = Phase::Waiting;
static const char* stopReason = ""; // stopTrial receives string literals with static lifetime
static J4SpeedLoop leftLoop(Trial::leftCPR, 0, 0, Trial::leftKp);
static J4SpeedLoop rightLoop(Trial::rightCPR, 0, 0, Trial::rightKp);
static uint16_t raw[4] = {};
static Line::Reading ir;
static uint32_t startedMs = 0, nextSampleUs = 0, nextSafetyUs = 0;
static bool diagnostics = true;
static uint8_t triggerMask = 0; // retained after the run, even if the tape has moved

// A slow USB monitor must not hold up the motor timer. The Nano USB CDC
// endpoint takes one short packet or skips it when it is busy/disconnected.
static void tryMonitorWrite(char* line, size_t size) {
#if defined(ARDUINO_ARCH_MBED) && defined(SERIAL_CDC)
  uint32_t sent = 0;
  _SerialUSB.send_nb(reinterpret_cast<uint8_t*>(line), size, &sent);
#else
  (void)size;
  if (Serial) Serial.print(line); // project host simulator
#endif
}

static void stopTrial(const char* reason) {
  if (phase == Phase::Stopped) return; // keep the first cause until RESET
  Motors::disarm(); // drop D10 before printing anything
  leftLoop.reset(); rightLoop.reset();
  stopReason = reason;
  phase = Phase::Stopped;
  digitalWrite(LEDB, HIGH);
  if (Serial) { Serial.print("[STOPPED] "); Serial.println(reason); }
}

static void startTrial() {
  if (Sensors::driverFault()) { stopTrial("driver fault"); return; }
  if (digitalRead(PIN_BTN) == LOW) { stopTrial("SW2"); return; }
  if (!Motors::arm()) { stopTrial("latch failed"); return; }
  startedMs = millis();
  triggerMask = ir.blackMask;
  phase = Phase::Running;
  digitalWrite(LEDB, LOW);
  char msg[] = "[RUN] IR detected, straight for 5 s\r\n";
  tryMonitorWrite(msg, sizeof(msg) - 1);
}

static void maskText(uint8_t mask, char* text) {
  for (uint8_t i = 0; i < 4; ++i) text[i] = (mask & (1U << i)) ? '1' : '0';
  text[4] = '\0';
}

static void showIR() {
  char black[5], trigger[5], mm[8] = "--", line[96];
  maskText(ir.blackMask, black);
  maskText(triggerMask, trigger);
  if (ir.status == Line::Status::Found)
    snprintf(mm, sizeof(mm), "%ld", lroundf(ir.position * Line::RevD::outerMm));
  const char* state = phase == Phase::Waiting ? "WAIT" : phase == Phase::Running ? "RUN" : "STOP";
  const int n = snprintf(line, sizeof(line),
      "IR %s S1=%u S2=%u S3=%u S4=%u B=%s T=%s mm=%s%s%s\r\n",
      state, unsigned(raw[0]), unsigned(raw[1]), unsigned(raw[2]), unsigned(raw[3]),
      black, trigger, mm, phase == Phase::Stopped ? " reason=" : "", stopReason);
  if (n <= 0 || size_t(n) >= sizeof(line)) return;
  if (phase == Phase::Stopped) {
    // These rows can span two USB packets. D10 is already low and latched off.
    if (Serial) Serial.print(line);
  } else {
    tryMonitorWrite(line, size_t(n)); // short, nonblocking while waiting or driving
  }
}

void setup() {
  Motors::begin(); // leave the hardware latch disabled until line detection
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(LEDB, OUTPUT); digitalWrite(LEDB, HIGH);
  Serial.begin(115200); // autonomous on battery: do not wait for USB
  Sensors::begin(); Encoders::begin();
  nextSampleUs = nextSafetyUs = micros();
  if (Serial) Serial.println("[WAITING] IR live: B=black now, T=trigger; s=pause/resume, x=stop");
}

void loop() {
  if (phase == Phase::Running && uint32_t(millis() - startedMs) >= Trial::runMs)
    stopTrial("5 s complete");
  if (phase != Phase::Stopped && digitalRead(PIN_BTN) == LOW) stopTrial("SW2");
  if (Serial.available()) {
    const int cmd = Serial.read();
    if (cmd == 'x' && phase != Phase::Stopped) stopTrial("serial");
    if (cmd == 's') diagnostics = !diagnostics;
  }

  const uint32_t now = micros();
  if (static_cast<int32_t>(now - nextSafetyUs) >= 0) {
    nextSafetyUs = now + 10000;
    if (phase == Phase::Running) {
      if (!Sensors::latchSet()) stopTrial("latch cleared");
      else if (Sensors::driverFault()) stopTrial("driver fault");
    }
  }
  if (static_cast<int32_t>(now - nextSampleUs) < 0) return;
  nextSampleUs += Trial::sampleUs;
  if (static_cast<int32_t>(now - nextSampleUs) >= 0) nextSampleUs = now + Trial::sampleUs;

  Sensors::readLine(raw);
  ir = Line::RevD::evaluate(raw);
  if (phase == Phase::Waiting && ir.anyBlack()) startTrial();
  if (phase == Phase::Running) {
    // The line triggers the timer once. Later samples cannot steer or extend it.
    if (uint32_t(millis() - startedMs) >= Trial::runMs) { stopTrial("5 s complete"); return; }
    int32_t l, r; Encoders::snapshot(l, r);
    const uint32_t t = micros();
    const float cmd = Trial::targetRadS / Trial::loopFullScaleRadS;
    const float left = leftLoop.update(cmd, l, t), right = rightLoop.update(cmd, r, t);
    if (leftLoop.trackingFault() || rightLoop.trackingFault()) stopTrial("wheel not tracking");
    else Motors::set(left, right);
  }
  static uint32_t lastPrint = 0;
  if (diagnostics && millis() - lastPrint >= 200) {
    lastPrint = millis(); showIR();
  }
}
