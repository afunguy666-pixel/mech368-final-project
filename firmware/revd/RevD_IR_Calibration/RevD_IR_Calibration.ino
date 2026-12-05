// Standalone calibration of the four J5 line sensors on the RevD vehicle.
#include "sensors.h"
#include "line_reading.h"
#include "calibration.h"

static_assert(Line::RevD::count == 4, "J5 calibration expects four sensors");
static Cal::Range floorData[4], tapeData[4], pending[4];
static int8_t capture = -2; // -2 idle, -1 white floor on all four, 0..3 one black sensor
static uint16_t taken = 0;
static bool live = true;
static uint32_t nextUs, lastPrintMs;

static void help() {
  Serial.println("RevD J5 IR calibration | motors OFF | 115200");
  Serial.println("w = capture all on white floor; 1..4 = capture black tape under S1..S4 separately");
  Serial.println("Hold steady until DONE (~2 s). p = results; s = toggle live; x = cancel; h = help");
  Serial.println("LIVE old/new bits read S1..S4 from left to right; ? = no usable new threshold yet.");
}

static void printRange(const Cal::Range& a) {
  if (!a.n) { Serial.print("--"); return; }
  Serial.print(a.low); Serial.print('/'); Serial.print(static_cast<float>(a.sum) / a.n, 1);
  Serial.print('/'); Serial.print(a.high);
}

static void results() {
  uint16_t t[4] = {};
  bool allValid = true;
  Serial.println("RESULT: min/mean/max in 12-bit ADC counts. gap = black min - white max.");
  for (int i = 0; i < 4; ++i) {
    Serial.print('S'); Serial.print(i+1); Serial.print(" white="); printRange(floorData[i]);
    Serial.print(" black="); printRange(tapeData[i]);
    Serial.print(" old="); Serial.print(Line::RevD::thresholds[i]);
    const Cal::Result r = Cal::threshold(floorData[i], tapeData[i], t[i]);
    if (r != Cal::Result::Missing) {
      Serial.print(" gap="); Serial.print(int(tapeData[i].low) - int(floorData[i].high));
    }
    if (r == Cal::Result::Valid) { Serial.print(" new="); Serial.print(t[i]); }
    else {
      allValid = false;
      if (r == Cal::Result::Missing) Serial.print(" MISSING");
      else if (r == Cal::Result::Reversed) Serial.print(" BLACK_LOWER: check surface and polarity");
      else Serial.print(" OVERLAP: repeat at running height");
    }
    Serial.println();
  }
  if (allValid) {
    Serial.print("constexpr uint16_t thresholds[count] = {");
    for (int i = 0; i < 4; ++i) { if (i) Serial.print(", "); Serial.print(t[i]); }
    Serial.println("};");
  }
}

static void command(char c) {
  if (c == '\r' || c == '\n' || c == ' ') return;
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  if (c == 'h' || c == '?') { help(); return; }
  if (c == 'p') { results(); return; }
  if (c == 's') { live = !live; Serial.println(live ? "LIVE ON" : "LIVE OFF"); return; }
  if (c == 'x') { capture = -2; Serial.println("IDLE: previous completed samples kept"); return; }
  if (c != 'w' && (c < '1' || c > '4')) { Serial.println("Use h for help"); return; }
  if (capture != -2) { Serial.println("BUSY: wait for DONE or send x"); return; }
  capture = c == 'w' ? -1 : c - '1';
  taken = 0;
  for (auto& a : pending) a = Cal::Range();
  if (capture == -1) Serial.println("CAPTURE white S1-S4");
  else { Serial.print("CAPTURE black S"); Serial.println(capture+1); }
}

static void sample() {
  uint16_t raw[4]; Sensors::readLine(raw);
  if (capture != -2) {
    for (int i = 0; i < 4; ++i) if (capture == -1 || capture == i) pending[i].add(raw[i]);
    if (++taken == Cal::frames) {
      if (capture == -1) {
        for (int i = 0; i < 4; ++i) floorData[i] = pending[i];
        Serial.println("DONE white S1-S4");
      } else {
        tapeData[capture] = pending[capture];
        Serial.print("DONE black S"); Serial.println(capture+1);
      }
      capture = -2; results();
    }
    return;
  }
  if (!live || millis() - lastPrintMs < 250) return;
  lastPrintMs = millis();
  if (!Serial) return;
  Serial.print("LIVE");
  for (int i = 0; i < 4; ++i) {
    Serial.print(" S"); Serial.print(i+1); Serial.print('='); Serial.print(raw[i]);
  }
  Serial.print(" old=");
  const auto reading = Line::RevD::evaluate(raw);
  for (int i = 0; i < 4; ++i) Serial.print((reading.blackMask >> i) & 1);
  Serial.print(" new=");
  for (int i = 0; i < 4; ++i) {
    uint16_t t = 0;
    if (Cal::threshold(floorData[i], tapeData[i], t) == Cal::Result::Valid)
      Serial.print(raw[i] > t ? '1' : '0');
    else Serial.print('?');
  }
  Serial.println();
}

void setup() {
  pinMode(PIN_ARM, OUTPUT); digitalWrite(PIN_ARM, LOW);
  const uint8_t motorPins[] = {PIN_L_IN1, PIN_L_IN2, PIN_R_IN1, PIN_R_IN2};
  for (uint8_t pin : motorPins) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
  Sensors::begin(); Serial.begin(115200);
  nextUs = micros();
}

void loop() {
  static bool greeted = false;
  if (!greeted && Serial) { greeted = true; help(); }
  if (Serial.available()) command(static_cast<char>(Serial.read()));
  const uint32_t now = micros();
  if (static_cast<int32_t>(now-nextUs) < 0) return;
  nextUs += Trial::sampleUs;
  if (static_cast<int32_t>(now-nextUs) >= 0) nextUs = now + Trial::sampleUs;
  sample();
}
