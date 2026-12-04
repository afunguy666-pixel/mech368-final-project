// MECH 368 手持遥控器（BLE 中心设备）
// Nano 33 BLE Sense Rev2 随握杆倾斜。USB 串口 115200：m 启动、d 停车、e 急停、
// z 校零、t 查看方向。D2/D3/D4 均为可选按钮。急停只能在车上向上挥手解除。
//
// 按键均接 GND（内部上拉）：
//   D2 急停：按下立即发送 ESTOP（大红按钮）
//   D3 启动：短按 = 遥控驾驶，长按 1 s = 自主巡线
//   D4 长按 1 s = 正常停车（DISARM）

#include <ArduinoBLE.h>
#include <Arduino_BMI270_BMM150.h>
#include "protocol.h"
#include "tilt_drive.h"

#define CAR_NAME      "MECH368-CAR-01"   // 与车端 config.h 的 BLE_NAME 一致
#define PIN_ESTOP     2
#define PIN_START     3
#define PIN_RECOVER   4
#define SEND_MS       50
#define LONG_MS       1000

BLEDevice car;
BLECharacteristic cmdChar;
BLECharacteristic telChar;
TiltDrive tilt;
bool imuOk, scanning, linked, haveTelemetry, stopPending, printTilt;
uint8_t carState = ST_DISARMED;
uint32_t connectedMs, lastTelemetryMs, lastSendMs, lastPrintMs;
constexpr uint32_t telemetryTimeoutMs = 350;

struct Button {
  uint8_t pin;
  bool stable = HIGH, last = HIGH, longFired = false;
  uint32_t tChange = 0, tDown = 0;
  explicit Button(uint8_t p) : pin(p) {}
  // 返回：0 无，1 按下，2 短按松开，3 长按
  uint8_t poll() {
    uint32_t now = millis();
    bool r = digitalRead(pin);
    if (r != last) { last = r; tChange = now; }
    if (now - tChange > 20 && r != stable) {
      stable = r;
      if (stable == LOW) { tDown = now; longFired = false; return 1; }
      if (!longFired) return 2;
    }
    if (stable == LOW && !longFired && now - tDown >= LONG_MS) { longFired = true; return 3; }
    return 0;
  }
};
Button btnStart(PIN_START), btnRecover(PIN_RECOVER);

bool send(uint8_t op, int8_t a = 0, int8_t b = 0, bool withResponse = false) {
  uint8_t buf[3] = {op, (uint8_t)a, (uint8_t)b};
  return cmdChar.writeValue(buf, op == OP_DRIVE ? 3 : 1, withResponse);
}

void connectCar() {
  digitalWrite(LED_BUILTIN, (millis() / 150) & 1);
  if (!scanning) {
    scanning = BLE.scanForName(CAR_NAME);
    return;
  }
  BLEDevice d = BLE.available();
  if (!d) return;
  BLE.stopScan();
  scanning = false;
  if (!d.connect()) return;
  if (!d.discoverAttributes()) { d.disconnect(); return; }
  cmdChar = d.characteristic(CAR_CMD_UUID);
  telChar = d.characteristic(CAR_TELEM_UUID);
  if (!cmdChar || !cmdChar.canWrite() || !telChar || !telChar.canSubscribe() || !telChar.subscribe()) {
    Serial.println("RevD BLE characteristics unavailable");
    d.disconnect();
    return;
  }
  car = d;
  linked = true;
  haveTelemetry = false;
  carState = ST_DISARMED;
  tilt.interrupt();  // 回中后才能重新给出轮速
  connectedMs = millis();
  send(stopPending ? OP_ESTOP : OP_HEARTBEAT);
  Serial.println("BLE connected; hold upright, then m=manual, t=tilt, e=estop");
}

void printTelemetry(const Telemetry& t) {
  static const char* names[] = {"DISARMED", "MANUAL", "AUTO", "ESTOP", "CALIBRATE", "TEST"};
  Serial.print(t.state < 6 ? names[t.state] : "?");
  Serial.print(" reason="); Serial.print(t.reason);
  Serial.print(" vbat="); Serial.print(t.vbat_mV / 1000.0f, 2);
  Serial.print(" pos="); Serial.print(t.linePos);
  Serial.print(" obs="); Serial.print((t.flags & TF_OBS_L) ? 'L' : '-'); Serial.print((t.flags & TF_OBS_R) ? 'R' : '-');
  Serial.print(" cps="); Serial.print(t.speedL); Serial.print(','); Serial.println(t.speedR);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_RECOVER, INPUT_PULLUP);
  imuOk = IMU.begin();
  if (!imuOk) Serial.println("BMI270 init failed");
  if (!BLE.begin()) {
    Serial.println("BLE init failed");
    while (true) { digitalWrite(LED_BUILTIN, (millis() / 50) & 1); }
  }
  BLE.setTimeout(100);
}

void loop() {
  BLE.poll();
  uint32_t now = millis();
  float ax, ay, az;
  if (imuOk && IMU.accelerationAvailable() && IMU.readAcceleration(ax, ay, az))
    tilt.sample(now, ax, ay, az);
  const WheelCommand wheels = tilt.command(now);
  const int key = Serial.available() ? Serial.read() : -1;
  const uint8_t start = btnStart.poll(), recover = btnRecover.poll();
  const bool stopHeld = digitalRead(PIN_ESTOP) == LOW;
  const bool newStop = key == 'e' || key == 'x' || (stopHeld && !stopPending);
  if (newStop) stopPending = true;
  if (key == 't') printTilt = !printTilt;
  if (key == 'h' || key == '?') Serial.println("m=manual d=disarm e=estop UP on car=clear z=rezero t=tilt");
  if (key == 'z' && (!linked || carState == ST_DISARMED || carState == ST_ESTOP)) {
    tilt.requestZero();
    Serial.println("Hold grip upright and still");
  }
  if (printTilt && now - lastPrintMs >= 200) {
    lastPrintMs = now;
    Serial.print(!imuOk ? "no-IMU" : !tilt.calibrated() ? "zeroing" :
                 !tilt.ready(now) ? "wait-neutral" : tilt.neutral(now) ? "neutral" : "tilt");
    Serial.print(" pitch="); Serial.print(tilt.pitchDeg(), 1);
    Serial.print(" roll="); Serial.print(tilt.rollDeg(), 1);
    Serial.print(" L/R="); Serial.print(wheels.left); Serial.print('/'); Serial.println(wheels.right);
  }
  if (linked && !car.connected()) {
    linked = haveTelemetry = false;
    tilt.interrupt();
    Serial.println("BLE disconnected");
  }
  if (!linked) { connectCar(); return; }

  if (telChar.valueUpdated()) {
    Telemetry t;
    if (telChar.valueLength() == (int)sizeof(t) && telChar.readValue(&t, sizeof(t)) == (int)sizeof(t)) {
      if (!haveTelemetry || t.state != carState) printTelemetry(t);
      haveTelemetry = true;
      lastTelemetryMs = millis();
      carState = t.state;
      if (carState == ST_ESTOP && !stopHeld && !newStop) stopPending = false;
    }
  }
  now = millis();
  const bool online = haveTelemetry && now - lastTelemetryMs < telemetryTimeoutMs;
  digitalWrite(LED_BUILTIN, online || ((now / 150) & 1));
  if (!online && now - connectedMs >= telemetryTimeoutMs) {
    if (haveTelemetry) { stopPending = true; send(OP_ESTOP, 0, 0, true); }
    car.disconnect();  // 车端断链急停；重新发现服务并订阅遥测
    return;
  }

  const bool tiltStop = !stopPending && carState == ST_MANUAL && !tilt.ready(now);
  if (tiltStop) stopPending = true;
  if (stopPending) {
    if (newStop || tiltStop || now - lastSendMs >= SEND_MS) {
      send(OP_ESTOP, 0, 0, true);
      lastSendMs = now;
      if (tiltStop) {
        Serial.print("TILT ESTOP: ");
        Serial.println(tilt.stopReason(now));
      }
    }
    return;
  }
  if (key == 'd' || recover == 3) send(OP_DISARM, 0, 0, true);
  else if (key == 'c' || recover == 2) Serial.println("Clear E-stop with UP on the car");
  else if (online && start == 3) send(OP_ARM_AUTO, 0, 0, true);
  else if (key == 'm' || start == 2) {
    if (online && carState == ST_DISARMED && tilt.neutral(now)) {
      if (send(OP_DRIVE, 0, 0, true)) send(OP_ARM_MANUAL, 0, 0, true);
    } else Serial.println("Manual requires DISARMED, live telemetry and a centered grip (t=tilt)");
  }
  if (now - lastSendMs >= SEND_MS) {
    lastSendMs = now;
    if (online && tilt.ready(now)) send(OP_DRIVE, wheels.left, wheels.right);
    else send(OP_HEARTBEAT);
  }
}
