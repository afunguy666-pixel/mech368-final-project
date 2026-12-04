#include "link.h"

#if USE_BLE
#include <ArduinoBLE.h>

namespace {
  BLEService svc(CAR_SERVICE_UUID);
  BLECharacteristic cmdChar(CAR_CMD_UUID, BLEWrite | BLEWriteWithoutResponse, CMD_MAX_LEN);
  BLECharacteristic telChar(CAR_TELEM_UUID, BLERead | BLENotify, sizeof(Telemetry));

  bool bleOk = false;
  bool conn = false;
  bool rxSinceConnect = false;
  bool linkLost = false, stopPending = false, haveDrive = false;
  uint32_t lastRxMs = 0;
  uint32_t lastDriveMs = 0;
  Link::Drive drv;

  // 小环形队列：一次 poll 内收到多条命令（例如急停后紧跟心跳）也不会丢
  uint8_t q[8];
  uint8_t qHead = 0, qTail = 0;
  void push(uint8_t op) {
    uint8_t next = (qHead + 1) & 7;
    if (next != qTail) { q[qHead] = op; qHead = next; }
  }

  void resetSession() {
    rxSinceConnect = false;
    haveDrive = false;
    drv = Link::Drive();
    qHead = qTail = 0;
  }

  void onConnect(BLEDevice) {
    resetSession();
    conn = true;
    Serial.println("BLE connected");
  }

  void onDisconnect(BLEDevice) {
    resetSession();
    conn = false;
    linkLost = true;
    Serial.println("BLE disconnected");
  }

  void onCmdWritten(BLEDevice, BLECharacteristic c) {
    const int n = c.valueLength();
    const uint8_t* v = c.value();
    if (!conn || n < 1 || v[0] > OP_CALIBRATE) return;
    const uint8_t op = v[0];
    if (n != (op == OP_DRIVE ? 3 : 1)) return;
    if (op == OP_DRIVE && (abs((int8_t)v[1]) > 100 || abs((int8_t)v[2]) > 100)) return;
    const uint32_t now = millis();
    if (rxSinceConnect && now - lastRxMs >= LINK_TIMEOUT_MS) {
      resetSession();
      linkLost = true;
    }
    lastRxMs = now;
    rxSinceConnect = true;
    if (op == OP_ESTOP) {
      stopPending = true;
      qHead = qTail = 0;
      haveDrive = false;
    } else if (stopPending || linkLost) {
      return;
    } else if (op == OP_DRIVE) {
      drv.left = (int8_t)v[1];
      drv.right = (int8_t)v[2];
      lastDriveMs = now;
      haveDrive = true;
    } else if (op == OP_HEARTBEAT) {
      haveDrive = false;
    } else {
      if (op == OP_DISARM) qHead = qTail = 0;
      push(op);
    }
  }
}

void Link::begin() {
  bleOk = BLE.begin();
  if (!bleOk) { Serial.println("BLE init failed"); return; }
  BLE.setLocalName(BLE_NAME);
  BLE.setDeviceName(BLE_NAME);
  BLE.setAdvertisedService(svc);
  svc.addCharacteristic(cmdChar);
  svc.addCharacteristic(telChar);
  BLE.addService(svc);
  BLE.setEventHandler(BLEConnected, onConnect);
  BLE.setEventHandler(BLEDisconnected, onDisconnect);
  cmdChar.setEventHandler(BLEWritten, onCmdWritten);
  BLE.advertise();
  Serial.print("BLE advertising as ");
  Serial.println(BLE_NAME);
}

void Link::poll() {
  if (!bleOk) return;
  BLE.poll();
  if (rxSinceConnect && millis() - lastRxMs >= LINK_TIMEOUT_MS) {
    resetSession();
    linkLost = true;
  }
}

bool Link::takeLinkLoss() {
  const bool lost = linkLost;
  linkLost = false;
  return lost;
}

bool Link::connected() { return conn; }

bool Link::fresh() {
  return conn && rxSinceConnect && (millis() - lastRxMs) < LINK_TIMEOUT_MS;
}

bool Link::popCommand(uint8_t& op) {
  if (stopPending) {
    op = OP_ESTOP;
    stopPending = false;
    return true;
  }
  if (qTail == qHead) return false;
  op = q[qTail];
  qTail = (qTail + 1) & 7;
  return true;
}

static bool driveFresh() {
  return Link::fresh() && haveDrive && millis() - lastDriveMs < LINK_TIMEOUT_MS;
}

bool Link::neutralDrive() { return driveFresh() && drv.left == 0 && drv.right == 0; }
Link::Drive Link::drive() { return driveFresh() ? drv : Drive(); }

void Link::sendTelemetry(const Telemetry& t) {
  if (conn) telChar.writeValue((const uint8_t*)&t, sizeof(t));
}

#else  // USE_BLE == 0：台架调试用空实现，遥控始终视为离线

void Link::begin() {}
void Link::poll() {}
bool Link::connected() { return false; }
bool Link::fresh() { return false; }
bool Link::takeLinkLoss() { return false; }
bool Link::neutralDrive() { return false; }
bool Link::popCommand(uint8_t&) { return false; }
Link::Drive Link::drive() { return Drive(); }
void Link::sendTelemetry(const Telemetry&) {}

#endif
