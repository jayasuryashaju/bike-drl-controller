#include "ble_link.h"
#include <NimBLEDevice.h>
#include <Update.h>

namespace blelink {

static NimBLEServer* srv = nullptr;
static NimBLECharacteristic *chState, *chCmd, *chEvt, *chOta, *chFrame;
static QueueHandle_t cmdQ;

static volatile bool isConn = false, isAuthed = false;
static volatile uint32_t connSince = 0;
static volatile uint16_t peerMtu = 23;

static volatile bool otaOn = false, otaErr = false;
static volatile uint32_t otaSz = 0, otaW = 0;
static String otaErrMsg;

class SrvCB : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, ble_gap_conn_desc* d) override {
    isConn = true;
    isAuthed = false;
    connSince = millis();
    peerMtu = s->getPeerMTU(d->conn_handle);
    // 251-byte radio packets (Data Length Extension) + 7.5–15 ms interval:
    // keeps the UI snappy and makes firmware updates ~10x faster
    s->setDataLen(d->conn_handle, 251);
    s->updateConnParams(d->conn_handle, 6, 12, 0, 400);
  }
  void onDisconnect(NimBLEServer* s) override {
    isConn = false;
    isAuthed = false;
    if (otaOn) {
      Update.abort();
      otaOn = false;
    }
  }
  void onMTUChange(uint16_t m, ble_gap_conn_desc* d) override { peerMtu = m; }
};

class CmdCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    NimBLEAttValue v = c->getValue();
    size_t n = v.length();
    if (n == 0 || n > 600) return;
    char* buf = (char*)malloc(n + 1);
    if (!buf) return;
    memcpy(buf, v.data(), n);
    buf[n] = 0;
    if (xQueueSend(cmdQ, &buf, 0) != pdTRUE) free(buf);
  }
};

class OtaCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    if (!otaOn || !isAuthed) return;
    NimBLEAttValue v = c->getValue();
    size_t n = v.length();
    if (otaW + n > otaSz) {
      otaErrMsg = "more data than announced";
    } else if (Update.write((uint8_t*)v.data(), n) == n) {
      otaW += n;
      return;
    } else {
      otaErrMsg = Update.errorString();
    }
    Update.abort();
    otaOn = false;
    otaErr = true;
  }
};

void begin(const char* name) {
  cmdQ = xQueueCreate(16, sizeof(char*));
  NimBLEDevice::init(name);
#ifdef DRL_TEST_RANDOM_ADDR
  // Test builds only: appear as a brand-new device so a PC's GATT cache can't interfere.
  ble_addr_t a;
  if (ble_hs_id_gen_rnd(0, &a) == 0 && ble_hs_id_set_rnd(a.val) == 0) NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_RANDOM);
#endif
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(517);

  srv = NimBLEDevice::createServer();
  srv->setCallbacks(new SrvCB());
  srv->advertiseOnDisconnect(true);

  NimBLEService* svc = srv->createService(DRL_SVC_UUID);
  chState = svc->createCharacteristic(DRL_STATE_UUID, NIMBLE_PROPERTY::READ);
  chCmd = svc->createCharacteristic(DRL_CMD_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  chEvt = svc->createCharacteristic(DRL_EVT_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  chOta = svc->createCharacteristic(DRL_OTA_UUID, NIMBLE_PROPERTY::WRITE);
  chFrame = svc->createCharacteristic(DRL_FRAME_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  chCmd->setCallbacks(new CmdCB());
  chOta->setCallbacks(new OtaCB());
  svc->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(DRL_SVC_UUID);
  adv->setScanResponse(true);  // device name goes in the scan response
  adv->start();
}

bool connected() { return isConn; }
bool authed() { return isAuthed; }
void setAuthed(bool a) { isAuthed = a; }
uint16_t mtu() { return peerMtu; }

void kick() {
  for (uint16_t h : srv->getPeerDevices()) srv->disconnect(h);
}

void loop(uint32_t now) {
  // Only one phone can be connected. Drop anyone who doesn't unlock within 45 s,
  // so a stray or stale connection can't lock the owner out.
  if (isConn && !isAuthed && now - connSince > 45000) {
    connSince = now;
    kick();
  }
}

float connIntervalMs() {
  if (!isConn || srv->getConnectedCount() == 0) return 0;
  return srv->getPeerInfo(0).getConnInterval() * 1.25f;
}

bool popCommand(String& out) {
  char* buf = nullptr;
  if (xQueueReceive(cmdQ, &buf, 0) != pdTRUE) return false;
  out = buf;
  free(buf);
  return true;
}

static volatile uint32_t lastEvtMs = 0;

void notifyEvent(const String& json) {
  // The value stays readable, so the UI can still fetch a reply if a notification is lost.
  chEvt->setValue((const uint8_t*)json.c_str(), json.length());
  if (isConn) chEvt->notify();
  lastEvtMs = millis();
}

void setState(const String& json) { chState->setValue((const uint8_t*)json.c_str(), json.length()); }

bool frameSubscribed() {
  // Give command replies priority: hold preview frames briefly after each reply.
  return isConn && chFrame->getSubscribedCount() > 0 && millis() - lastEvtMs > 250;
}

void sendFrame(const uint8_t* data, size_t len) {
  size_t maxLen = peerMtu > 3 ? peerMtu - 3 : 20;
  if (len > maxLen) len = maxLen;
  chFrame->setValue(data, len);
  chFrame->notify();
}

bool otaBegin(uint32_t size, String& err) {
  if (otaOn) Update.abort();
  otaOn = false;
  otaErr = false;
  if (size == 0) {
    err = "empty image";
    return false;
  }
  if (!Update.begin(size, U_FLASH)) {
    err = Update.errorString();
    return false;
  }
  otaSz = size;
  otaW = 0;
  otaOn = true;
  return true;
}

bool otaEnd(String& err) {
  if (!otaOn) {
    err = "no update in progress";
    return false;
  }
  otaOn = false;
  if (otaW != otaSz) {
    Update.abort();
    err = "incomplete: " + String(otaW) + "/" + String(otaSz);
    return false;
  }
  if (!Update.end(true)) {  // verifies the image before switching boot slot
    err = Update.errorString();
    return false;
  }
  return true;
}

void otaAbort() {
  if (otaOn) Update.abort();
  otaOn = false;
}

bool otaActive() { return otaOn; }
uint32_t otaWritten() { return otaW; }
uint32_t otaSize() { return otaSz; }

bool otaTakeError(String& err) {
  if (!otaErr) return false;
  otaErr = false;
  err = otaErrMsg;
  return true;
}

}  // namespace blelink
