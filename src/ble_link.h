#pragma once
#include <Arduino.h>

// BLE GATT service used by the web UI (Web Bluetooth).
//   STATE  (read)            full settings as JSON
//   CMD    (write)           JSON commands from the UI
//   EVT    (notify)          short JSON replies / events
//   OTA    (write)           raw firmware chunks during an update
//   FRAME  (notify)          live LED colours for the UI preview
#define DRL_SVC_UUID   "6e0f0001-3c1b-4d2a-9b8e-2f5d1a7c4b00"
#define DRL_STATE_UUID "6e0f0002-3c1b-4d2a-9b8e-2f5d1a7c4b00"
#define DRL_CMD_UUID   "6e0f0003-3c1b-4d2a-9b8e-2f5d1a7c4b00"
#define DRL_EVT_UUID   "6e0f0004-3c1b-4d2a-9b8e-2f5d1a7c4b00"
#define DRL_OTA_UUID   "6e0f0005-3c1b-4d2a-9b8e-2f5d1a7c4b00"
#define DRL_FRAME_UUID "6e0f0006-3c1b-4d2a-9b8e-2f5d1a7c4b00"

namespace blelink {
void begin(const char* name);
bool connected();
bool authed();
void setAuthed(bool a);
uint16_t mtu();
float connIntervalMs();
void kick();               // disconnect the current central
void loop(uint32_t now);   // housekeeping (idle-unauthenticated timeout)

bool popCommand(String& out);
void notifyEvent(const String& json);
void setState(const String& json);
bool frameSubscribed();
void sendFrame(const uint8_t* data, size_t len);

// OTA
bool otaBegin(uint32_t size, String& err);
bool otaEnd(String& err);
void otaAbort();
bool otaActive();
uint32_t otaWritten();
uint32_t otaSize();
bool otaTakeError(String& err);  // error raised while receiving chunks
}  // namespace blelink
