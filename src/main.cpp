// DRL controller — ESP32-C3 Super Mini + WS2812B (outer 35 + inner 30 LEDs)
// Controlled from the web UI over Bluetooth LE; firmware updates over BLE too.

#include <Arduino.h>
#include <ArduinoJson.h>
#include "ble_link.h"
#include "render.h"
#include "settings.h"
#include "version.h"

static const int STATUS_LED = 8;  // on-board blue LED, active low
static const uint32_t FRAME_US = 10000;  // 100 fps LED refresh
static const uint32_t PREVIEW_MS = 90;   // ~11 fps live preview to the UI

static uint32_t nextFrameUs = 0, lastPreview = 0, rebootAt = 0;

static bool statusLedFree() { return cfg.pinOuter != STATUS_LED && cfg.pinInner != STATUS_LED; }

static void reply(const char* r, bool ok, const char* msg = nullptr) {
  JsonDocument d;
  d["r"] = r;
  d["ok"] = ok;
  if (msg) d["m"] = msg;
  String s;
  serializeJson(d, s);
  blelink::notifyEvent(s);
}

static void publishState() { blelink::setState(settings::toJson(blelink::authed())); }

static void handleOta(JsonDocument& d) {
  const char* op = d["ota"];
  String err;
  if (!strcmp(op, "begin")) {
    uint32_t size = d["size"] | 0;
    if (blelink::otaBegin(size, err)) {
      JsonDocument r;
      r["r"] = "ota";
      r["ok"] = true;
      r["state"] = "ready";
      r["chunk"] = max(20, min(512, (int)blelink::mtu() - 3));
      String s;
      serializeJson(r, s);
      blelink::notifyEvent(s);
      Serial.printf("[ota] begin %u bytes\n", size);
    } else {
      reply("ota", false, err.c_str());
    }
  } else if (!strcmp(op, "end")) {
    if (blelink::otaEnd(err)) {
      reply("ota", true, "done");
      Serial.println("[ota] success, rebooting");
      settings::save();
      rebootAt = millis() + 1200;
    } else {
      reply("ota", false, err.c_str());
      Serial.printf("[ota] failed: %s\n", err.c_str());
    }
    render::setOta(false, 0);
  } else if (!strcmp(op, "abort")) {
    blelink::otaAbort();
    render::setOta(false, 0);
    reply("ota", true, "aborted");
  }
}

static void handleCommand(const String& raw) {
  JsonDocument d;
  if (deserializeJson(d, raw)) {
    reply("err", false, "bad json");
    return;
  }

  if (d["auth"].is<const char*>()) {
    bool ok = strcmp(d["auth"].as<const char*>(), cfg.pin) == 0;
    blelink::setAuthed(ok);
    publishState();
    reply("auth", ok);
    return;
  }
  if (d["get"].is<int>()) {
    publishState();
    reply("state", true);
    return;
  }
  if (!blelink::authed()) {
    reply("auth", false, "PIN required");
    return;
  }

  if (d["ota"].is<const char*>()) {
    handleOta(d);
    return;
  }

  if (d["set"].is<JsonObject>()) {
    settings::ApplyResult r = settings::apply(d["set"].as<JsonObjectConst>());
    if (r.layout) render::rebuild();
    if (r.mode) render::modeChanged();
    publishState();
    if (r.name) reply("set", true, "name saved - restart to apply");
    else if (d["ack"] | false) reply("set", true);
    return;
  }

  const char* cmd = d["cmd"];
  if (!cmd) {
    reply("err", false, "unknown");
    return;
  }
  if (!strcmp(cmd, "play")) {
    render::playStartup();
    reply("play", true);
  } else if (!strcmp(cmd, "test")) {
    render::setTest(d["on"] | true);
    reply("test", true);
  } else if (!strcmp(cmd, "save")) {
    settings::save();
    reply("save", true);
  } else if (!strcmp(cmd, "reboot")) {
    settings::save();
    reply("reboot", true);
    rebootAt = millis() + 500;
  } else if (!strcmp(cmd, "factory")) {
    settings::factoryReset();
    reply("factory", true);
    rebootAt = millis() + 500;
  } else {
    reply("err", false, "unknown cmd");
  }
}

// USB serial settings: a line like {"set":{"ri":true}}. A cable means physical
// access to the controller, so this needs no PIN.
static void serialSet(const String& line) {
  JsonDocument d;
  if (deserializeJson(d, line) || !d["set"].is<JsonObject>()) {
    Serial.println("[drl] usage: {\"set\":{\"ri\":true}}");
    return;
  }
  settings::ApplyResult r = settings::apply(d["set"].as<JsonObjectConst>());
  if (r.layout) render::rebuild();
  if (r.mode) render::modeChanged();
  publishState();
  settings::save();
  Serial.printf("[drl] saved %s\n", settings::toJson(false).c_str());
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never block when no USB host is attached (on the bike)

  settings::load();
  render::rebuild();  // LEDs dark as early as possible
  if (statusLedFree()) {
    pinMode(STATUS_LED, OUTPUT);
    digitalWrite(STATUS_LED, HIGH);
  }

  blelink::begin(cfg.name);
  publishState();
  Serial.printf("\n[drl] firmware %s  outer=%u inner=%u pins=%u/%u  name=%s\n", FW_VERSION, cfg.nOuter,
                cfg.nInner, cfg.pinOuter, cfg.pinInner, cfg.name);

  render::startBoot(millis());
}

void loop() {
  uint32_t now = millis();

  String cmd;
  for (int i = 0; i < 8 && blelink::popCommand(cmd); i++) handleCommand(cmd);

  String err;
  if (blelink::otaTakeError(err)) {
    reply("ota", false, err.c_str());
    render::setOta(false, 0);
  }
  if (blelink::otaActive()) render::setOta(true, blelink::otaWritten() / (float)max<uint32_t>(1, blelink::otaSize()));

  uint32_t us = micros();
  if ((int32_t)(us - nextFrameUs) >= 0) {
    // fixed cadence; if we ever fall behind, resync instead of bursting
    nextFrameUs = (int32_t)(us - nextFrameUs) > (int32_t)FRAME_US ? us + FRAME_US : nextFrameUs + FRAME_US;
    render::frame(now);
  }

  if (!blelink::otaActive() && now - lastPreview >= PREVIEW_MS && blelink::frameSubscribed()) {
    lastPreview = now;
    blelink::sendFrame(render::pixels(), render::pixelBytes());
  }

  settings::loop(now);

  blelink::loop(now);

  // Serial: '?' = status line, 'k' = disconnect the phone/PC, 'c' = canvas dump,
  // a line starting with '{' = settings (see serialSet)
  static String serLine;
  while (Serial.available()) {
    int ch = Serial.read();
    if (serLine.length() || ch == '{') {
      if (ch == '\n' || ch == '\r') {
        serialSet(serLine);
        serLine = "";
      } else if (serLine.length() < 512) {
        serLine += (char)ch;
      }
      continue;
    }
    if (ch == 'c') render::dumpCanvas();
    if (ch == 'k') {
      blelink::kick();
      Serial.println("[drl] disconnected central");
    }
    if (ch == '?') {
      uint32_t ru, rmax;
      bool dma;
      render::stats(ru, rmax, dma);
      Serial.printf(
          "[drl] v%s up=%lus ble=%s itvl=%.1fms mtu=%u auth=%d mode=%u startup=%u bri=%u leds=%u+%u pin=%u/%u "
          "driver=%s frame=%luus max=%luus heap=%u\n",
          FW_VERSION, (unsigned long)(now / 1000), blelink::connected() ? "connected" : "advertising",
          blelink::connIntervalMs(), blelink::mtu(), blelink::authed(), cfg.mode, cfg.startup, cfg.bri, cfg.nOuter,
          cfg.nInner, cfg.pinOuter, cfg.pinInner, dma ? "spi-dma" : "rmt", (unsigned long)ru, (unsigned long)rmax,
          (unsigned)ESP.getFreeHeap());
    }
  }

  if (statusLedFree()) digitalWrite(STATUS_LED, blelink::connected() ? LOW : HIGH);

  if (rebootAt && (int32_t)(now - rebootAt) > 0) ESP.restart();

  delay(1);
}
