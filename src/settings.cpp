#include "settings.h"
#include <Preferences.h>
#include "version.h"

Settings cfg;

namespace settings {

// A blob is valid when its magic == MAGIC_BASE ^ its own length. New fields are only
// ever appended, so a shorter blob from older firmware loads on top of the defaults.
static const uint32_t MAGIC_BASE = 0xD21E0001u;
static const uint32_t MAGIC = MAGIC_BASE ^ (uint32_t)sizeof(Settings);
static bool dirty = false;
static uint32_t dirtyAt = 0;

static void defaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = MAGIC;
  cfg.mode = M_SOLID;
  cfg.startup = S_RISE;
  cfg.bri = 200;
  cfg.speed = 110;
  cfg.intensity = 128;
  cfg.startupSpeed = 128;
  cfg.c1 = 0xFFFFFF;   // DRL white
  cfg.c2 = 0x00A0FF;   // ice blue
  cfg.c3 = 0xFF2A00;   // ember red
  cfg.sc = 0xFFFFFF;
  cfg.mirror = true;
  cfg.reverseDir = false;
  cfg.maxmA = 2500;
  cfg.nOuter = 35;
  cfg.nInner = 30;
  cfg.pinOuter = 4;
  cfg.pinInner = 4;    // chained on the same data wire
  // One continuous strip. Seen from the front of the bike, the outer part runs
  // bottom-right -> bottom-left, then the inner part continues from
  // bottom-left back to bottom-right. (The app draws the front view.)
  cfg.outerFirst = true;
  cfg.revOuter = true;
  cfg.revInner = false;
  cfg.layoutVer = 2;
  cfg.colorOrder = 0;  // GRB = WS2812B
  strlcpy(cfg.name, "DRL-Headlight", sizeof(cfg.name));
  strlcpy(cfg.pin, "1234", sizeof(cfg.pin));
}

bool validPin(int g) {
  // ESP32-C3 Super Mini: avoid flash (11-17), USB (18/19) and BOOT strap (9)
  return (g >= 0 && g <= 8) || g == 10 || g == 20 || g == 21;
}

void load() {
  Preferences p;
  p.begin("drl", true);
  defaults();
  size_t n = p.getBytesLength("cfg");
  if (n >= sizeof(uint32_t) && n <= sizeof(Settings)) {
    Settings tmp = cfg;  // defaults underneath any fields the old blob lacks
    p.getBytes("cfg", &tmp, n);
    if (tmp.magic == (MAGIC_BASE ^ (uint32_t)n)) {
      cfg = tmp;
      cfg.magic = MAGIC;
    }
  }
  p.end();
  cfg.name[sizeof(cfg.name) - 1] = 0;
  cfg.pin[sizeof(cfg.pin) - 1] = 0;

  // Older firmware defaulted to both strips starting bottom-left (v1.2.0 and
  // earlier) or to the left-to-right continuous order (v1.2.1). Settings still
  // holding one of those defaults move to the real wiring; anything the user
  // chose by hand is left alone.
  const bool fresh = n <= offsetof(Settings, layoutVer) || cfg.layoutVer == 0;
  if (n > 0 && (fresh || cfg.layoutVer == 1)) {
    const bool oldDefault = fresh ? (!cfg.revOuter && !cfg.revInner) : (!cfg.revOuter && cfg.revInner);
    if (cfg.pinOuter == cfg.pinInner && cfg.outerFirst && oldDefault) {
      cfg.revOuter = true;
      cfg.revInner = false;
    }
    cfg.layoutVer = 2;
    save();
  }
}

void save() {
  Preferences p;
  p.begin("drl", false);
  p.putBytes("cfg", &cfg, sizeof(cfg));
  p.end();
  dirty = false;
}

void factoryReset() {
  defaults();
  save();
}

void markDirty() {
  dirty = true;
  dirtyAt = millis();
}

void loop(uint32_t now) {
  // Wait for 2 s of quiet so slider drags don't wear the flash
  if (dirty && now - dirtyAt > 2000) save();
}

static uint32_t parseColor(JsonVariantConst v, uint32_t fallback) {
  if (v.is<uint32_t>()) return v.as<uint32_t>() & 0xFFFFFF;
  const char* s = v.as<const char*>();
  if (!s) return fallback;
  if (*s == '#') s++;
  return strtoul(s, nullptr, 16) & 0xFFFFFF;
}

static void colorHex(char* out, uint32_t c) { snprintf(out, 8, "#%06lx", (unsigned long)c); }

template <typename T>
static bool setNum(JsonObjectConst in, const char* key, T& field, long lo, long hi) {
  if (!in[key].is<long>() && !in[key].is<bool>()) return false;
  long v = in[key].as<long>();
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  if ((long)field == v) return false;
  field = (T)v;
  return true;
}

static bool setBool(JsonObjectConst in, const char* key, bool& field) {
  if (in[key].isNull()) return false;
  bool v = in[key].as<bool>() || in[key].as<int>() != 0;
  if (field == v) return false;
  field = v;
  return true;
}

static bool setColor(JsonObjectConst in, const char* key, uint32_t& field) {
  if (in[key].isNull()) return false;
  uint32_t v = parseColor(in[key], field);
  if (v == field) return false;
  field = v;
  return true;
}

ApplyResult apply(JsonObjectConst in) {
  ApplyResult r;
  r.mode |= setNum(in, "mode", cfg.mode, 0, M_COUNT - 1);
  r.any |= setNum(in, "startup", cfg.startup, 0, S_COUNT - 1);
  r.any |= setNum(in, "bri", cfg.bri, 0, 255);
  r.any |= setNum(in, "speed", cfg.speed, 1, 255);
  r.any |= setNum(in, "int", cfg.intensity, 1, 255);
  r.any |= setNum(in, "ss", cfg.startupSpeed, 1, 255);
  r.any |= setColor(in, "c1", cfg.c1);
  r.any |= setColor(in, "c2", cfg.c2);
  r.any |= setColor(in, "c3", cfg.c3);
  r.any |= setColor(in, "sc", cfg.sc);
  r.any |= setBool(in, "mirror", cfg.mirror);
  r.any |= setBool(in, "rev", cfg.reverseDir);
  r.any |= setNum(in, "maxmA", cfg.maxmA, 0, 10000);
  if (!in["gc"].isNull()) {
    bool gc = in["gc"].as<bool>() || in["gc"].as<int>() != 0;
    uint8_t f = gc ? (cfg.flags & ~FLAG_NO_GAMMA) : (cfg.flags | FLAG_NO_GAMMA);
    if (f != cfg.flags) {
      cfg.flags = f;
      r.any = true;
    }
  }

  r.layout |= setNum(in, "no", cfg.nOuter, 1, MAX_LEDS_PER_STRIP);
  r.layout |= setNum(in, "ni", cfg.nInner, 1, MAX_LEDS_PER_STRIP);
  if (in["po"].is<int>() && validPin(in["po"].as<int>())) r.layout |= setNum(in, "po", cfg.pinOuter, 0, 21);
  if (in["pi"].is<int>() && validPin(in["pi"].as<int>())) r.layout |= setNum(in, "pi", cfg.pinInner, 0, 21);
  r.layout |= setBool(in, "of", cfg.outerFirst);
  r.layout |= setBool(in, "ro", cfg.revOuter);
  r.layout |= setBool(in, "ri", cfg.revInner);
  r.layout |= setNum(in, "co", cfg.colorOrder, 0, 5);

  const char* nm = in["name"];
  if (nm && *nm && strcmp(nm, cfg.name) != 0) {
    strlcpy(cfg.name, nm, sizeof(cfg.name));
    r.name = true;
  }
  const char* pc = in["newpin"];
  if (pc && strlen(pc) >= 4 && strlen(pc) < sizeof(cfg.pin)) {
    strlcpy(cfg.pin, pc, sizeof(cfg.pin));
    r.pin = true;
  }
  r.any |= r.mode | r.layout | r.name | r.pin;
  if (r.any) markDirty();
  return r;
}

String toJson(bool authed) {
  JsonDocument d;
  char hex[8];
  d["v"] = FW_VERSION;
  d["auth"] = authed;
  d["mode"] = cfg.mode;
  d["startup"] = cfg.startup;
  d["bri"] = cfg.bri;
  d["speed"] = cfg.speed;
  d["int"] = cfg.intensity;
  d["ss"] = cfg.startupSpeed;
  colorHex(hex, cfg.c1); d["c1"] = hex;
  colorHex(hex, cfg.c2); d["c2"] = hex;
  colorHex(hex, cfg.c3); d["c3"] = hex;
  colorHex(hex, cfg.sc); d["sc"] = hex;
  d["mirror"] = cfg.mirror;
  d["rev"] = cfg.reverseDir;
  d["maxmA"] = cfg.maxmA;
  d["gc"] = !(cfg.flags & FLAG_NO_GAMMA);
  d["no"] = cfg.nOuter;
  d["ni"] = cfg.nInner;
  d["po"] = cfg.pinOuter;
  d["pi"] = cfg.pinInner;
  d["of"] = cfg.outerFirst;
  d["ro"] = cfg.revOuter;
  d["ri"] = cfg.revInner;
  d["co"] = cfg.colorOrder;
  d["name"] = cfg.name;
  d["nm"] = (int)M_COUNT;
  d["ns"] = (int)S_COUNT;
  String s;
  serializeJson(d, s);
  return s;
}

}  // namespace settings
