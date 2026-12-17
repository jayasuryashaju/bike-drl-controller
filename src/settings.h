#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>

#define MAX_LEDS_PER_STRIP 150

// Running (main) effects
enum Mode : uint8_t {
  M_SOLID, M_GRADIENT, M_BREATHE, M_COLORCYCLE, M_HUECYCLE, M_RAINBOW, M_WIPE,
  M_COMET, M_SCANNER, M_THEATER, M_TWINKLE, M_FIRE, M_WAVE, M_DUALWAVE,
  // v1.2 (append only: saved indices must keep their meaning)
  M_PULSE, M_METEOR, M_AURORA, M_PLASMA, M_HEARTBEAT, M_BOUNCE, M_GLITTER,
  M_CANDLE, M_STACKER, M_PALETTE,
  // v1.3: split effects - the left side (as seen from the front) uses colour 1,
  // the right side colour 2. They always render unmirrored.
  M_SPLIT, M_SPLITBREATHE, M_ALTFLASH, M_SPLITCOMET, M_SPLITWAVE, M_SWAP,
  M_COUNT
};

// Power-on sequences
enum Startup : uint8_t {
  S_NONE, S_RISE, S_DESCEND, S_COMETFILL, S_RAINBOWFILL, S_SCANNER,
  S_HEARTBEAT, S_SPARKLE, S_SEQUENTIAL, S_IGNITE,
  // v1.2 (append only)
  S_CHARGE, S_CONVERGE, S_DEEPBREATH, S_SWEEP, S_GLITCH, S_HYPERSPACE,
  S_STACK, S_LASER, S_SHOCKWAVE,
  S_COUNT
};

struct Settings {
  uint32_t magic;
  // look
  uint8_t mode, startup;
  uint8_t bri, speed, intensity, startupSpeed;
  uint32_t c1, c2, c3, sc;      // 0xRRGGBB; sc = startup colour
  bool mirror;                  // left/right symmetric around the top centre
  bool reverseDir;              // run effects the other way
  uint16_t maxmA;               // current budget for the LEDs (0 = no limit)
  // layout
  uint8_t nOuter, nInner;
  uint8_t pinOuter, pinInner;   // same pin = both strips chained on one wire
  bool outerFirst;              // when chained: outer strip is first on the wire
  bool revOuter, revInner;      // strip wired from bottom-right instead of bottom-left
  uint8_t colorOrder;           // 0 GRB, 1 RGB, 2 BRG, 3 RBG, 4 GBR, 5 BGR
  // device
  char name[21];
  char pin[9];                  // app PIN required before changes are accepted
  // ---- added in v1.1 (append only: older saved settings load with these = 0) ----
  uint8_t flags;                // FLAG_* bits; 0 = defaults
  // ---- added in v1.2.1 ----
  uint8_t layoutVer;            // wiring-default generation: 0 = before v1.2.1, 1 = v1.2.1, 2 = current
};

#define FLAG_NO_GAMMA 0x01      // turn off colour/gamma correction

extern Settings cfg;

namespace settings {
void load();
void save();
void factoryReset();
void markDirty();
void loop(uint32_t now);  // debounced save

struct ApplyResult {
  bool any = false, mode = false, layout = false, name = false, pin = false;
};
ApplyResult apply(JsonObjectConst in);
String toJson(bool authed);
bool validPin(int gpio);
}  // namespace settings
