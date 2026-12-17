// Rendering model
// ---------------
// Every effect draws into one shared "canvas" of CW cells that represents a
// position p along the DRL (0..1). Each physical LED is mapped to a position
// along its own U-shaped strip (bottom-left -> top -> bottom-right), and both
// strips sample the SAME canvas. That keeps the 35-LED outer and 30-LED inner
// strips synchronised and colour-matched no matter how many LEDs each has.
//
// Mirror mode folds the U at the top centre, so p = 0 at both bottom ends and
// p = 1 at the top: left and right sides become perfect mirror images.

#include "render.h"
#include <Adafruit_NeoPixel.h>
#include <math.h>
#include "settings.h"

namespace render {

struct C {
  uint8_t r, g, b;
};

static const int CW = 64;
static const int MAXPX = 2 * MAX_LEDS_PER_STRIP;
static C cv[CW];
static float cellState[CW];  // twinkle / fire memory
static float cellRand[CW];   // per-cell randoms for startup sparkle
static C px[MAXPX], pxPrev[MAXPX];

static Adafruit_NeoPixel* stripA = nullptr;
static Adafruit_NeoPixel* stripB = nullptr;
static bool chained = true;

enum Phase { PH_STARTUP, PH_RUN };
static Phase phase = PH_STARTUP;
static uint32_t phaseStart = 0, lastMs = 0;
static float ph = 0, fireAcc = 0;
static uint32_t fadeStart = 0;
static uint16_t fadeDur = 0;
static bool testOn = false;
static uint32_t testUntil = 0;
static bool otaOn = false;
static float otaProg = 0;

// ---------- helpers ----------
static inline C rgb(uint32_t c) { return {(uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c}; }
static inline float clamp01(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }
static inline C mix(C a, C b, float f) {
  if (f <= 0) return a;
  if (f >= 1) return b;
  return {(uint8_t)(a.r + ((int)b.r - a.r) * f), (uint8_t)(a.g + ((int)b.g - a.g) * f),
          (uint8_t)(a.b + ((int)b.b - a.b) * f)};
}
static inline C scale(C a, float f) {
  f = clamp01(f);
  return {(uint8_t)(a.r * f), (uint8_t)(a.g * f), (uint8_t)(a.b * f)};
}
static inline C addc(C a, C b) {
  return {(uint8_t)min(255, a.r + b.r), (uint8_t)min(255, a.g + b.g), (uint8_t)min(255, a.b + b.b)};
}
static inline float smooth(float e0, float e1, float x) {
  float t = clamp01((x - e0) / (e1 - e0));
  return t * t * (3 - 2 * t);
}
static inline float tri(float x) {
  x -= floorf(x);
  return x < 0.5f ? x * 2 : 2 - x * 2;
}
static inline float bump(float x, float c, float w) { return clamp01(1 - fabsf(x - c) / w); }
static C hsv(float h, float s, float v) {
  h -= floorf(h);
  int i = (int)(h * 6);
  float f = h * 6 - i, p = v * (1 - s), q = v * (1 - f * s), t = v * (1 - (1 - f) * s);
  float r, g, b;
  switch (i % 6) {
    case 0: r = v; g = t; b = p; break;
    case 1: r = q; g = v; b = p; break;
    case 2: r = p; g = v; b = t; break;
    case 3: r = p; g = q; b = v; break;
    case 4: r = t; g = p; b = v; break;
    default: r = v; g = p; b = q; break;
  }
  return {(uint8_t)(r * 255), (uint8_t)(g * 255), (uint8_t)(b * 255)};
}
static C heatColor(float t) {  // black -> red -> orange -> yellow -> white
  t = clamp01(t);
  if (t < 0.4f) return {(uint8_t)(t / 0.4f * 255), 0, 0};
  if (t < 0.8f) return {255, (uint8_t)((t - 0.4f) / 0.4f * 200), 0};
  return {255, (uint8_t)(200 + (t - 0.8f) / 0.2f * 55), (uint8_t)((t - 0.8f) / 0.2f * 180)};
}
static uint32_t rs = 0x9E3779B9;
static inline uint32_t xr() {
  rs ^= rs << 13;
  rs ^= rs >> 17;
  rs ^= rs << 5;
  return rs;
}
static inline float frand() { return (xr() & 0xFFFFFF) / 16777216.0f; }
static inline float xAt(int i) { return i / (float)(CW - 1); }
static int totalPx() { return cfg.nOuter + cfg.nInner; }

// ---------- running effects ----------
static void effect(uint8_t m, float dt) {
  const C c1 = rgb(cfg.c1), c2 = rgb(cfg.c2), c3 = rgb(cfg.c3);
  const float k = cfg.intensity / 255.0f;

  if (m == M_FIRE) {  // classic heat simulation, rising from the bottom
    fireAcc += dt * (15 + cfg.speed / 255.0f * 60);
    while (fireAcc >= 1) {
      fireAcc -= 1;
      float cool = 0.02f + (1 - k) * 0.08f;
      for (int i = 0; i < CW; i++) cellState[i] = max(0.0f, cellState[i] - frand() * cool);
      for (int i = CW - 1; i >= 2; i--) cellState[i] = (cellState[i - 1] + 2 * cellState[i - 2]) / 3;
      if (frand() < 0.35f + k * 0.6f) {
        int y = xr() % 6;
        cellState[y] = min(1.0f, cellState[y] + 0.55f + frand() * 0.45f);
      }
    }
    for (int i = 0; i < CW; i++) cv[i] = heatColor(cellState[i]);
    return;
  }
  if (m == M_TWINKLE) {
    float decay = expf(-dt * (1.5f + cfg.speed / 255.0f * 5));
    float chance = (0.2f + k * 3.0f) * dt;
    const C bg = scale(c2, 0.25f);
    for (int i = 0; i < CW; i++) {
      cellState[i] *= decay;
      if (frand() < chance) cellState[i] = 1;
      cv[i] = mix(bg, c1, cellState[i]);
    }
    return;
  }

  for (int i = 0; i < CW; i++) {
    const float x = xAt(i);
    C c;
    switch (m) {
      default:
      case M_SOLID: c = c1; break;
      case M_GRADIENT: c = mix(c1, c2, x); break;
      case M_BREATHE: {
        float v = 0.5f - 0.5f * cosf(ph * 2 * PI);
        c = scale(c1, 0.05f + 0.95f * v * v);
        break;
      }
      case M_COLORCYCLE: {  // hold each colour, then glide to the next
        const C cs[3] = {c1, c2, c3};
        float t = ph * 0.4f;
        int idx = ((int)floorf(t)) % 3;
        c = mix(cs[idx], cs[(idx + 1) % 3], smooth(0.55f, 1.0f, t - floorf(t)));
        break;
      }
      case M_HUECYCLE: c = hsv(ph * 0.08f, 1, 1); break;
      case M_RAINBOW: c = hsv(x * (0.25f + k * 1.75f) - ph * 0.5f, 1, 1); break;
      case M_WIPE: {
        float t = fmodf(ph * 0.5f, 2.0f);
        bool second = t >= 1;
        float f = (t - (second ? 1 : 0)) * 1.15f;
        float w = clamp01((f - x) / 0.12f);
        c = second ? mix(c1, c2, w) : mix(c2, c1, w);
        break;
      }
      case M_COMET: {
        float L = 0.12f + k * 0.6f;
        float head = fmodf(ph * 0.6f, 1.0f + L);
        float d = head - x;
        float v = (d >= 0 && d < L) ? powf(1 - d / L, 2) : 0;
        c = mix(scale(c2, 0.12f), c1, v);
        break;
      }
      case M_SCANNER: {
        float pos = tri(ph * 0.35f);
        float w = 0.05f + k * 0.3f;
        float v = clamp01(1 - fabsf(x - pos) / w);
        c = mix(scale(c2, 0.12f), c1, v * v);
        break;
      }
      case M_THEATER: {
        float period = 0.08f + (1 - k) * 0.2f;
        float f = x / period + ph * 1.5f;
        f -= floorf(f);
        c = f < 0.45f ? c1 : c2;
        break;
      }
      case M_WAVE: {
        float v = 0.5f + 0.5f * sinf(2 * PI * (x * (0.5f + k * 3) - ph));
        c = scale(c1, v * v);
        break;
      }
      case M_DUALWAVE: {
        float v = 0.5f + 0.5f * sinf(2 * PI * (x * (0.5f + k * 3) - ph));
        c = mix(c1, c2, v);
        break;
      }
    }
    cv[i] = c;
  }
}

// ---------- startup sequences ----------
static uint32_t startupDuration() {
  static const uint16_t base[S_COUNT] = {600, 2200, 2200, 3200, 3000, 3000, 2600, 2500, 2800, 2400};
  float f = 2.0f - 1.5f * (cfg.startupSpeed / 255.0f);  // 0.5x .. 2x
  return (uint32_t)(base[cfg.startup < S_COUNT ? cfg.startup : 0] * f);
}

static void startupFx(uint8_t id, float q) {
  const C s = rgb(cfg.sc), W = {255, 255, 255}, K = {0, 0, 0};
  for (int i = 0; i < CW; i++) {
    const float x = xAt(i);
    C c = K;
    switch (id) {
      case S_RISE:
      case S_DESCEND: {
        float xx = id == S_RISE ? x : 1 - x;
        float f = (1 - powf(1 - clamp01(q / 0.65f), 2)) * 1.15f;
        float lit = clamp01((f - xx) / 0.12f);
        float front = q < 0.65f ? bump(xx, f, 0.08f) : 0;
        c = mix(scale(s, lit), W, front * 0.8f);
        c = mix(c, W, bump(q, 0.73f, 0.07f) * 0.9f);  // flash when complete
        break;
      }
      case S_COMETFILL: {
        if (q < 0.55f) {
          float head = fmodf(q / 0.55f * 2, 1.0f) * 1.3f;
          float d = head - x;
          float v = (d >= 0 && d < 0.3f) ? powf(1 - d / 0.3f, 2) : 0;
          c = mix(scale(s, v), W, bump(d, 0, 0.04f));
        } else {
          float f = smooth(0.55f, 0.9f, q) * 1.12f;
          c = scale(s, clamp01((f - x) / 0.1f));
        }
        break;
      }
      case S_RAINBOWFILL: {
        float f = smooth(0, 0.55f, q) * 1.12f;
        C rb = scale(hsv(x * 0.9f + q * 0.8f, 1, 1), clamp01((f - x) / 0.1f));
        c = mix(rb, s, smooth(0.6f, 0.95f, q));
        break;
      }
      case S_SCANNER: {
        if (q < 0.6f) {
          float pos = tri(q / 0.6f * 1.5f);
          float v = clamp01(1 - fabsf(x - pos) / 0.14f);
          c = mix(scale(s, v * v), W, bump(x, pos, 0.03f));
        } else {
          float e = smooth(0.6f, 0.9f, q) * 1.12f;
          c = scale(s, clamp01((x - (1 - e)) / 0.1f));
        }
        break;
      }
      case S_HEARTBEAT: {
        float env = max(max(bump(q, 0.12f, 0.07f), 0.65f * bump(q, 0.24f, 0.07f)),
                        max(max(bump(q, 0.45f, 0.07f), 0.65f * bump(q, 0.57f, 0.07f)),
                            smooth(0.72f, 0.95f, q)));
        // the pulse travels from the top centre down to the ends
        float spread = 0.75f + 0.25f * x;
        c = scale(s, env * spread);
        break;
      }
      case S_SPARKLE: {
        float d = q * 1.25f - cellRand[i];
        c = mix(scale(s, clamp01(d / 0.12f)), W, bump(d, 0.03f, 0.05f));
        break;
      }
      case S_SEQUENTIAL: {
        const int steps = 7;
        int n = 0;
        if (q < 0.35f) n = (int)(q / 0.35f * steps) + 1;
        else if (q < 0.45f) n = 0;
        else if (q < 0.8f) n = (int)((q - 0.45f) / 0.35f * steps) + 1;
        else n = steps;
        c = x < n / (float)steps + 0.001f ? s : K;
        break;
      }
      case S_IGNITE:
      default:
        break;  // handled below (uniform flicker)
    }
    cv[i] = c;
  }
  if (id == S_IGNITE) {
    float level;
    if (q < 0.7f) level = frand() < (0.12f + q * 0.9f) ? 0.3f + 0.7f * frand() : 0.03f;
    else level = 0.6f + 0.4f * smooth(0.7f, 0.85f, q);
    C c = scale(s, level);
    if (q < 0.7f && level > 0.8f) c = addc(c, {0, 20, 60});  // cold-cathode blue tinge
    for (int i = 0; i < CW; i++) cv[i] = c;
  }
}

// ---------- mapping & output ----------
static C sample(float p) {
  float f = p * (CW - 1);
  int a = (int)f;
  if (a < 0) return cv[0];
  if (a >= CW - 1) return cv[CW - 1];
  return mix(cv[a], cv[a + 1], f - a);
}

// Logical pixel order: outer strip then inner strip, each from bottom-left to bottom-right.
static void mapToPixels(bool mirror, bool rev) {
  const int n[2] = {cfg.nOuter, cfg.nInner};
  int off = 0;
  for (int s = 0; s < 2; s++) {
    for (int i = 0; i < n[s]; i++) {
      float t = n[s] > 1 ? i / (float)(n[s] - 1) : 0.5f;
      float p = mirror ? 1 - fabsf(2 * t - 1) : t;
      if (rev) p = 1 - p;
      px[off + i] = sample(p);
    }
    off += n[s];
  }
}

static void testPattern() {
  // Outer = green, inner = blue. The FIRST logical LED (bottom-left) of each strip
  // is white and brightness ramps up towards bottom-right. If a strip shows the
  // white LED at bottom-right, flip its "reversed" setting. If the colours are
  // swapped, toggle "outer first".
  const int n[2] = {cfg.nOuter, cfg.nInner};
  const C base[2] = {{0, 255, 0}, {0, 0, 255}};
  int off = 0;
  for (int s = 0; s < 2; s++) {
    for (int i = 0; i < n[s]; i++)
      px[off + i] = i == 0 ? C{255, 255, 255} : scale(base[s], 0.08f + 0.92f * i / (float)max(1, n[s] - 1));
    off += n[s];
  }
}

static neoPixelType orderType(uint8_t co) {
  static const neoPixelType t[6] = {NEO_GRB, NEO_RGB, NEO_BRG, NEO_RBG, NEO_GBR, NEO_BGR};
  return t[co < 6 ? co : 0] + NEO_KHZ800;
}

void rebuild() {
  for (Adafruit_NeoPixel** s : {&stripA, &stripB}) {
    if (*s) {
      (*s)->clear();
      (*s)->show();
      delete *s;
      *s = nullptr;
    }
  }
  chained = cfg.pinOuter == cfg.pinInner;
  neoPixelType t = orderType(cfg.colorOrder);
  if (chained) {
    stripA = new Adafruit_NeoPixel(cfg.nOuter + cfg.nInner, cfg.pinOuter, t);
  } else {
    stripA = new Adafruit_NeoPixel(cfg.nOuter, cfg.pinOuter, t);
    stripB = new Adafruit_NeoPixel(cfg.nInner, cfg.pinInner, t);
  }
  stripA->begin();
  stripA->clear();
  stripA->show();
  if (stripB) {
    stripB->begin();
    stripB->clear();
    stripB->show();
  }
  memset(px, 0, sizeof(px));
  memset(pxPrev, 0, sizeof(pxPrev));
}

static void output() {
  const int total = totalPx();
  float b = cfg.bri / 255.0f;
  if (cfg.maxmA > 0) {  // ~20 mA per channel at full, ~1 mA idle per LED
    uint32_t sum = 0;
    for (int i = 0; i < total; i++) sum += px[i].r + px[i].g + px[i].b;
    float draw = sum / 255.0f * 20.0f * b;
    float budget = max(50.0f, (float)cfg.maxmA - total);
    if (draw > budget) b *= budget / draw;
  }
  const uint16_t bi = (uint16_t)(b * 256);
  const int n[2] = {cfg.nOuter, cfg.nInner};
  const bool rv[2] = {cfg.revOuter, cfg.revInner};
  int off = 0;
  for (int s = 0; s < 2; s++) {
    Adafruit_NeoPixel* strip = (chained || s == 0) ? stripA : stripB;
    int base = 0;
    if (chained) base = cfg.outerFirst ? (s == 0 ? 0 : cfg.nOuter) : (s == 1 ? 0 : cfg.nInner);
    for (int i = 0; i < n[s]; i++) {
      const C c = px[off + i];
      int phys = rv[s] ? n[s] - 1 - i : i;
      strip->setPixelColor(base + phys, (c.r * bi) >> 8, (c.g * bi) >> 8, (c.b * bi) >> 8);
    }
    off += n[s];
  }
  stripA->show();
  if (stripB) stripB->show();
}

static void snapshot(uint16_t dur) {
  memcpy(pxPrev, px, sizeof(C) * totalPx());
  fadeStart = millis();
  fadeDur = dur;
}

// ---------- public ----------
void startBoot(uint32_t now) {
  phase = PH_STARTUP;
  phaseStart = now;
  lastMs = now;
  rs ^= esp_random();
  for (int i = 0; i < CW; i++) cellRand[i] = frand();
}

void playStartup() {
  snapshot(250);
  startBoot(millis());
}

void modeChanged() {
  snapshot(500);
  memset(cellState, 0, sizeof(cellState));
}

void setTest(bool on) {
  testOn = on;
  testUntil = millis() + 30000;
}

void setOta(bool on, float progress) {
  otaOn = on;
  otaProg = progress;
}

void frame(uint32_t now) {
  float dt = (now - lastMs) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;
  lastMs = now;
  ph += dt * (0.05f + cfg.speed / 255.0f * 2.0f);
  if (ph > 10000) ph -= 10000;

  if (otaOn) {  // update progress bar rising up both sides
    const C a = {0, 170, 255};
    for (int i = 0; i < CW; i++) cv[i] = xAt(i) <= otaProg ? a : scale(a, 0.06f);
    mapToPixels(true, false);
  } else {
    if (phase == PH_STARTUP) {
      uint32_t D = startupDuration();
      float q = (now - phaseStart) / (float)D;
      if (cfg.startup == S_NONE || q >= 1.12f) {  // short hold, then fade into the DRL effect
        if (cfg.startup == S_NONE) memset(px, 0, sizeof(C) * totalPx());
        snapshot(cfg.startup == S_NONE ? 700 : 800);
        phase = PH_RUN;
      } else {
        startupFx(cfg.startup, min(q, 1.0f));
        mapToPixels(true, false);
      }
    }
    if (phase == PH_RUN) {
      effect(cfg.mode, dt);
      mapToPixels(cfg.mirror, cfg.reverseDir);
    }
  }

  if (fadeDur) {
    uint32_t e = now - fadeStart;
    if (e >= fadeDur) fadeDur = 0;
    else {
      float f = e / (float)fadeDur;
      for (int i = 0, n = totalPx(); i < n; i++) px[i] = mix(pxPrev[i], px[i], f);
    }
  }

  if (testOn) {
    if ((int32_t)(now - testUntil) > 0) testOn = false;
    else testPattern();
  }
  output();
}

const uint8_t* pixels() { return (const uint8_t*)px; }
size_t pixelBytes() { return totalPx() * sizeof(C); }

}  // namespace render
