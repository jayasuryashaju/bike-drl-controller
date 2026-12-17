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
#include "ws_spi.h"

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

// Strip A (chain, or outer strip) is driven by SPI+DMA: immune to BLE interrupts.
// Strip B only exists when the inner strip has its own pin; it uses RMT.
static WsSpi spiA;
static Adafruit_NeoPixel* npA = nullptr;  // fallback if SPI can't start
static Adafruit_NeoPixel* npB = nullptr;
static bool chained = true;

// output stage
static uint16_t gam16[256];
static int gamMode = -1;
static float briCur = -1;
static uint16_t lin[MAXPX * 3];
static uint8_t dith[MAXPX * 3];
static float cellsPerLed = 1;

enum Phase { PH_STARTUP, PH_RUN };
static Phase phase = PH_STARTUP;
static uint32_t phaseStart = 0, lastUs = 0;
static uint32_t statUs = 0, statMaxUs = 0;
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
static inline float sqr(float x) { return x * x; }
// sin(2*pi*x) from a 64-entry table with linear interpolation (the C3 has no FPU)
static float sinTab[65];
static float sin01(float x) {
  if (sinTab[16] == 0) for (int i = 0; i <= 64; i++) sinTab[i] = sinf(i * (2 * PI / 64));
  x -= floorf(x);
  float f = x * 64;
  int i = (int)f;
  return sinTab[i] + (sinTab[i + 1] - sinTab[i]) * (f - i);
}
static inline C mixi(C a, C b, int f) {  // integer blend, f = 0..256
  return {(uint8_t)(a.r + ((((int)b.r - a.r) * f) >> 8)), (uint8_t)(a.g + ((((int)b.g - a.g) * f) >> 8)),
          (uint8_t)(a.b + ((((int)b.b - a.b) * f) >> 8))};
}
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
    // a spark covers about one LED's worth of canvas so it shows at full strength
    int span = max(1, (int)(cellsPerLed + 0.5f));
    float chance = (0.2f + k * 3.0f) * dt / span;
    const C bg = scale(c2, 0.25f);
    for (int i = 0; i < CW; i++) cellState[i] *= decay;
    for (int i = 0; i < CW; i++)
      if (frand() < chance)
        for (int j = i; j < min(CW, i + span); j++) cellState[j] = 1;
    for (int i = 0; i < CW; i++) cv[i] = mix(bg, c1, cellState[i]);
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
        float v = 0.5f - 0.5f * sin01(ph + 0.25f);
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
        float v = (d >= 0 && d < L) ? sqr(1 - d / L) : 0;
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
        float v = 0.5f + 0.5f * sin01(x * (0.5f + k * 3) - ph);
        c = scale(c1, v * v);
        break;
      }
      case M_DUALWAVE: {
        float v = 0.5f + 0.5f * sin01(x * (0.5f + k * 3) - ph);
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
        float f = (1 - sqr(1 - clamp01(q / 0.65f))) * 1.15f;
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
          float v = (d >= 0 && d < 0.3f) ? sqr(1 - d / 0.3f) : 0;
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
    // flicker steps at ~30 Hz regardless of frame rate, like a real tube striking
    static uint32_t nextStep = 0;
    static float held = 0.03f;
    uint32_t ms = millis();
    if ((int32_t)(ms - nextStep) >= 0) {
      nextStep = ms + 33;
      held = frand() < (0.12f + q * 0.9f) ? 0.3f + 0.7f * frand() : 0.03f;
    }
    float level = q < 0.7f ? held : 0.6f + 0.4f * smooth(0.7f, 0.85f, q);
    C c = scale(s, level);
    if (q < 0.7f && level > 0.8f) c = addc(c, {0, 20, 60});  // cold-cathode blue tinge
    for (int i = 0; i < CW; i++) cv[i] = c;
  }
}

// ---------- mapping & output ----------
// Logical pixel order: outer strip then inner strip, each from bottom-left to bottom-right.
// Each LED averages the canvas over the stretch it covers (4-tap box filter), so
// fine detail glides smoothly between LEDs instead of shimmering or aliasing.
// The 4 tap positions per LED only depend on the layout, so they are computed once
// (fixed point, canvas cells * 256) and sampling each frame is pure integer maths.
static uint16_t taps[MAXPX][4];
static uint32_t tapKey = 0xFFFFFFFF;

static void buildTaps(bool mirror, bool rev) {
  uint32_t key = (mirror ? 1 : 0) | (rev ? 2 : 0) | (cfg.nOuter << 2) | (cfg.nInner << 10);
  if (key == tapKey) return;
  tapKey = key;
  const int n[2] = {cfg.nOuter, cfg.nInner};
  int off = 0;
  for (int s = 0; s < 2; s++) {
    const float w = n[s] > 1 ? (mirror ? 2.0f : 1.0f) / (n[s] - 1) : 0;
    if (s == 0) cellsPerLed = w * (CW - 1);
    for (int i = 0; i < n[s]; i++) {
      float t = n[s] > 1 ? i / (float)(n[s] - 1) : 0.5f;
      float p = mirror ? 1 - fabsf(2 * t - 1) : t;
      if (rev) p = 1 - p;
      for (int k = 0; k < 4; k++)
        taps[off + i][k] = (uint16_t)(clamp01(p + w * ((k + 0.5f) * 0.25f - 0.5f)) * (CW - 1) * 256 + 0.5f);
    }
    off += n[s];
  }
}

static void mapToPixels(bool mirror, bool rev) {
  buildTaps(mirror, rev);
  for (int i = 0, n = totalPx(); i < n; i++) {
    uint16_t r = 0, g = 0, b = 0;
    for (int k = 0; k < 4; k++) {
      uint16_t pos = taps[i][k];
      int a = pos >> 8;
      C c = a >= CW - 1 ? cv[CW - 1] : mixi(cv[a], cv[a + 1], pos & 255);
      r += c.r;
      g += c.g;
      b += c.b;
    }
    px[i] = {(uint8_t)((r + 2) >> 2), (uint8_t)((g + 2) >> 2), (uint8_t)((b + 2) >> 2)};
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

static void showAll() {
  if (spiA.ok()) spiA.show();
  else if (npA) npA->show();
  if (npB) npB->show();
}

void rebuild() {
  // blank whatever is attached now, then release the old drivers
  if (spiA.ok()) {
    spiA.clear();
    spiA.show();
  }
  for (Adafruit_NeoPixel** s : {&npA, &npB}) {
    if (*s) {
      (*s)->clear();
      (*s)->show();
      delete *s;
      *s = nullptr;
    }
  }
  spiA.end();

  chained = cfg.pinOuter == cfg.pinInner;
  const int nA = chained ? cfg.nOuter + cfg.nInner : cfg.nOuter;
  if (!spiA.begin(cfg.pinOuter, nA, cfg.colorOrder)) {
    log_e("SPI LED driver failed, falling back to RMT");
    npA = new Adafruit_NeoPixel(nA, cfg.pinOuter, orderType(cfg.colorOrder));
    npA->begin();
    npA->clear();
  }
  if (!chained) {
    npB = new Adafruit_NeoPixel(cfg.nInner, cfg.pinInner, orderType(cfg.colorOrder));
    npB->begin();
    npB->clear();
  }
  showAll();
  memset(px, 0, sizeof(px));
  memset(pxPrev, 0, sizeof(pxPrev));
  memset(dith, 0, sizeof(dith));
}

static inline void putPixel(int strip, int i, uint8_t r, uint8_t g, uint8_t b) {
  if (strip == 0) {
    if (spiA.ok()) spiA.set(i, r, g, b);
    else if (npA) npA->setPixelColor(i, r, g, b);
  } else if (npB) {
    npB->setPixelColor(i, r, g, b);
  }
}

// Output stage: gamma correction (16-bit) -> eased brightness -> current limit ->
// temporal dithering back to 8 bits, so slow fades stay smooth even when dim.
static void output(float dt) {
  const int gOn = (cfg.flags & FLAG_NO_GAMMA) ? 0 : 1;
  if (gOn != gamMode) {
    for (int i = 0; i < 256; i++) gam16[i] = gOn ? (uint16_t)(powf(i / 255.0f, 2.2f) * 65535.0f + 0.5f) : i * 257;
    gamMode = gOn;
  }
  const float target = cfg.bri / 255.0f;
  if (briCur < 0) briCur = target;
  briCur += (target - briCur) * min(1.0f, dt * 14.0f);  // ~70 ms ease on slider moves

  const int total = totalPx(), nch = total * 3;
  const uint32_t b16 = (uint32_t)(briCur * 65536.0f);
  const uint8_t* src = (const uint8_t*)px;
  uint32_t sum = 0;
  for (int k = 0; k < nch; k++) {
    uint32_t v = ((uint32_t)gam16[src[k]] * b16) >> 16;
    lin[k] = (uint16_t)min<uint32_t>(v, 65535);
    sum += lin[k];
  }
  if (cfg.maxmA > 0) {  // ~20 mA per channel at full, ~1 mA idle per LED
    float draw = sum / 65535.0f * 20.0f;
    float budget = max(50.0f, (float)cfg.maxmA - total);
    if (draw > budget) {
      uint32_t s16 = (uint32_t)(budget / draw * 65536.0f);
      for (int k = 0; k < nch; k++) lin[k] = (uint16_t)(((uint32_t)lin[k] * s16) >> 16);
    }
  }
  uint8_t out[MAXPX * 3];
  for (int k = 0; k < nch; k++) {
    uint32_t v = lin[k];
    if (v < 256) {  // below one step: plain rounding, no dither (avoids visible shimmer)
      out[k] = v >= 128;
      dith[k] = 0;
    } else {
      v += dith[k];
      out[k] = v > 65535 ? 255 : (uint8_t)(v >> 8);
      dith[k] = v > 65535 ? 0 : (uint8_t)v;
    }
  }

  const int n[2] = {cfg.nOuter, cfg.nInner};
  const bool rv[2] = {cfg.revOuter, cfg.revInner};
  int off = 0;
  for (int s = 0; s < 2; s++) {
    int base = 0, strip = (chained || s == 0) ? 0 : 1;
    if (chained) base = cfg.outerFirst ? (s == 0 ? 0 : cfg.nOuter) : (s == 1 ? 0 : cfg.nInner);
    for (int i = 0; i < n[s]; i++) {
      const uint8_t* o = out + (off + i) * 3;
      putPixel(strip, base + (rv[s] ? n[s] - 1 - i : i), o[0], o[1], o[2]);
    }
    off += n[s];
  }
  showAll();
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
  lastUs = micros();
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
  const uint32_t t0 = micros();
  float dt = (t0 - lastUs) / 1e6f;  // microsecond timing -> even motion
  if (dt > 0.1f) dt = 0.1f;
  lastUs = t0;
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
      int f = (int)(smooth(0, 1, e / (float)fadeDur) * 256);  // eased crossfade
      for (int i = 0, n = totalPx(); i < n; i++) px[i] = mixi(pxPrev[i], px[i], f);
    }
  }

  if (testOn) {
    if ((int32_t)(now - testUntil) > 0) testOn = false;
    else testPattern();
  }
  output(dt);

  statUs = micros() - t0;
  if (statUs > statMaxUs) statMaxUs = statUs;
}

void stats(uint32_t& lastUsOut, uint32_t& maxUsOut, bool& dma) {
  lastUsOut = statUs;
  maxUsOut = statMaxUs;
  dma = spiA.ok();
  statMaxUs = 0;
}

const uint8_t* pixels() { return (const uint8_t*)px; }
size_t pixelBytes() { return totalPx() * sizeof(C); }

}  // namespace render
