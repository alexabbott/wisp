// kaleido.h - portable kaleidoscope / mandala renderer
//
// Plain C++ with no Arduino or ESP-IDF dependencies, so the exact same code runs
// on the ESP32-S3 and in the desktop preview tool (tools/preview.cpp).
//
// How it renders fast:
//   * The image has N-fold mirror symmetry with N even, which means it is also
//     mirror-symmetric about the X and Y axes. Only one 240x240 quadrant is
//     rendered; the display driver mirrors it to the full 480x480 screen while
//     scanning out.
//   * Each pixel's polar coordinates (radius, angle) are precomputed once.
//   * The field is a sum of domain-warped sine layers, each of the form
//     sin(RadialTable[r] + AngularTable[u] + warp). Both tables are rebuilt every
//     frame (~1.5k entries), so the per-pixel work is just a few table lookups,
//     adds and multiplies. No trig per pixel.
//   * A 1024-entry RGB565 palette LUT turns the field into bands of colour with
//     dark "ink" outlines, as in the reference video.
#pragma once
// Arduino builds with -Os; the renderer is the hot path, so optimise it for speed.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize("O2")
#endif
#include <stdint.h>
#include <string.h>
#include <math.h>

// On the ESP32 the hot pixel loop lives in IRAM so it never waits on the flash
// cache (which it shares with the PSRAM geometry reads).
#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define KALEIDO_HOT __attribute__((noinline)) IRAM_ATTR
#else
#define KALEIDO_HOT
#endif

namespace kaleido {

static constexpr int   QW      = 240;          // quadrant width/height (screen is 480x480)
static constexpr int   RSUB    = 4;            // radius sub-pixel resolution (1/4 px)
static constexpr int   NR      = QW * RSUB + 2;
static constexpr int   NU      = 512;          // angular samples across half a wedge
static constexpr int   LUTN    = 1024;         // palette LUT size (one band cycle)
static constexpr int   SINN    = 4096;         // sine table size
static constexpr int   NLAYER  = 4;
static constexpr float kTwoPi  = 6.28318530718f;

struct RGB { uint8_t r, g, b; };

struct Palette {
  RGB bg;       // background (wide band)
  RGB rim;      // thin halo next to outlines
  RGB ink;      // outline colour
  RGB fill;     // main blob fill
  RGB accent;   // inner accent
};

// Palettes sampled from the reference video.
static const Palette PALETTES[] = {
  // bg                rim                 ink               fill                accent
  {{250,250,255}, {110,215,245}, { 45, 10, 70}, {225, 70,200}, {160, 40,170}},  // magenta / cyan
  {{250,252,215}, {255,255,255}, { 15, 25,  5}, {170,215, 40}, {250,240,120}},  // lime / yellow
  {{250,252,255}, {130,200,250}, { 10, 25, 90}, { 35, 95,225}, {150,230,255}},  // royal blue
  {{240,255,248}, { 90,230,200}, {  5, 40, 20}, { 30,170, 70}, {200,255,120}},  // green / teal
  {{255,250,240}, {255,200, 80}, { 90, 10, 30}, {235, 50,110}, {215,180, 40}},  // hot pink / mustard
  {{252,250,255}, {245,160,230}, { 20,  5, 40}, {115, 50,200}, { 70,200,240}},  // violet / pink
  {{255,252,245}, {130,200,240}, { 45, 25, 10}, {200,130, 60}, {245,215,150}},  // tan / sky
  {{248,255,255}, {255,255,255}, {  0, 30, 60}, { 20,180,200}, {255,120, 60}},  // teal / orange
};
static constexpr int NPAL = sizeof(PALETTES) / sizeof(PALETTES[0]);

// Even fold counts only (needed for the quadrant mirroring trick).
static const uint8_t FOLDS[] = {8, 6, 10, 12, 8, 6, 10, 12};
static constexpr int NFOLDS = sizeof(FOLDS) / sizeof(FOLDS[0]);

static inline uint16_t rgb565(float r, float g, float b) {
  int R = (int)(r + 0.5f), G = (int)(g + 0.5f), B = (int)(b + 0.5f);
  if (R < 0) R = 0; if (R > 255) R = 255;
  if (G < 0) G = 0; if (G > 255) G = 255;
  if (B < 0) B = 0; if (B > 255) B = 255;
  return (uint16_t)(((R & 0xF8) << 8) | ((G & 0xFC) << 3) | (B >> 3));
}

static inline float smooth01(float x) {
  if (x <= 0.f) return 0.f;
  if (x >= 1.f) return 1.f;
  return x * x * (3.f - 2.f * x);
}

class Renderer {
 public:
  // ---- configuration (can be tweaked at runtime) ----
  float sceneSeconds   = 7.0f;   // time between fold-count changes
  float paletteSeconds = 5.0f;   // time between palette changes
  float fadeSeconds    = 0.9f;   // palette cross-fade / ring-wipe duration
  float speed          = 1.0f;   // global animation speed multiplier

  // Allocates and fills the per-pixel polar coordinate table.
  // `alloc` lets the caller choose the memory (internal SRAM vs PSRAM).
  bool begin(void* (*alloc)(size_t bytes)) {
    for (int i = 0; i < SINN; i++)
      sinT_[i] = (int16_t)lrintf(4096.f * sinf(kTwoPi * i / SINN));

    // radial curves, only read by prepareShape() (sequentially), so any memory will do
    float* pt = (float*)alloc(4 * NR * sizeof(float));
    if (!pt) return false;
    P05_ = pt; P08_ = pt + NR; P11_ = pt + 2 * NR; RW_ = pt + 3 * NR;

    int total = 0;
    for (int y = 0; y < QW; y++) {
      float dy = y + 0.5f;
      int len = 0;
      for (int x = 0; x < QW; x++) {
        float dx = x + 0.5f;
        if (dx * dx + dy * dy < (float)(QW * QW)) len = x + 1;
      }
      rowOff_[y] = total;
      rowLen_[y] = (uint8_t)len;
      total += len;
    }
    for (int i = 0; i < NR; i++) {
      float rn = (float)i / (QW * RSUB);
      if (rn > 1.f) rn = 1.f;
      P05_[i] = powf(rn, 0.5f);
      P08_[i] = powf(rn, 0.8f);
      P11_[i] = powf(rn, 1.1f);
      // angular envelope: keeps the centre clean (rings / small star) like a real mandala
      float env = rn * 2.2f;
      RE_[i][4] = (uint16_t)((env > 1.f ? 1.f : env) * 4096.f);
      // rotation weight: centre follows rotInner_, outer rings follow rotOuter_
      RW_[i] = smooth01((rn - 0.12f) / 0.78f);
      RE_[i][5] = 0;
    }

    geo_ = (uint32_t*)alloc(total * sizeof(uint32_t));
    if (!geo_) return false;
    geoBytes_ = total * sizeof(uint32_t);
    for (int y = 0; y < QW; y++) {
      float dy = y + 0.5f;
      for (int x = 0; x < rowLen_[y]; x++) {
        float dx = x + 0.5f;
        float r  = sqrtf(dx * dx + dy * dy);
        int   ri = (int)lrintf(r * RSUB);
        if (ri > NR - 1) ri = NR - 1;
        float th = atan2f(dy, dx);                      // 0..pi/2
        int   t16 = (int)lrintf(th * (65536.f / kTwoPi)); // 0..16384
        geo_[rowOff_[y] + x] = (uint32_t)ri | ((uint32_t)t16 << 16);
      }
    }
    return true;
  }

  size_t geometryBytes() const { return geoBytes_; }

  // Ring rotation (radians, positive = counter-clockwise in the rendered
  // quadrant's angle). `inner` applies at the centre, `outer` at the rim, with a
  // smooth blend in between, so a difference twists the pattern into a swirl.
  // Applied by the next prepareShape().
  void setRotation(float inner, float outer) { rotInner_ = inner; rotOuter_ = outer; }

  // Builds all per-frame tables for animation time t (seconds).
  // Time is double so motion stays perfectly smooth even after days of uptime.
  // prepareFrame() = prepareShape() + preparePalette(); the two halves touch
  // separate tables, so they may run concurrently on different cores.
  void prepareFrame(double tSeconds) { prepareFrame(tSeconds, tSeconds); }
  // Separate clocks for shape and colour (used by the touch interaction).
  void prepareFrame(double tShape, double tPalette) {
    prepareShape(tShape);
    preparePalette(tPalette);
  }
  void preparePalette(double tSeconds) { buildPalette(tSeconds * speed); }

  void prepareShape(double tSeconds) {
    const double t  = tSeconds * speed;
    const double tp = t * 2.0;  // parameter morph clock (shape evolution rate)
    // smooth oscillator: sin(tp*rate + phase), argument wrapped in double precision
    auto osc = [tp](double rate, double phase) {
      return sinf((float)fmod(tp * rate + phase, (double)kTwoPi));
    };

    // ---- fold count and ring-wipe transition ----
    long  scene = (long)floor(t / sceneSeconds);
    float st    = (float)(t - (double)scene * sceneSeconds);
    foldNew_ = FOLDS[((scene % NFOLDS) + NFOLDS) % NFOLDS];
    foldOld_ = FOLDS[(((scene - 1) % NFOLDS) + NFOLDS) % NFOLDS];
    float wp = smooth01(st / fadeSeconds);
    wipeRi_   = (wp >= 1.f) ? (NR + 64) : (int)(wp * (NR + 48));  // new fold inside this radius
    wipeBand_ = (wp >= 1.f) ? 0 : 7 * RSUB / 2;                    // dark ring half width (r units)

    // ---- radial warp: r' = r^gamma, gamma in [0.5, 1.1], slowly breathing ----
    // Uses a quadratic blend of precomputed r^0.5, r^0.8, r^1.1 (no powf per frame).
    const float gs = osc(0.21, 1.3);

    // ---- layer parameters (smoothly drifting, incommensurate rates) ----
    // kr: radial cycles across the radius, flow: outward flow phase (cycles),
    // amp: angular modulation depth (cycles), m: angular harmonic, drift: angular slide
    struct L { float kr, flow, amp, m, drift; };
    static const float VR[NLAYER] = {0.40f, 0.54f, 0.68f, 0.90f};  // outward flow, cycles/s
    L l[NLAYER];
    l[0] = {1.30f + 0.50f * osc(0.13, 0.0), 0, 0.22f + 0.12f * osc(0.31, 0.0), 1.f, 0.10f * osc(0.11, 0.0)};
    l[1] = {2.20f + 0.80f * osc(0.17, 2.0), 0, 0.28f + 0.14f * osc(0.23, 1.0), 1.f, 0.15f * osc(0.07, 2.0)};
    l[2] = {2.80f + 1.00f * osc(0.11, 4.0), 0, 1.00f, 1.f + smooth01((osc(0.05, 1.0) - 0.1f) * 2.5f), 0.20f * osc(0.09, 0.0)};
    l[3] = {4.20f + 1.50f * osc(0.19, 0.7), 0, 0.18f + 0.10f * osc(0.37, 0.0), 2.f, 0.25f * osc(0.05, 4.0)};
    for (int k = 0; k < NLAYER; k++) l[k].flow = (float)fmod(t * VR[k], 1.0);

    // ring rotation in angle units (65536 = full turn); wrapped in double so it
    // stays exact however far it has been spun
    const double turn = 65536.0 / (double)kTwoPi;
    const uint32_t rotIn = (uint32_t)(int64_t)llround(fmod((double)rotInner_ * turn, 65536.0) + 65536.0);
    const float    rotD  = (float)((double)(rotOuter_ - rotInner_) * turn);
    for (int i = 0; i < NR; i++) {
      RE_[i][5] = (uint16_t)(rotIn + (uint32_t)(int32_t)lrintf(rotD * RW_[i]));
      const float p0 = P05_[i], p1 = P08_[i], p2 = P11_[i];
      const float rr = p1 + gs * 0.5f * (p2 - p0) + gs * gs * 0.5f * (p2 - 2.f * p1 + p0);
      for (int k = 0; k < NLAYER; k++) {
        float ph = l[k].kr * rr - l[k].flow;
        RE_[i][k] = (uint16_t)((int32_t)(ph * 65536.f));
      }
    }
    for (int j = 0; j < NU; j++) {
      float u = (j + 0.5f) / NU;  // 0..1 across half a wedge
      for (int k = 0; k < NLAYER; k++) {
        float ph;
        if (k == 2) ph = 0.5f * l[k].m * u + 0.25f + l[k].drift;      // used as cos(m*pi*u + drift)
        else        ph = l[k].amp * fastCos(0.5f * l[k].m * u + l[k].drift);
        // stored as signed half-scale phase so it can be scaled by the envelope (x2 at use)
        UT_[j][k] = (int16_t)(int32_t)(ph * 32768.f);
      }
    }

    // warp strengths (radians -> Q12 phase multipliers)
    auto wq = [](float radians) { return (int32_t)(radians * 65536.f / kTwoPi); };
    w1_ = wq(0.9f + 0.5f * osc(0.29, 0.0));
    w2_ = wq(0.8f + 0.5f * osc(0.19, 2.5));
    w3_ = wq(1.0f + 0.6f * osc(0.15, 0.4));

    // contour density and colour flow
    density_   = (int32_t)(150.f + 35.f * osc(0.09, 1.0));
    lutOffset_ = (int32_t)(95.f + 55.f * osc(0.135, 0.0) + 30.f * osc(0.305, 1.0));
  }

  // Renders one quadrant row qy (0..239) into quad[qy*240 .. +239].
  // Thread-safe across rows: call from multiple cores with different rows.
  inline void renderRow(uint16_t* quad, int qy) const { renderRowRange(quad, qy, 0, rowLen_[qy]); }

  // Renders only pixels [xa, xb) of quadrant row qy (used for mode transitions).
  inline void renderRowRange(uint16_t* quad, int qy, int xa, int xb) const {
    const uint32_t* g   = geo_ + rowOff_[qy];
    uint16_t*       out = quad + qy * QW;
    if (wipeBand_ == 0) { renderSpan(g, out, xa, xb, foldNew_); return; }
    // Symmetry transition: radius increases along the row, so the row splits into
    // [new fold | dark ring | old fold] spans.
    const int n  = rowLen_[qy];
    const int x1 = clampTo(firstAtLeast(g, n, wipeRi_ - wipeBand_ + 1), xa, xb);
    const int x2 = clampTo(firstAtLeast(g, n, wipeRi_ + wipeBand_), xa, xb);
    renderSpan(g, out, xa, x1, foldNew_);
    for (int x = x1; x < x2; x++) out[x] = inkColor_;
    renderSpan(g, out, x2, xb, foldOld_);
  }

  int foldCount() const { return foldNew_; }

  // Per-pixel polar table, shared with other renderers (tunnel.h):
  // entry = radius index (1/RSUB px, low 16 bits) | angle (65536 = full turn, high 16 bits).
  const uint32_t* geometry() const { return geo_; }
  int rowOffset(int qy) const { return rowOff_[qy]; }
  int rowLength(int qy) const { return rowLen_[qy]; }

  // first x in [0,n) whose radius index >= r (n if none); radius is monotonic in x
  static int firstAtLeast(const uint32_t* g, int n, int r) {
    int lo = 0, hi = n;
    while (lo < hi) {
      int mid = (lo + hi) >> 1;
      if ((int)(g[mid] & 0xFFFF) < r) lo = mid + 1; else hi = mid;
    }
    return lo;
  }

 private:
  static int clampTo(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

  // Hot pixel loop; defined in kaleido.cpp (so it can be placed in IRAM on the ESP32).
  void renderSpan(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold) const;

  // cos(2*pi*x) via the integer sine table (x in cycles)
  inline float fastCos(float x) const {
    int i = (int)lrintf(x * SINN) + SINN / 4;
    return sinT_[i & (SINN - 1)] * (1.f / 4096.f);
  }

  void buildPalette(double t) {
    long  idx = (long)floor(t / paletteSeconds);
    float pt  = (float)(t - (double)idx * paletteSeconds);
    float mix = smooth01(pt / fadeSeconds);
    const Palette& A = PALETTES[(((idx - 1) % NPAL) + NPAL) % NPAL];
    const Palette& B = PALETTES[((idx % NPAL) + NPAL) % NPAL];

    // Band layout across half a cycle (h = 0..1, mirrored for the other half).
    // Each entry: start position, colour slot.
    struct Stop { float h; int slot; };  // slot: 0 bg 1 rim 2 ink 3 fill 4 accent
    static const Stop stops[] = {
      {0.00f, 0}, {0.36f, 1}, {0.43f, 2}, {0.52f, 3}, {0.72f, 2}, {0.80f, 4}, {0.92f, 2},
    };
    static const int NS = sizeof(stops) / sizeof(stops[0]);
    const float aa = 0.012f;  // edge softness (anti-aliasing) in h units

    auto slotColor = [&](int s, float* c) {
      const RGB* ca = &A.bg + s;
      const RGB* cb = &B.bg + s;
      c[0] = ca->r + (cb->r - ca->r) * mix;
      c[1] = ca->g + (cb->g - ca->g) * mix;
      c[2] = ca->b + (cb->b - ca->b) * mix;
    };
    float cols[5][3];
    for (int s = 0; s < 5; s++) slotColor(s, cols[s]);
    inkColor_ = rgb565(cols[2][0], cols[2][1], cols[2][2]);

    for (int i = 0; i < LUTN; i++) {
      float x = (float)i / LUTN;
      float h = x < 0.5f ? x * 2.f : (1.f - x) * 2.f;
      // find band and blend with the previous one near the boundary
      int b = 0;
      while (b + 1 < NS && h >= stops[b + 1].h) b++;
      float c[3] = {cols[stops[b].slot][0], cols[stops[b].slot][1], cols[stops[b].slot][2]};
      // blend across lower edge
      if (b > 0) {
        float d = (h - stops[b].h) / aa;
        if (d < 1.f) {
          float w = 0.5f + 0.5f * d;
          const float* p = cols[stops[b - 1].slot];
          for (int k = 0; k < 3; k++) c[k] = p[k] + (c[k] - p[k]) * w;
        }
      }
      // blend across upper edge
      if (b + 1 < NS) {
        float d = (stops[b + 1].h - h) / aa;
        if (d < 1.f) {
          float w = 0.5f + 0.5f * d;
          const float* q = cols[stops[b + 1].slot];
          for (int k = 0; k < 3; k++) c[k] = q[k] + (c[k] - q[k]) * w;
        }
      }
      lut_[i] = rgb565(c[0], c[1], c[2]);
    }
  }

  int16_t   sinT_[SINN];
  // Interleaved so each pixel touches one radial and one angular record:
  //   RE_[ri] = {radial phase of layers 0..3, angular envelope (Q12), ring rotation, pad x2}
  //   UT_[j]  = {angular phase of layers 0..3}
  uint16_t  RE_[NR][8];
  int16_t   UT_[NU][NLAYER];
  float     *P05_ = nullptr, *P08_ = nullptr, *P11_ = nullptr, *RW_ = nullptr;
  float     rotInner_ = 0.f, rotOuter_ = 0.f;
  uint16_t  lut_[LUTN];
  uint32_t* geo_ = nullptr;
  size_t    geoBytes_ = 0;
  int       rowOff_[QW];
  uint8_t   rowLen_[QW];
  int32_t   w1_ = 0, w2_ = 0, w3_ = 0, density_ = 0, lutOffset_ = 0;
  int       wipeRi_ = 0, wipeBand_ = 0;
  uint32_t  foldNew_ = 8, foldOld_ = 8;
  uint16_t  inkColor_ = 0;
};

}  // namespace kaleido

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
