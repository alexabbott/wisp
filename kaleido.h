// kaleido.h - portable kaleidoscope / mandala renderer
//
// Plain C++ with no Arduino or ESP-IDF dependencies, so the exact same code runs
// on the ESP32-S3 and in the desktop preview tool (tools/preview.cpp).
//
// How it renders fast:
//   * The image has N-fold mirror symmetry with N even, which means it is also
//     mirror-symmetric about the X and Y axes. Only one quadrant (240x240 on
//     the 480x480 screen) is rendered; the display driver mirrors it to the
//     full screen while sending it out.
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
#include "board_select.h"

// On the ESP32 the hot pixel loop lives in IRAM so it never waits on the flash
// cache (which it shares with the PSRAM geometry reads).
#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define KALEIDO_HOT __attribute__((noinline)) IRAM_ATTR
#else
#define KALEIDO_HOT
#endif

namespace kaleido {

static constexpr int   QW      = WISP_QW;      // quadrant width/height (240 on the 480x480 screen)
static constexpr int   QSTRIDE = WISP_QSTRIDE; // quadrant buffer row stride (pixels)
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
  return rgbToPixel(((R & 0xF8) << 8) | ((G & 0xFC) << 3) | (B >> 3));
}

// lrintf() without the library call: the same round-half-even result for
// |x| < 2^22 (adding 1.5 * 2^23 leaves the rounded integer in the mantissa).
static inline int32_t rintFast(float x) {
#if defined(__XTENSA__)
  __asm__("" : "+f"(x));  // keep x rounded (no fused multiply-add into the sum below)
#endif
  if (!(x > -4194304.f && x < 4194304.f)) return (int32_t)lrintf(x);
  const float y = x + 12582912.f;
  int32_t i;
  memcpy(&i, &y, sizeof(i));
  return i - 0x4B400000;
}

// floorf() without the library call, for |x| < 2^31.
static inline float floorFast(float x) {
  const float f = (float)(int32_t)x;
  return f > x ? f - 1.f : f;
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
  // night theme
  float nightHueSpeed  = 0.045f; // rainbow slide, hue cycles per second
  float sparkleSeconds = 4.0f;   // slowest glitter twinkle period (others are 2x-4x faster)
  uint32_t sparkleDensity = 90;  // of 256: share of 8x8 cells that twinkle
  uint32_t sparkleOn      = 520; // of 4096: share of its cycle a cell is lit
  // bubblegum theme
  float bubbleMixSeconds = 9.0f;   // pink <-> purple breathing period
  float pearlSeconds     = 6.0f;   // time for the pearly sheen to sweep through the bands
  float heartFlow        = 0.15f;  // heart rings flowing outward, rings per second
  float heartSize        = 0.85f;  // heart size within its lattice cell (set before begin())
  float heartWeight      = 0.5f;   // heart outline density (higher = more nested outlines; set before begin())
  float heartCore        = 90.f;   // px: inside this the hearts stop shrinking and turn into a star (set before begin())

  // Allocates and fills the per-pixel polar coordinate table.
  // `alloc` lets the caller choose the memory (internal SRAM vs PSRAM).
  bool begin(void* (*alloc)(size_t bytes)) {
    for (int i = 0; i < SINN; i++)
      sinT_[i] = (int16_t)lrintf(4096.f * sinf(kTwoPi * i / SINN));

    // radial curves, only read by prepareShape() (sequentially), so any memory will do
    float* pt = (float*)alloc(5 * NR * sizeof(float));
    if (!pt) return false;
    P05_ = pt; P08_ = pt + NR; P11_ = pt + 2 * NR; RW_ = pt + 3 * NR; LNR_ = pt + 4 * NR;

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
      // bubblegum heart lattice: rings are spaced by log radius, so the hearts
      // keep their shape and grow outward (frozen inside heartCore: a star)
      const float rpx = (float)i / RSUB;
      const float core = heartCore * ((float)QW / 240.f);  // heartCore is tuned for the 480 px screen
      LNR_[i] = logf(rpx > core ? rpx : core) * (HPW / kTwoPi);  // rings, before x fold
      RE_[i][6] = RE_[i][7] = 0;
    }

    buildHeartTable();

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
    bub_ = (BubEntry*)alloc(LUTN * sizeof(BubEntry));
    if (!bub_) return false;
    buildBubbleCache();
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
  // theme 0 = classic (light background), 1 = night (black background,
  // rainbow colours and twinkling glitter), 2 = bubblegum (pink, purple and
  // pastels with a pearly sheen, heart-shaped pattern and pastel glitter). Each
  // theme has its own LUT, so two can be prepared for the same frame (used while
  // wiping between themes).
  static constexpr int NTHEMES = 3;
  // [i0, i1) selects a slice of the LUT, so both cores can share the work; the
  // slice starting at 0 also sets the theme's per-frame extras (ink, glitter).
  void preparePalette(double tSeconds, int theme = 0, int i0 = 0, int i1 = LUTN) {
    if (theme == 1)      buildNight(tSeconds * speed, i0, i1);
    else if (theme == 2) buildBubble(tSeconds * speed, i0, i1);
    else                 buildPalette(tSeconds * speed, i0, i1);
  }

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
    // bubblegum: this frame's heart-table row for each ring (rings inside the
    // wipe radius use the new fold count, the rest the old one)
    const uint32_t hflow = (uint32_t)(int64_t)(fmod(t * heartFlow, 1.0) * 65536.0);
    const float    hqNew = 65536.f * foldNew_, hqOld = 65536.f * foldOld_;
    for (int i = 0; i < NR; i++) {
      const uint32_t rq = (uint32_t)(int32_t)(LNR_[i] * (i < wipeRi_ ? hqNew : hqOld)) - hflow;
      RE_[i][6] = (uint16_t)(((rq >> 10) & (HTY - 1)) * HTX);
      RE_[i][7] = (uint16_t)((rq >> 2) & 255);  // blend towards the next row
      RE_[i][5] = (uint16_t)(rotIn + (uint32_t)rintFast(rotD * RW_[i]));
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

  // Renders one quadrant row qy (0..QW-1) into quad[quadRow(qy) ..].
  // Thread-safe across rows: call from multiple cores with different rows.
  inline void renderRow(uint16_t* quad, int qy, int theme = 0) const { renderRowRange(quad, qy, 0, rowLen_[qy], theme); }

  // Renders only pixels [xa, xb) of quadrant row qy (used for theme transitions).
  inline void renderRowRange(uint16_t* quad, int qy, int xa, int xb, int theme = 0) const {
    const uint32_t* g   = geo_ + rowOff_[qy];
    uint16_t*       out = quad + quadRow(qy);
    if (wipeBand_ == 0) { span(g, out, xa, xb, foldNew_, theme, qy); return; }
    // Symmetry transition: radius increases along the row, so the row splits into
    // [new fold | dark ring | old fold] spans.
    const int n  = rowLen_[qy];
    const int x1 = clampTo(firstAtLeast(g, n, wipeRi_ - wipeBand_ + 1), xa, xb);
    const int x2 = clampTo(firstAtLeast(g, n, wipeRi_ + wipeBand_), xa, xb);
    span(g, out, xa, x1, foldNew_, theme, qy);
    const uint16_t ink = inkColor_[theme];
    for (int x = x1; x < x2; x++) out[x] = ink;
    span(g, out, x2, xb, foldOld_, theme, qy);
  }

  int foldCount() const { return foldNew_; }

  // Per-pixel polar table:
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

  // Hot pixel loops; defined in kaleido.cpp (so they can be placed in IRAM on the ESP32).
  void renderSpan(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold) const;
  void renderSpanSparkle(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold, int qy) const;
  void renderSpanBubble(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold, int qy) const;
  void glitter(uint16_t* out, int x0, int x1, int qy, const uint16_t (*spkT)[8]) const;
  template <bool HEART>
  void spanBody(const uint16_t* L, const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold) const;
  inline void span(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold, int theme, int qy) const {
    if (x0 >= x1) return;
    if (theme == 1)      renderSpanSparkle(g, out, x0, x1, fold, qy);
    else if (theme == 2) renderSpanBubble(g, out, x0, x1, fold, qy);
    else                 renderSpan(g, out, x0, x1, fold);
  }

  // cos(2*pi*x) via the integer sine table (x in cycles)
  inline float fastCos(float x) const {
    int i = (int)rintFast(x * SINN) + SINN / 4;
    return sinT_[i & (SINN - 1)] * (1.f / 4096.f);
  }

  void buildPalette(double t, int i0, int i1) {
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
    if (i0 == 0) inkColor_[0] = rgb565(cols[2][0], cols[2][1], cols[2][2]);

    for (int i = i0; i < i1; i++) {
      float x = (float)i / LUTN;
      float h = x < 0.5f ? x * 2.f : (1.f - x) * 2.f;
      // find band and blend with the previous one near the boundary
      int b = 0;
      while (b + 1 < NS && h >= stops[b + 1].h) b++;
      float c[3] = {cols[stops[b].slot][0], cols[stops[b].slot][1], cols[stops[b].slot][2]};
      // blend across lower edge
      if (b > 0 && h - stops[b].h < aa) {  // (pre-test skips the slow divide)
        float d = (h - stops[b].h) / aa;
        if (d < 1.f) {
          float w = 0.5f + 0.5f * d;
          const float* p = cols[stops[b - 1].slot];
          for (int k = 0; k < 3; k++) c[k] = p[k] + (c[k] - p[k]) * w;
        }
      }
      // blend across upper edge
      if (b + 1 < NS && stops[b + 1].h - h < aa) {
        float d = (stops[b + 1].h - h) / aa;
        if (d < 1.f) {
          float w = 0.5f + 0.5f * d;
          const float* q = cols[stops[b + 1].slot];
          for (int k = 0; k < 3; k++) c[k] = q[k] + (c[k] - q[k]) * w;
        }
      }
      lut_[0][i] = rgb565(c[0], c[1], c[2]);
    }
  }

  // Night theme: the same band layout as the classic palette, but on black, with
  // rainbow fills whose hues slide continuously, glowing rims and, in the hot
  // loop, twinkling glitter.
  void buildNight(double t, int i0, int i1) {
    const float hueT = (float)fmod(t * nightHueSpeed, 1.0);
    // glitter clock: one full twinkle cycle every sparkleSeconds (wraps at 2^32)
    if (i0 == 0) {
      sparkT_ = (uint32_t)(int64_t)(fmod(t / sparkleSeconds, 1.0) * 4294967296.0);
      inkColor_[1] = 0;
    }

    struct Stop { float h; int slot; };  // slot: 0 bg 1 rim 2 ink 3 fill 4 accent
    static const Stop stops[] = {
      {0.00f, 0}, {0.36f, 1}, {0.43f, 2}, {0.52f, 3}, {0.72f, 2}, {0.80f, 4}, {0.92f, 2},
    };
    static const int NS = sizeof(stops) / sizeof(stops[0]);
    const float aa = 0.012f;
    for (int i = i0; i < i1; i++) {
      const float x = (float)i / LUTN;
      const float h = x < 0.5f ? x * 2.f : (1.f - x) * 2.f;
      // colour of each slot at this LUT position (hue follows x, so neighbouring
      // contour bands get neighbouring rainbow colours)
      auto slot = [&](int sl, float* c) {
        switch (sl) {
          case 0: c[0] = c[1] = c[2] = 0.f; break;                                     // black
          case 1: hsv(x * 5.f + hueT + 0.15f, 0.45f, 1.00f, c); break;                 // pale glow
          case 2: c[0] = c[1] = c[2] = 0.f; break;                                     // black ink
          case 3: {                                                                     // rainbow fill
            const float u = (h - 0.52f) / 0.20f;                                       // 0..1 across the band
            hsv(x * 5.f + 0.6f * u + hueT, 1.f, 0.55f + 0.45f * sinf(3.14159265f * (u < 0 ? 0 : u > 1 ? 1 : u)), c);
            break;
          }
          default: hsv(x * 5.f + hueT + 0.45f, 0.85f, 1.f, c); break;                 // accent
        }
      };
      int b = 0;
      while (b + 1 < NS && h >= stops[b + 1].h) b++;
      float c[3];
      slot(stops[b].slot, c);
      if (b > 0 && h - stops[b].h < aa) {  // (pre-test skips the slow divide)
        float d = (h - stops[b].h) / aa;
        if (d < 1.f) {
          float w = 0.5f + 0.5f * d, p[3];
          slot(stops[b - 1].slot, p);
          for (int k = 0; k < 3; k++) c[k] = p[k] + (c[k] - p[k]) * w;
        }
      }
      if (b + 1 < NS && stops[b + 1].h - h < aa) {
        float d = (stops[b + 1].h - h) / aa;
        if (d < 1.f) {
          float w = 0.5f + 0.5f * d, q[3];
          slot(stops[b + 1].slot, q);
          for (int k = 0; k < 3; k++) c[k] = q[k] + (c[k] - q[k]) * w;
        }
      }
      lut_[1][i] = rgb565(c[0], c[1], c[2]);
    }
    if (i0 != 0) return;
    // glitter colours: 8 rainbow tints x 8 brightness levels, white-hot at the peak
    for (int k = 0; k < 8; k++)
      for (int l = 0; l < 8; l++) {
        float c[3];
        const float v = (l + 1) / 8.f;
        hsv(k / 8.f + hueT, 0.55f * (1.f - v * v), v, c);
        spk_[0][k][l] = rgb565(c[0], c[1], c[2]);
      }
  }

  // Bubblegum theme: blush-pink background, white rims, rose outlines, fills that
  // breathe between hot pink and lavender, pastel accents and a pearly sheen
  // sliding through the bands. The hot loop bends the pattern into hearts and
  // adds pastel glitter.
  void buildBubble(double t, int i0, int i1) {
    const float mixT  = (float)fmod(t / bubbleMixSeconds, 1.0);
    const float pearl = (float)fmod(t / pearlSeconds, 1.0);
    // same glitter clock as the night theme
    if (i0 == 0) sparkT_ = (uint32_t)(int64_t)(fmod(t / sparkleSeconds, 1.0) * 4294967296.0);

    static const float BG[3] = {255, 206, 230}, RIM[3] = {255, 250, 255}, INK[3] = {205, 60, 150};
    static const float PINK[3] = {255, 70, 165}, PURPLE[3] = {160, 100, 250};
    if (i0 == 0) inkColor_[2] = rgb565(INK[0], INK[1], INK[2]);

    for (int i = i0; i < i1; i++) {
      const float x = (float)i / LUTN;
      const BubEntry e = bub_[i];  // band, edge blend and fill highlight (see buildBubbleCache)
      auto slot = [&](int sl, float* c) {
        const float* src = sl == 0 ? BG : sl == 1 ? RIM : INK;
        if (sl == 4) {  // accent: pastels (mint, sky, peach, lilac) drifting through the bands
          hsv(x * 3.f + mixT, 0.30f, 1.f, c);
          return;
        }
        if (sl == 3) {  // fill: pink <-> purple, varying across the bands and in time
          const float m = 0.5f + 0.5f * fastCos(x * 3.f + mixT - 0.25f);  // sin, via the table
          for (int k = 0; k < 3; k++) {
            const float v = PINK[k] + (PURPLE[k] - PINK[k]) * m;
            c[k] = v + (255.f - v) * e.lift;
          }
          return;
        }
        for (int k = 0; k < 3; k++) c[k] = src[k];
      };
      float c[3];
      slot(e.slot, c);
      if (e.next != 0xFF) {  // soft edge: blend towards the neighbouring band
        float p[3];
        slot(e.next, p);
        for (int k = 0; k < 3; k++) c[k] = p[k] + (c[k] - p[k]) * e.w;
      }
      // pearly sheen: a soft iridescent highlight sliding through the bands (not on ink)
      if (e.slot != 2) {
        float d = x - pearl;
        d -= floorFast(d + 0.5f);
        const float sh = (d < 0.12f && d > -0.12f) ? 0.55f * expf(-(d * d) * (1.f / (0.035f * 0.035f))) : 0.f;
        if (sh > 0.004f) {
          float ir[3];
          hsv(0.75f + 0.25f * (d / 0.07f), 0.18f, 1.f, ir);  // lilac -> pink -> peach
          for (int k = 0; k < 3; k++) c[k] += (ir[k] - c[k]) * sh;
        }
      }
      lut_[2][i] = rgb565(c[0], c[1], c[2]);
    }
    if (i0 != 0) return;
    // glitter colours: 8 pastel tints (pink, lilac, sky, mint, peach...) x 8
    // brightness levels, rising to white at the peak. On the light background
    // they only show where they are brighter than the colours below them.
    static const float TINT[8][3] = {
      {255, 150, 210}, {205, 160, 255}, {160, 205, 255}, {170, 245, 220},
      {255, 200, 160}, {255, 170, 240}, {180, 180, 255}, {255, 235, 170},
    };
    for (int k = 0; k < 8; k++)
      for (int l = 0; l < 8; l++) {
        const float v = (l + 1) / 8.f, w = v * v;
        float c[3];
        for (int q = 0; q < 3; q++) c[q] = (TINT[k][q] + (255.f - TINT[k][q]) * w) * (0.55f + 0.45f * v);
        spk_[1][k][l] = rgb565(c[0], c[1], c[2]);
      }
  }

  // The time-independent part of the bubblegum palette, per LUT entry: which
  // band it is in, the soft-edge blend with a neighbouring band (bands are
  // wider than two edges, so at most one applies) and the fill highlight.
  void buildBubbleCache() {
    struct Stop { float h; int slot; };  // slot: 0 bg 1 rim 2 ink 3 fill 4 accent
    static const Stop stops[] = {
      {0.00f, 0}, {0.36f, 1}, {0.43f, 2}, {0.52f, 3}, {0.72f, 2}, {0.80f, 4}, {0.92f, 2},
    };
    static const int NS = sizeof(stops) / sizeof(stops[0]);
    const float aa = 0.03f;  // softer band edges than the other themes
    for (int i = 0; i < LUTN; i++) {
      const float x = (float)i / LUTN;
      const float h = x < 0.5f ? x * 2.f : (1.f - x) * 2.f;
      BubEntry& e = bub_[i];
      int b = 0;
      while (b + 1 < NS && h >= stops[b + 1].h) b++;
      e.slot = (uint8_t)stops[b].slot;
      e.next = 0xFF;
      e.w = 1.f;
      if (b > 0 && h - stops[b].h < aa) {
        float d = (h - stops[b].h) / aa;
        if (d < 1.f) { e.w = 0.5f + 0.5f * d; e.next = (uint8_t)stops[b - 1].slot; }
      }
      if (b + 1 < NS && stops[b + 1].h - h < aa) {
        float d = (stops[b + 1].h - h) / aa;
        if (d < 1.f) { e.w = 0.5f + 0.5f * d; e.next = (uint8_t)stops[b + 1].slot; }
      }
      float u = (h - 0.52f) / 0.20f;  // 0..1 across the fill band
      u = u < 0.f ? 0.f : u > 1.f ? 1.f : u;
      e.lift = 0.22f * fastCos(0.5f * u - 0.25f);  // soft highlight, sin(pi u)
    }
  }

  // Heart lattice for the bubblegum theme, in log-polar cell units: x across
  // one fold period of angle (0..1), y = rings outward (one ring = 1, so the
  // cells are square, and there is one heart per fold, as big as the
  // kaleidoscope's own shapes). Each heart sits on a mirror line (x = 0 and 1,
  // y = 0.5) and is symmetric, so it survives the folding intact. Tips point
  // at the centre, lobes outward. The pixel loop only sees the folded angle, so
  // the table holds x in [0, 0.5): HT_[row * HTX + col] = distance to the
  // nearest heart (inside negative), scaled and offset by 128.
  void buildHeartTable() {
    auto dot2 = [](float x, float y) { return x * x + y * y; };
    auto sdHeart = [&](float x, float y) {  // tip at the origin, lobes up (Inigo Quilez)
      x = fabsf(x);
      if (y + x > 1.f) return sqrtf(dot2(x - 0.25f, y - 0.75f)) - 0.35355339f;
      const float m = 0.5f * fmaxf(x + y, 0.f);
      const float d = sqrtf(fminf(dot2(x, y - 1.f), dot2(x - m, y - m)));
      return x > y ? d : -d;
    };
    const float s = heartSize, k = 312.f * heartWeight;
    for (int yi = 0; yi < HTY; yi++)
      for (int xi = 0; xi < HTX; xi++) {
        const float x = (xi + 0.5f) / (2 * HTX), y = (yi + 0.5f) / HTY;
        float d = 1e9f;
        for (int cy = -1; cy <= 2; cy++)
          for (int cx = -1; cx <= 1; cx++) {
            // one heart per cell, at (cx, cy + 0.5)
            float a = sdHeart((x - cx) / s, (y - cy - 0.5f) / s + 0.55f) * s;
            d = fminf(d, a);
          }
        const int v = 128 + (int)lrintf(d * k);
        HT_[yi * HTX + xi] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
      }
    memcpy(HT_ + HTY * HTX, HT_, HTX);
  }

  // hue in cycles (wraps), s and v 0..1, output 0..255
  static void hsv(float hue, float sat, float val, float* c) {
    hue -= floorFast(hue);
    const float hh = hue * 6.f;
    const int   sec = (int)hh;
    const float f = hh - sec;
    const float p = val * (1.f - sat), q = val * (1.f - sat * f), t = val * (1.f - sat * (1.f - f));
    float r, g, b;
    switch (sec) {
      case 0: r = val; g = t; b = p; break;
      case 1: r = q; g = val; b = p; break;
      case 2: r = p; g = val; b = t; break;
      case 3: r = p; g = q; b = val; break;
      case 4: r = t; g = p; b = val; break;
      default: r = val; g = p; b = q; break;
    }
    c[0] = r * 255.f; c[1] = g * 255.f; c[2] = b * 255.f;
  }

  int16_t   sinT_[SINN];
  struct BubEntry { float w, lift; uint8_t slot, next, pad[2]; };
  BubEntry* bub_ = nullptr;  // LUTN entries, see buildBubbleCache()
  // Interleaved so each pixel touches one radial and one angular record:
  //   RE_[ri] = {radial phase of layers 0..3, angular envelope (Q12), ring rotation,
  //              heart-table row offset (bubblegum), pad}
  //   UT_[j]  = {angular phase of layers 0..3}
  uint16_t  RE_[NR][8];
  int16_t   UT_[NU][NLAYER];
  float     *P05_ = nullptr, *P08_ = nullptr, *P11_ = nullptr, *RW_ = nullptr, *LNR_ = nullptr;
  float     rotInner_ = 0.f, rotOuter_ = 0.f;
  uint16_t  lut_[NTHEMES][LUTN];  // per theme
  uint16_t  spk_[2][8][8];   // glitter colours (night, bubblegum)
  uint32_t  sparkT_ = 0;
  static constexpr int HTX = 128, HTY = 64;  // heart lattice table (bubblegum)
  static constexpr float HPW = 1.f;          // heart rings per fold period of angle (square cells)
  // 8 KB, internal RAM: in PSRAM its reads cost ~4 ms a frame, and much more
  // static data pushes a quadrant buffer out to PSRAM
  uint8_t   HT_[(HTY + 1) * HTX];  // last row repeats row 0
  uint32_t* geo_ = nullptr;
  size_t    geoBytes_ = 0;
  int       rowOff_[QW];
  uint8_t   rowLen_[QW];
  int32_t   w1_ = 0, w2_ = 0, w3_ = 0, density_ = 0, lutOffset_ = 0;
  int       wipeRi_ = 0, wipeBand_ = 0;
  uint32_t  foldNew_ = 8, foldOld_ = 8;
  uint16_t  inkColor_[NTHEMES] = {0, 0, 0};
};

}  // namespace kaleido

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
