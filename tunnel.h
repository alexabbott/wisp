// tunnel.h - portable "neon hex tunnel" renderer (second animation mode)
//
// Plain C++ with no Arduino or ESP-IDF dependencies, like kaleido.h, so the same
// code runs on the ESP32-S3 and in the desktop preview (tools/preview.cpp).
//
// The look: a flight down a hexagonal tunnel lined with glowing neon panels.
// Each wall panel is outlined by nested neon tubes (white-hot core, coloured
// glow), the rings of panels stream outwards from the vanishing point, and the
// colour scheme slowly cross-fades between the palettes of the reference video.
//
// How it renders fast (same tricks as kaleido.h):
//   * 6-fold mirror symmetry (also mirror-symmetric about X and Y), so only one
//     240x240 quadrant is rendered and the scan-out mirrors it.
//   * It shares kaleido's per-pixel polar table (radius, angle).
//   * Per pixel: fold the angle into half a hexagon side, turn the radius into a
//     "hexagon radius", look up the tunnel depth, and pick a colour from a small
//     LUT indexed by (fog level, colour pair, distance to the panel edge).
//     A handful of integer ops and four table lookups; no trig, no divides.
#pragma once
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize("O2")
#endif
#include "kaleido.h"

#if defined(ESP_PLATFORM)
#define TUNNEL_HOT __attribute__((noinline)) IRAM_ATTR
#else
#define TUNNEL_HOT
#endif

namespace kaleido {

struct TunnelScheme {
  RGB wall;     // panel interior
  RGB glow;     // the far, hazy vanishing point
  RGB tube[4];  // neon colours
};

// Colour schemes sampled from the second reference video.
static const TunnelScheme TUNNEL_SCHEMES[] = {
  // wall           glow               tubes
  {{  6, 34,  8}, {255,170, 90}, {{255, 40,200}, { 60,255, 90}, {165, 90,255}, {255,150, 50}}},  // magenta / green
  {{ 60,  8, 85}, {255,130,240}, {{255,215, 40}, { 40,255,220}, {255, 50,170}, {170, 70,255}}},  // purple / yellow / cyan
  {{ 22,  4, 36}, {255,250,220}, {{255, 50, 50}, {255,220, 40}, { 50,255,100}, { 60,120,255}}},  // rainbow
  {{  4, 18, 46}, {180,240,255}, {{ 40,220,255}, {255, 70,200}, { 90,120,255}, {210,255,255}}},  // cyan / pink
  {{ 40,  8,  4}, {255,215,140}, {{255,120, 30}, {255,220, 60}, {255, 50, 90}, {255,240,190}}},  // orange / gold
};
static constexpr int NTSCHEME = sizeof(TUNNEL_SCHEMES) / sizeof(TUNNEL_SCHEMES[0]);

class Tunnel {
 public:
  // ---- configuration ----
  float paletteSeconds = 6.0f;    // time between colour scheme changes
  float fadeSeconds    = 1.2f;    // scheme cross-fade
  float ringsPerSecond = 0.9f;    // flight speed (the stir clock speeds this up)
  float depthScale     = 560.f;   // px: ring spacing at hexagon radius h is h*h/depthScale
  float panelsPerSide  = 1.0f;    // wall panels across each hexagon side (odd keeps one centred)
  float speed          = 1.0f;    // global animation speed multiplier

  // Shares the per-pixel polar table of an initialised kaleido renderer.
  // `alloc` provides the lookup tables (~11 KB; read randomly per pixel, so
  // fast internal SRAM is best).
  bool begin(const Renderer& geo, void* (*alloc)(size_t bytes)) {
    geo_ = &geo;
    if (!geo.geometry()) return false;
    uint8_t* m = (uint8_t*)alloc(sizeof(uint32_t) * (NU + NH) + sizeof(uint16_t) * (NR + NFOG * NC * ND));
    if (!m) return false;
    J_   = (uint32_t*)m;
    D_   = J_ + NU;
    rot_ = (uint16_t*)(D_ + NH);
    cl_  = rot_ + NR;

    // Per folded angle: hexagon-radius factor and position along the side.
    // Folded angle a runs 0 (towards a vertex) .. 30 deg (side midpoint).
    const float d30 = kTwoPi / 12.f;
    for (int j = 0; j < NU; j++) {
      const float a  = (j + 0.5f) / NU * d30;
      const float hc = cosf(d30 - a) / cosf(d30);           // r -> hexagon circumradius
      const float s  = tanf(d30 - a) / tanf(d30);           // 0 at side midpoint .. 1 at vertex
      const float us = s * panelsPerSide * 0.5f + 0.5f;     // panel coordinate (Q8.8)
      J_[j] = (uint32_t)lrintf(hc * 4096.f) | ((uint32_t)lrintf(us * 256.f) << 16);
    }
    // Fog by how densely the rings are packed: far rings melt into the glow.
    for (int i = 0; i < NH; i++) {
      const float h = (i < 2 ? 2 : i) / (float)RSUB;
      const float spacing = h * h / depthScale;  // px between rings
      int fog = spacing >= 5.f ? 0 : spacing >= 3.6f ? 1 : spacing >= 2.6f ? 2 : 3;
      if (h < 26.f) fog = 4;   // hot glow at the vanishing point
      if (h < 13.f) fog = 5;
      D_[i] = (uint32_t)(fog * NC * ND) << 16;
    }
    // Neon profile across a panel, from its edge (d = 0) to its middle (d = ND).
    auto g = [](float x, float c, float w) { float u = (x - c) / w; return expf(-u * u); };
    for (int d = 0; d < ND; d++) {
      const float x = d + 0.5f;
      prof_[d][0] = 0.40f * smooth01((x - 1.5f) / 4.0f) * (1.f - 0.5f * x / ND);  // wall
      prof_[d][1] = 1.1f * g(x, 7.0f, 3.2f) + 0.5f * g(x, 24.f, 2.2f);            // tube A glow
      prof_[d][2] = 0.9f * g(x, 15.5f, 2.6f);                                      // tube B glow
      prof_[d][3] = 0.9f * g(x, 7.0f, 1.1f) + 0.4f * g(x, 15.5f, 0.8f);            // white-hot cores
    }
    return true;
  }

  // Ring rotation, exactly as kaleido::Renderer::setRotation (edge drag).
  void setRotation(float inner, float outer) { rotInner_ = inner; rotOuter_ = outer; }

  // prepareShape() and preparePalette() touch separate tables, so they may run
  // concurrently on different cores (same split as kaleido::Renderer).
  void prepareShape(double tSeconds) {
    const double t = tSeconds * speed;
    auto osc = [t](double rate, double phase) { return sinf((float)fmod(t * rate + phase, (double)kTwoPi)); };

    // flight: depth v = depthScale / h + scroll, wrapped to 256 rings (Q8.8)
    const double scroll = fmod(t * ringsPerSecond, 256.0);
    for (int i = 0; i < NH; i++) {
      const float h = (i < 2 ? 2 : i) / (float)RSUB;
      const double v = (double)(depthScale / h) + scroll;
      const uint32_t q = (uint32_t)(int64_t)(v * 256.0) & 0xFFFF;
      D_[i] = (D_[i] & 0xFFFF0000u) | q;
    }

    // spin (edge drag) + a slow, gentle corkscrew down the tunnel
    const double turn  = 65536.0 / (double)kTwoPi;
    const uint32_t rotIn = (uint32_t)(int64_t)llround(fmod((double)rotInner_ * turn, 65536.0) + 65536.0);
    const float rotD  = (float)((double)(rotOuter_ - rotInner_) * turn);
    const float twist = (float)(0.05 * turn) * osc(0.11, 0.7);  // per ring of depth
    for (int i = 0; i < NR; i++) {
      const float rn = (float)i / (QW * RSUB);
      const float w  = smooth01((rn - 0.12f) / 0.78f);
      float depth = depthScale * RSUB / (float)(i < 8 ? 8 : i);
      if (depth > 24.f) depth = 24.f;
      rot_[i] = (uint16_t)(rotIn + (uint32_t)(int32_t)lrintf(rotD * w + twist * depth));
    }

    // panel inner aspect breathes: tubes slide along the panels (radial streaks)
    dScale_ = (int32_t)(256.f * (1.25f + 0.35f * osc(0.17, 0.0)));
  }

  void preparePalette(double tSeconds) {
    const double t = tSeconds * speed;
    long  idx = (long)floor(t / paletteSeconds);
    float pt  = (float)(t - (double)idx * paletteSeconds);
    float mix = smooth01(pt / fadeSeconds);
    const TunnelScheme& A = TUNNEL_SCHEMES[(((idx - 1) % NTSCHEME) + NTSCHEME) % NTSCHEME];
    const TunnelScheme& B = TUNNEL_SCHEMES[((idx % NTSCHEME) + NTSCHEME) % NTSCHEME];
    auto lerp = [mix](const RGB& a, const RGB& b, float* o) {
      o[0] = a.r + (b.r - a.r) * mix; o[1] = a.g + (b.g - a.g) * mix; o[2] = a.b + (b.b - a.b) * mix;
    };
    float wall[3], glow[3], tube[4][3];
    lerp(A.wall, B.wall, wall);
    lerp(A.glow, B.glow, glow);
    for (int k = 0; k < 4; k++) lerp(A.tube[k], B.tube[k], tube[k]);

    static const float FOG[NFOG] = {0.f, 0.38f, 0.72f, 1.f, 1.f, 1.f};
    for (int c = 0; c < NC; c++) {
      const float* ta = tube[c & 3];
      const float* tb = tube[(c + 1 + (c >> 2)) & 3];
      float col[ND][3], avg[3] = {0, 0, 0};
      for (int d = 0; d < ND; d++) {
        const float* p = prof_[d];
        for (int k = 0; k < 3; k++) {
          float v = wall[k] * p[0] + ta[k] * p[1] + tb[k] * p[2] + 255.f * p[3];
          col[d][k] = v > 255.f ? 255.f : v;
          avg[k] += col[d][k] * (1.f / ND);
        }
      }
      for (int k = 0; k < 3; k++) avg[k] = 0.45f * avg[k] + 0.55f * glow[k];
      for (int f = 0; f < NFOG; f++) {
        float to[3];  // haze colour for this fog level
        for (int k = 0; k < 3; k++) {
          const float hot = f == 4 ? 0.5f * (avg[k] + glow[k]) : 0.35f * glow[k] + 0.65f * 255.f;
          to[k] = f < 4 ? avg[k] : hot;
        }
        for (int d = 0; d < ND; d++) {
          const float m = FOG[f];
          cl_[(f * NC + c) * ND + d] = rgb565(col[d][0] + (to[0] - col[d][0]) * m,
                                              col[d][1] + (to[1] - col[d][1]) * m,
                                              col[d][2] + (to[2] - col[d][2]) * m);
        }
      }
    }
  }

  inline void renderRow(uint16_t* quad, int qy) const { renderRowRange(quad, qy, 0, geo_->rowLength(qy)); }
  inline void renderRowRange(uint16_t* quad, int qy, int xa, int xb) const {
    renderSpan(geo_->geometry() + geo_->rowOffset(qy), quad + qy * QW, xa, xb);
  }

 private:
  static constexpr int NH = 1112;  // hexagon radius entries (r * 2/sqrt(3), 1/RSUB px)
  static constexpr int NC = 8;     // colour pairs
  static constexpr int ND = 32;    // profile steps from panel edge to middle
  static constexpr int NFOG = 6;   // haze levels (far rings melt into the glow)

  // Hot pixel loop; defined in tunnel.cpp (IRAM on the ESP32).
  void renderSpan(const uint32_t* g, uint16_t* out, int x0, int x1) const;

  const Renderer* geo_ = nullptr;
  uint32_t* J_   = nullptr;  // [NU] hexagon factor Q12 (low 16) | panel coordinate Q8.8 (high 16)
  uint32_t* D_   = nullptr;  // [NH] depth Q8.8 (low 16) | fog LUT offset (high 16)
  uint16_t* rot_ = nullptr;  // [NR] per-ring rotation (65536 = full turn)
  uint16_t* cl_  = nullptr;  // [NFOG][NC][ND] colours
  float     prof_[ND][4];
  float     rotInner_ = 0.f, rotOuter_ = 0.f;
  int32_t   dScale_ = 256;
};

}  // namespace kaleido

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
