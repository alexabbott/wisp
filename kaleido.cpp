// kaleido.cpp - the per-pixel inner loop of the kaleidoscope renderer.
// Kept out of the header so it can live in IRAM on the ESP32 (see KALEIDO_HOT).
#include "kaleido.h"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

namespace kaleido {

// The shared per-pixel loop; the theme changes which colour LUT it reads, and
// HEART (bubblegum) bends the pattern into nested hearts.
template <bool HEART>
inline __attribute__((always_inline)) void Renderer::spanBody(const uint16_t* L, const uint32_t* g, uint16_t* out,
                                                              int x0, int x1, uint32_t fold) const {
  const int16_t*  S   = sinT_;
  const int32_t w1 = w1_, w2 = w2_, w3 = w3_, dens = density_;
  // bubblegum: the heart table's +128 bias, taken out exactly (128 << 8 = 8 << 12)
  const int32_t off = HEART ? lutOffset_ - 8 * density_ : lutOffset_;

  for (int x = x0; x < x1; x++) {
    const uint32_t e  = g[x];
    const int      ri = (int)(e & 0xFFFF);
    const uint32_t th = e >> 16;
    const uint16_t* re = RE_[ri];
    // re[5] = per-ring rotation (edge-drag twist), added before folding
    uint32_t p = ((th + re[5]) * fold) & 0xFFFF;
    if (p & 0x8000) p = 0xFFFF - p;
    const int j = (int)(p >> 6);  // 0..511

#define KS(ph) ((int32_t)S[((uint32_t)(ph) >> 4) & (SINN - 1)])
    const int16_t*  u  = UT_[j];
    const int32_t E  = re[4];
    const int32_t s0 = KS(re[0] + ((u[0] * E) >> 11));
    const int32_t s1 = KS(re[1] + ((u[1] * E) >> 11) + ((s0 * w1) >> 12));
    const int32_t a2 = KS(2 * u[2] + ((s0 * w2) >> 12));
    const int32_t s2 = (KS(re[2] + ((s1 * w2) >> 12)) * (4096 + (((a2 - 4096) * E) >> 12))) >> 12;
    int32_t f = s0 + s1 + s2;
    if (!HEART) f += KS(re[3] + ((u[3] * E) >> 11) + (((s1 + s2) * w3) >> 12)) >> 1;  // about +-14k
#undef KS
    if (HEART) {
      // re[6] = this ring's row of the heart table, whose columns span the
      // half-wedge between two mirror lines (j = 0..511), so the hearts are as
      // big as the kaleidoscope's own shapes. The distance to the nearest heart
      // makes heart-shaped bands; the usual pattern (at quarter strength,
      // without its finest layer) keeps them wobbling and alive. re[7] blends
      // towards the next row, so the outlines stay smooth.
      const uint8_t* h = HT_ + re[6] + (j >> 2);
      const int32_t  a = h[0];
      f = (f >> 2) + (a << 8) + (h[HTX] - a) * (int32_t)re[7];
    }
    out[x] = L[(((f * dens) >> 12) + off) & (LUTN - 1)];
  }
}

KALEIDO_HOT void Renderer::renderSpan(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold) const {
  spanBody<false>(lut_[0], g, out, x0, x1, fold);
}

// brighten only (per-channel max), so glitter never darkens the colours
static inline uint16_t maxRGB(uint32_t c, uint32_t s) {
  c = pixelToRgb(c);
  s = pixelToRgb(s);
  const uint32_t r = (c & 0xF800) > (s & 0xF800) ? (c & 0xF800) : (s & 0xF800);
  const uint32_t g = (c & 0x07E0) > (s & 0x07E0) ? (c & 0x07E0) : (s & 0x07E0);
  const uint32_t b = (c & 0x001F) > (s & 0x001F) ? (c & 0x001F) : (s & 0x001F);
  return rgbToPixel(r | g | b);
}

// Glitter pass over a finished row (night and bubblegum). Each 8x8 cell gets one
// hash; a few twinkle, each with its own phase, speed and tint, drawn as a
// four-pointed star. Only lit stars touch pixels, so it costs almost nothing.
inline __attribute__((always_inline)) void Renderer::glitter(uint16_t* out, int x0, int x1, int qy,
                                                             const uint16_t (*spkT)[8]) const {

  const uint32_t rowKey = (uint32_t)(qy >> 3) * 0x85EBCA77u;
  const int      ly = qy & 7;
  const int      ay = ly < 4 ? 3 - ly : ly - 4;  // 0 on the cell's middle two rows .. 3 at its edge
  const uint32_t sparkT = sparkT_, sDens = sparkleDensity, sOn = sparkleOn;
  // star: 2x2 core, arms along the cell's middle row/column, fading outwards.
  // ax = distance from the cell's middle column; reach = widest ax lit on this row.
  const int reach = ay == 0 ? 3 : ay == 1 ? 1 : 0;

  for (int cx = x0 >> 3; cx <= (x1 - 1) >> 3; cx++) {
    uint32_t hs = ((uint32_t)cx * 0x9E3779B1u) ^ rowKey;
    hs ^= hs >> 15;
    hs *= 0x2C1B3C6Du;
    hs ^= hs >> 12;
    if ((hs & 0xFF) >= sDens) continue;
    const uint32_t v = (hs + sparkT * (1 + ((hs >> 8) & 3))) >> 20;  // 0..4095 twinkle phase
    if (v >= sOn) continue;
    const uint32_t tri  = v < (sOn >> 1) ? v : sOn - v;  // fade in, fade out
    const int      peak = (int)((tri * 20) / sOn);
    const uint16_t* spk = spkT[(hs >> 12) & 7];
    const int base = cx << 3;
    for (int ax = 0; ax <= reach; ax++) {
      const int fall = (ay == 0 || ax == 0) ? ax + ay : 2;  // ax==ay==1 is the core's corner
      int lvl = peak - 2 * fall;
      if (lvl < 0) lvl = 0;
      if (lvl > 7) lvl = 7;
      const uint32_t s = spk[lvl];
      const int xl = base + 3 - ax, xr = base + 4 + ax;
      if (xl >= x0 && xl < x1) out[xl] = maxRGB(out[xl], s);
      if (xr >= x0 && xr < x1) out[xr] = maxRGB(out[xr], s);
    }
  }
}


// Night theme: rainbow fills on black, then glitter.
KALEIDO_HOT void Renderer::renderSpanSparkle(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold,
                                             int qy) const {
  spanBody<false>(lut_[1], g, out, x0, x1, fold);
  glitter(out, x0, x1, qy, spk_[0]);
}

// Bubblegum theme: the heart-shaped pattern in pinks and pastels, then glitter.
KALEIDO_HOT void Renderer::renderSpanBubble(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold,
                                            int qy) const {
  spanBody<true>(lut_[2], g, out, x0, x1, fold);
  glitter(out, x0, x1, qy, spk_[1]);
}

}  // namespace kaleido
