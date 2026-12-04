// kaleido.cpp - the per-pixel inner loop of the kaleidoscope renderer.
// Kept out of the header so it can live in IRAM on the ESP32 (see KALEIDO_HOT).
#include "kaleido.h"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

namespace kaleido {

KALEIDO_HOT void Renderer::renderSpan(const uint32_t* g, uint16_t* out, int x0, int x1, uint32_t fold) const {
  const int16_t*  S   = sinT_;
  const int32_t w1 = w1_, w2 = w2_, w3 = w3_, dens = density_, off = lutOffset_;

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
    const int32_t s3 = KS(re[3] + ((u[3] * E) >> 11) + (((s1 + s2) * w3) >> 12));
#undef KS
    const int32_t f = s0 + s1 + s2 + (s3 >> 1);  // about +-14k
    out[x] = lut_[(((f * dens) >> 12) + off) & (LUTN - 1)];
  }
}

}  // namespace kaleido
