// stretch.cpp - the per-pixel loop of the stretch warp.
// Kept out of the header so it can live in IRAM on the ESP32 (see STRETCH_HOT).
#include "stretch.h"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

namespace kaleido {

// (inlined into renderRow, so it lives in IRAM too)
template <bool CLAMP>
inline void StretchWarp::warpSpan(const uint16_t* quad, uint16_t* out, int row, int a, int b) const {
  const int m  = row / G;
  const int fy = row - m * G;
  const int32_t* n0 = &node_[m][0][0];
  const int32_t* n1 = &node_[m + 1][0][0];
  constexpr int32_t C = QW * 256 - 128;  // screen centre in Q8 (pixel centres at .0)
  for (int i = a; i < b;) {
    const int k  = i / G;
    const int ie = (k + 1) * G < b ? (k + 1) * G : b;
    // node values at this row, at the cell's left and right edges (Q8 screen px)
    const int32_t sx0 = n0[2 * k]     + (((n1[2 * k]     - n0[2 * k])     * fy) >> 3);
    const int32_t sy0 = n0[2 * k + 1] + (((n1[2 * k + 1] - n0[2 * k + 1]) * fy) >> 3);
    const int32_t sx1 = n0[2 * k + 2] + (((n1[2 * k + 2] - n0[2 * k + 2]) * fy) >> 3);
    const int32_t sy1 = n0[2 * k + 3] + (((n1[2 * k + 3] - n0[2 * k + 3]) * fy) >> 3);
    const int32_t ddx = (sx1 - sx0) >> 3, ddy = (sy1 - sy0) >> 3;
    const int fx0 = i - k * G;
    int32_t sx = sx0 + ddx * fx0, sy = sy0 + ddy * fx0;
    // Where the cell is barely stretched (within ~20% of 1:1) nearest-pixel
    // sampling looks the same and costs a third; filter only the real stretch.
    const int32_t vx = (n1[2 * k] - n0[2 * k]) >> 3, vy = (n1[2 * k + 1] - n0[2 * k + 1]) >> 3;
    if ((uint32_t)(ddx - 256 + 48) <= 96u && (uint32_t)(ddy + 48) <= 96u &&
        (uint32_t)(vx + 48) <= 96u && (uint32_t)(vy - 256 + 48) <= 96u) {
      for (; i < ie; i++, sx += ddx, sy += ddy) {
        int32_t u = sx - C, v = sy - C;
        u = (u < 0 ? -u : u);  // nearest quadrant pixel = (|u| - 128 + 128) >> 8
        v = (v < 0 ? -v : v);
        int ix = u >> 8, iy = v >> 8;
        if (CLAMP) {
          if (ix > QW - 1) ix = QW - 1;
          if (iy > QW - 1) iy = QW - 1;
        }
#if WISP_PACKED_QUAD
        {  // packed rows: past the row's end is the black pad
          const uint32_t rw = quadlayout::g_row[iy];
          const int len = (int)(rw >> 24);
          out[i] = quad[(rw & 0xFFFFFF) + (!CLAMP || ix < len ? ix : len)];
        }
#else
        out[i] = quad[iy * QS + ix];
#endif
      }
      continue;
    }
    for (; i < ie; i++, sx += ddx, sy += ddy) {
      // screen position -> mirrored quadrant position
      int32_t u = sx - C, v = sy - C;
      u = (u < 0 ? -u : u) - 128;
      v = (v < 0 ? -v : v) - 128;
      if (u < 0) u = 0;
      if (v < 0) v = 0;
      int ix = u >> 8, iy = v >> 8;
      uint32_t wx = (u >> 3) & 31, wy = (v >> 3) & 31;
      if (CLAMP) {
        if (ix > QW - 2) { ix = QW - 2; wx = 31; }
        if (iy > QW - 2) { iy = QW - 2; wy = 31; }
      }
#if WISP_PACKED_QUAD
      const uint32_t r0 = quadlayout::g_row[iy], r1 = quadlayout::g_row[iy + 1];
      const int l0 = (int)(r0 >> 24), l1 = (int)(r1 >> 24);
      const uint16_t* p0 = quad + (r0 & 0xFFFFFF);
      const uint16_t* p1 = quad + (r1 & 0xFFFFFF);
      const int ix1 = ix + 1;
      uint32_t c00, c01, c10, c11;
      if (CLAMP) {
        c00 = spread(p0[ix < l0 ? ix : l0]); c01 = spread(p0[ix1 < l0 ? ix1 : l0]);
        c10 = spread(p1[ix < l1 ? ix : l1]); c11 = spread(p1[ix1 < l1 ? ix1 : l1]);
      } else {
        c00 = spread(p0[ix]); c01 = spread(p0[ix1]); c10 = spread(p1[ix]); c11 = spread(p1[ix1]);
      }
#else
      const uint16_t* p = quad + iy * QS + ix;
      const uint32_t c00 = spread(p[0]), c01 = spread(p[1]);
      const uint32_t c10 = spread(p[QS]), c11 = spread(p[QS + 1]);
#endif
      const uint32_t top = ((c00 * (32 - wx) + c01 * wx) >> 5) & MASK;
      const uint32_t bot = ((c10 * (32 - wx) + c11 * wx) >> 5) & MASK;
      const uint32_t c   = ((top * (32 - wy) + bot * wy) >> 5) & MASK;
      out[i] = unspread(c);
    }
  }
}

STRETCH_HOT void StretchWarp::renderRow(const uint16_t* quad, uint16_t* patch, int16_t* span, int row) const {
  span[0] = span[1] = 0;
  // the row's part of the ellipse: ka*dx^2 + kb*dy*dx + kc*dy^2 <= edge
  const float dy = (float)(y0_ + row) - cy_;
  const float b = kb_ * dy, c = kc_ * dy * dy - edge_;
  const float disc = b * b - 4.f * ka_ * c;
  if (disc <= 0.f) return;
  const float r = sqrtf(disc), inv = 0.5f / ka_;
  const float xl = cx_ + (-b - r) * inv, xr = cx_ + (-b + r) * inv;
  int a = (int)xl - x0_;  // xl >= x0_ - 1, so truncation is fine
  int e = (int)xr + 2 - x0_;
  if (a < 0) a = 0;
  if (e > w_) e = w_;
  if (a >= e) return;
  span[0] = (int16_t)a;
  span[1] = (int16_t)e;
  uint16_t* out = patch + row * PATCH;
  if (inside_) warpSpan<false>(quad, out, row, a, e);
  else         warpSpan<true>(quad, out, row, a, e);
}

}  // namespace kaleido
