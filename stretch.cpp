// stretch.cpp - the per-pixel loop of the stretch warp.
// Kept out of the header so it can live in IRAM on the ESP32 (see STRETCH_HOT).
#include "stretch.h"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

namespace kaleido {

STRETCH_HOT void StretchWarp::renderRow(const uint16_t* quad, uint16_t* patch, int16_t* span, int row) const {
  uint16_t* out = patch + row * PATCH;
  const int Y = y0_ + row;
  span[0] = span[1] = 0;
  const float dy = (float)Y - cy_;
  const float rem = r2_ - dy * dy;
  if (rem <= 0.f) return;
  const float half = sqrtf(rem);
  int a = (int)floorf(cx_ - half) - x0_;
  int b = (int)ceilf(cx_ + half) + 1 - x0_;
  if (a < 0) a = 0;
  if (b > w_) b = w_;
  if (a >= b) return;
  span[0] = (int16_t)a;
  span[1] = (int16_t)b;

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
        if (ix > QW - 1) ix = QW - 1;
        if (iy > QW - 1) iy = QW - 1;
        out[i] = quad[iy * QW + ix];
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
      if (ix > QW - 2) { ix = QW - 2; wx = 31; }
      if (iy > QW - 2) { iy = QW - 2; wy = 31; }
      const uint16_t* p = quad + iy * QW + ix;
      const uint32_t c00 = spread(p[0]), c01 = spread(p[1]);
      const uint32_t c10 = spread(p[QW]), c11 = spread(p[QW + 1]);
      const uint32_t top = ((c00 * (32 - wx) + c01 * wx) >> 5) & MASK;
      const uint32_t bot = ((c10 * (32 - wx) + c11 * wx) >> 5) & MASK;
      const uint32_t c   = ((top * (32 - wy) + bot * wy) >> 5) & MASK;
      out[i] = (uint16_t)(c | (c >> 16));
    }
  }
}

}  // namespace kaleido
