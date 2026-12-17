// starfield.cpp - the starfield's line renderer, kept in IRAM on the ESP32 (STARFIELD_HOT)
#include "starfield.h"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

#ifdef STARFIELD_COUNT
extern long g_sfPixels, g_sfConv, g_sfSegLines;
#define SF_COUNT() (g_sfPixels++)
#define SF_COUNT2(a, b) (g_sfConv += (a), g_sfSegLines += (b))
#else
#define SF_COUNT() ((void)0)
#define SF_COUNT2(a, b) ((void)0)
#endif

namespace kaleido {

STARFIELD_HOT void Starfield::renderChunk(uint16_t* dst, int chunk, int worker) {
  uint32_t* const acc = acc_[worker];
  const uint16_t* const list = list_ + start_[chunk];
  const int nseg = start_[chunk + 1] - start_[chunk];
  const int ya = chunk * LINES;
  const int yb = ya + LINES < W ? ya + LINES : W;
  // background: black, or the tap's colour flash
  const uint32_t bgA = bg_[0], bgB = bg_[1];
  uint32_t r = (bgA & 0xFFFF) >> 4, gg = bgA >> 20, bb = bgB >> 4;
  r = r > 31 ? 31 : r; gg = gg > 63 ? 63 : gg; bb = bb > 31 ? 31 : bb;
  const uint16_t bgPix = rgbToPixel((r << 11) | (gg << 5) | bb);
  const uint32_t bg2 = bgPix | ((uint32_t)bgPix << 16);
  const bool bgBytes = (bgPix & 0xFF) == (bgPix >> 8);  // memset can fill it
  auto fill = [&](uint16_t* d, int n) __attribute__((always_inline)) {  // d 4 byte aligned, n even
    if (bgBytes) { memset(d, bgPix & 0xFF, n * sizeof(uint16_t)); return; }
    uint32_t* q = (uint32_t*)d;
    for (int i = 0; i < n; i += 2) *q++ = bg2;
  };
  for (int y = ya; y < yb; y++, dst += W) {
    uint64_t mask = 0;  // 8 pixel blocks of this line that were drawn into
    const float py = y + 0.5f;
    for (int k = 0; k < nseg; k++) {
      const Seg& g = segs_[list[k]];
      if (y < g.y0 || y > g.y1) continue;
      // the part of this line within the glow of the streak
      float xa = g.x0, xb = g.x1 + 1;
      const float ry = py - g.hy;
      if (g.invDyAbs > 0.f) {
        const float xc = g.hx + ry * g.slope;
        const float a = xc - g.invDyAbs, b = xc + g.invDyAbs;
        if (a > xa) xa = a;
        if (b < xb) xb = b;
      }
      int x = (int)xa, xe = (int)xb + 1;
      if (x < g.x0) x = g.x0;
      if (xe > g.x1 + 1) xe = g.x1 + 1;
      if (x >= xe) continue;
      mask |= ((2ull << ((xe - 1) >> 3)) - 1ull) & ~((1ull << (x >> 3)) - 1ull);
      // Fixed point (1/1024), stepping x one pixel at a time. A, B: offset from
      // the head times s (so A^2 + B^2 = 1024^2 * q for a dot / beyond the head).
      const float sc = g.s * 1024.f;
      const float rx = x + 0.5f - g.hx;
      int32_t A = (int32_t)(rx * sc);
      const int32_t B = (int32_t)(ry * sc), sA = (int32_t)sc;
      const uint32_t* const col = &g.col[0][0];
      // a run of pixels around a point (dot, or a streak's cap): q from A^2 + C^2
      auto cap = [&](int x0, int x1, int32_t a, int32_t c, const uint8_t* lt) __attribute__((always_inline)) {
        if (c >= 32768 || c <= -32768) return;
        const uint32_t c2 = (uint32_t)(c * c);
        for (int xx = x0; xx < x1; xx++, a += sA) {
          SF_COUNT();
          if (a >= 32768 || a <= -32768) continue;
          const uint32_t q = ((uint32_t)(a * a) + c2) >> 20;
          if (q >= 64) continue;
          const int lvl = lt[q * 16];
          if (!lvl) continue;
          uint32_t* const p = acc + 2 * xx;
          const uint32_t* const c = col + 2 * lvl;
          p[0] += c[0];
          p[1] += c[1];
        }
      };
      if (g.invLen2 == 0.f) {  // a dot
        cap(x, xe, A, B, &lut_[0][0]);
        continue;
      }
      // streak: T = position along it (1/65536, 0 = head, 65536 = tail), V = perpendicular
      // distance times s; the tail cap uses A - dx*s, B - dy*s. T is linear in x, so the span
      // splits into runs: [x, xh) one cap, [xh, xt) alongside, [xt, xe) the other cap.
      const float dx = g.dx, dy = g.dy, il = g.invLen2, nl = g.invLen * sc;
      const int32_t T = (int32_t)((rx * dx + ry * dy) * il * 65536.f);
      const int32_t sT = (int32_t)(dx * il * 65536.f);
      const int32_t V = (int32_t)((rx * dy - ry * dx) * nl);
      const int32_t sV = (int32_t)(dy * nl);
      const int32_t tA = (int32_t)(dx * sc), tB = B - (int32_t)(dy * sc);
      const int n = xe - x;
      // first i in [0, n] with T + sT * i on the far side of th (>= th going up, < th going down)
      auto cross = [&](int32_t th) __attribute__((always_inline)) -> int {
        if (sT > 0) {
          if (T >= th) return 0;
          const int32_t d = th - T;
          if (d > sT * n) return n;
          return (d + sT - 1) / sT;
        }
        if (sT < 0) {
          if (T < th) return 0;
          const int32_t d = T - th, m = -sT;
          if (d >= m * n) return n;
          return d / m + 1;
        }
        return (sT > 0 ? T >= th : T < th) ? 0 : n;
      };
      int i0, i1;  // alongside run [i0, i1)
      if (sT >= 0) { i0 = cross(0); i1 = cross(65536); }
      else         { i0 = cross(65536); i1 = cross(0); }
      if (sT == 0) {  // T constant along this line
        const bool along = (uint32_t)T < 65536u;
        i0 = along ? 0 : n;
        i1 = along ? n : n;
      }
      if (i1 < i0) i1 = i0;
      // the cap before the alongside run and the one after it
      const bool headFirst = sT > 0 || (sT == 0 && T < 0);
      if (i0 > 0) {
        if (headFirst) cap(x, x + i0, A, B, &lut_[0][0]);
        else           cap(x, x + i0, A - tA, tB, &lut_[0][15]);
      }
      if (i1 > i0) {
        int32_t t = T + sT * i0, v = V + sV * i0;
        const uint8_t* const L = &lut_[0][0];
        for (int xx = x + i0, x1 = x + i1; xx < x1; xx++, t += sT, v += sV) {
          SF_COUNT();
          const uint32_t q = (uint32_t)(v * v) >> 20;
          if (q >= 64) continue;
          const int lvl = L[q * 16 + (t >> 12)];
          if (!lvl) continue;
          uint32_t* const p = acc + 2 * xx;
          const uint32_t* const c = col + 2 * lvl;
          p[0] += c[0];
          p[1] += c[1];
        }
      }
      if (i1 < n) {
        const int32_t a = A + sA * i1;
        if (headFirst) cap(x + i1, xe, a - tA, tB, &lut_[0][15]);
        else           cap(x + i1, xe, a, B, &lut_[0][0]);
      }
    }
    // to pixels: the drawn blocks (saturated, accumulator cleared), the rest the
    // background (black, or the tap's colour flash);
    // two pixels per 32 bit store (dst is 4 byte aligned, W is even)
    SF_COUNT2(__builtin_popcountll(mask) * 8, nseg);
    if (!mask) { fill(dst, W); continue; }
    // runs of drawn blocks: zero the gap before each, convert the run
    uint64_t m = mask;
    int xz = 0;  // first pixel not yet written
    while (m) {
      const int z = __builtin_ctzll(m);
      const int o = __builtin_ctzll(~(m >> z));  // blocks in this run (< 64: W <= 512)
      m &= ~(((1ull << o) - 1ull) << z);
      const int xs = z * 8;
      const int xe = (z + o) * 8 < W ? (z + o) * 8 : W;
      if (xs > xz) fill(dst + xz, xs - xz);
      xz = xe;
      uint32_t* d = (uint32_t*)(dst + xs);
      uint32_t* p = acc + 2 * xs;
      for (int x = xs; x < xe; x += 2, p += 4) {
        const uint32_t v0 = p[0] + bgA, b0 = p[1] + bgB, v1 = p[2] + bgA, b1 = p[3] + bgB;
        p[0] = p[1] = p[2] = p[3] = 0;
        uint32_t r0 = (v0 & 0xFFFF) >> 4, g0 = v0 >> 20, c0 = b0 >> 4;
        uint32_t r1 = (v1 & 0xFFFF) >> 4, g1 = v1 >> 20, c1 = b1 >> 4;
        r0 = r0 > 31 ? 31 : r0; g0 = g0 > 63 ? 63 : g0; c0 = c0 > 31 ? 31 : c0;
        r1 = r1 > 31 ? 31 : r1; g1 = g1 > 63 ? 63 : g1; c1 = c1 > 31 ? 31 : c1;
        *d++ = (uint32_t)rgbToPixel((r0 << 11) | (g0 << 5) | c0) |
               ((uint32_t)rgbToPixel((r1 << 11) | (g1 << 5) | c1) << 16);
      }
    }
    if (xz < W) fill(dst + xz, W - xz);
  }
}

}  // namespace kaleido
