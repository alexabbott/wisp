// reaction.cpp - the hot loops of the reaction-diffusion mode (simulation step
// and pixel loop), kept in IRAM on the ESP32 (see REACTION_HOT), plus its palettes.
#include "reaction.h"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

namespace kaleido {

constexpr Reaction::Preset Reaction::PRESETS[];

// One Gray-Scott step (dt = 1) over the band's rows, in place:
//   U += Du*lap(U) - U*V*V + F*(1 - U)
//   V += Dv*lap(V) + U*V*V - (F + k)*V
// The old copy of the current row (with the mirror cell at x = -1) and of the
// previous row are kept in this worker's row buffers; the rows just outside
// the band come from the copies saved by beginStep().
REACTION_HOT void Reaction::stepBand(int band, int worker) {
  const int ya = bandStart_[band], yb = bandStart_[band + 1];
  if (ya >= yb) { bandSum_[band] = 0; return; }
  uint32_t* bufA = tmp_ + (2 * worker) * ROWW + 1;
  uint32_t* bufB = tmp_ + (2 * worker + 1) * ROWW + 1;
  const int32_t DU = DU_, DV = DV_;
  const uint32_t* rate = rate_;
  const uint32_t* prev = nullptr;
  int32_t sum = 0;
  for (int y = ya; y < yb; y++) {
    const int n = simLen_[y];
    uint32_t* row = grid_ + y * S;
    uint32_t* cur = bufA;
    memcpy(cur, row, (size_t)(n + 1) * sizeof(uint32_t));  // + the cell after the row (at rest or simulated)
    cur[-1] = cur[0];                                       // mirror edge along the Y axis
    cur[n]  = cur[n - 1];                                   // zero-flux rim
    const int32_t yy = y * (y + 1);
    if (y == ya) prev = ya == 0 ? cur : above_ + band * ROWW;  // row 0: mirror edge along the X axis
    const uint32_t* down = (y == yb - 1 && yb < N) ? below_ + band * ROWW : row + S;
    for (int x = 0; x < n; x++) {
      const uint32_t c = cur[x];
      // both chemicals' neighbour sums at once (16-bit halves never carry)
      const uint32_t s = cur[x - 1] + cur[x + 1] + prev[x] + down[x];
      const int32_t u = (int32_t)(c & 0xFFFF), v = (int32_t)(c >> 16);
      const int32_t lu = (int32_t)(s & 0xFFFF) - 4 * u;
      const int32_t lv = (int32_t)(s >> 16) - 4 * v;
      const int32_t uvv = (((u * v) >> 14) * v) >> 14;
      const uint32_t fr = rate[(x * (x + 1) + yy) >> R2SHIFT];
      const int32_t F = (int32_t)(fr & 0xFFFF), FK = (int32_t)(fr >> 16);
      int32_t nu = u + ((lu * DU + 512) >> 10) - uvv + ((F * (ONE - u)) >> 16);
      int32_t nv = v + ((lv * DV + 512) >> 10) + uvv - ((FK * v) >> 16);
      nu = nu < 0 ? 0 : (nu > TOP ? TOP : nu);
      nv = nv < 0 ? 0 : (nv > TOP ? TOP : nv);
      row[x] = (uint32_t)nu | ((uint32_t)nv << 16);
      sum += nv;
    }
    prev = cur;
    bufA = bufB;
    bufB = cur;
  }
  bandSum_[band] = sum;
}

// Pixel (px, py) samples V at grid position ((px - 0.5) / 2, (py - 0.5) / 2):
// with the grid at half resolution the bilinear weights are always 1/4 and
// 3/4, so each row first blends two grid rows (1:3 or 3:1), then each pixel
// two neighbouring cells. The sum is 16 * V, which indexes the palette.
// Pixels [xa, xb) of one row: t[k] = the row-blended V of column k - 1 (scaled
// by D), ci/cw = the per-pixel left column (+1) and weight.
static inline void rdPixels(uint16_t* out, const int32_t* t, const uint8_t* ci, const uint8_t* cw,
                            const uint16_t* L, int xa, int xb, int32_t D) {
  // index = V / 8 (the LUT covers V in 0..0.5); the sum is D * D * V
  const int32_t mul = (131072 + 4 * D * D) / (8 * D * D);
  constexpr int M = Reaction::LUTN - 1;
  for (int px = xa; px < xb; px++) {
    const int i = ci[px];
    const int32_t w = cw[px];
    const int32_t s = t[i] * (D - w) + t[i + 1] * w;
    const int32_t k = (s * mul) >> 17;
    out[px] = L[k > M ? M : k];
  }
}

// Each pixel is a bilinear blend of V (rows first, then columns; see
// blendPos()), looked up in the palette.
REACTION_HOT void Reaction::renderRowRange(uint16_t* quad, int qy, int xa, int xb) const {
  if (xa >= xb) return;
  int j, wy;
  blendPos(qy, j, wy);
  const uint32_t* ra = grid_ + (j < 0 ? 0 : j) * S;  // row -1 mirrors row 0
  const uint32_t* rb = grid_ + (j + 1) * S;
  const int32_t wa = D - wy, wb = wy;
  // t[k] = column k - 1 (t[0]: column -1, the mirror of column 0)
  int32_t t[N + 3];
  const int ka = colI_[xa], kb = colI_[xb - 1] + 1;
  for (int k = ka < 1 ? 1 : ka; k <= kb; k++)
    t[k] = (int32_t)(ra[k - 1] >> 16) * wa + (int32_t)(rb[k - 1] >> 16) * wb;
  t[0] = t[1];
  uint16_t* out = quad + quadRow(qy);
  const uint16_t* Lnew = lut_[gen_ & 1];
  if (!waving_) { rdPixels(out, t, colI_, colW_, Lnew, xa, xb, D); return; }
  // while the ring travels: the new palette inside its middle, the old outside
  const float rs = CELL * (rw_ - killWidth * 0.5f), fy = qy + 0.5f;
  int xs = xa;
  if (rs > fy) {
    xs = (int)ceilf(sqrtf(rs * rs - fy * fy) - 0.5f);
    if (xs < xa) xs = xa;
    if (xs > xb) xs = xb;
  }
  rdPixels(out, t, colI_, colW_, Lnew, xa, xs, D);
  rdPixels(out, t, colI_, colW_, lut_[(gen_ + 1) & 1], xs, xb, D);
}

// ---- palettes ----
namespace {
struct RdPal { float bg[3], glow[3], ink[3], fill[3], core[3]; };
const RdPal RD_PALETTES[] = {
  // bg             glow              ink            fill             core
  {{  4, 12, 30}, {  0,150,190}, {  0, 18, 40}, {  0,195,170}, {225,255,240}},  // deep sea
  {{252,250,240}, {255,205,120}, { 90, 10, 30}, {235, 50,110}, {255,215,120}},  // hot pink on cream
  {{ 18,  4,  8}, {200, 60, 10}, { 40,  0,  0}, {245, 95, 25}, {255,240,160}},  // embers
  {{248,252,255}, {175,210,255}, { 10, 20, 70}, { 40, 95,225}, {170,230,255}},  // royal blue on white
  {{ 20,  6, 32}, {170, 70,220}, { 30,  0, 50}, {230, 80,200}, {255,215,250}},  // orchid
  {{246,248,228}, {205,232,150}, { 20, 42, 12}, { 85,170, 45}, {230,250,150}},  // moss
};
constexpr int NRDPAL = sizeof(RD_PALETTES) / sizeof(RD_PALETTES[0]);

inline float smoothStep(float x) {
  if (x <= 0.f) return 0.f;
  if (x >= 1.f) return 1.f;
  return x * x * (3.f - 2.f * x);
}
inline void mix3(float* c, const float* d, float w) {
  for (int k = 0; k < 3; k++) c[k] += (d[k] - c[k]) * w;
}
inline uint16_t pack565(const float* c) {
  int r = (int)(c[0] + 0.5f), g = (int)(c[1] + 0.5f), b = (int)(c[2] + 0.5f);
  r = r < 0 ? 0 : r > 255 ? 255 : r;
  g = g < 0 ? 0 : g > 255 ? 255 : g;
  b = b < 0 ? 0 : b > 255 ? 255 : b;
  return rgbToPixel(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
}  // namespace

// h = 2V (0..1 across the LUT). Low V is background, with a soft glow rising
// towards the edge of each blob, then a crisp dark outline, then the blob's
// fill, brightening to the core colour where V peaks (so blobs look rounded).
void Reaction::buildColor(int pal, float h, float* c) const {
  const RdPal& P = RD_PALETTES[((pal % NRDPAL) + NRDPAL) % NRDPAL];
  for (int k = 0; k < 3; k++) c[k] = P.bg[k];
  mix3(c, P.glow, smoothStep((h - 0.06f) / 0.17f));
  float body[3] = {P.fill[0], P.fill[1], P.fill[2]};
  mix3(body, P.core, smoothStep((h - 0.40f) / 0.42f));
  mix3(c, body, smoothStep((h - 0.300f) / 0.018f));
  const float ink = smoothStep((h - 0.235f) / 0.018f) * (1.f - smoothStep((h - 0.300f) / 0.018f));
  mix3(c, P.ink, ink);
}

void Reaction::preparePalette(int i0, int i1) {
  if (i1 > LUTN) i1 = LUTN;
  for (int s = 0; s < 2; s++) {
    if (!buildPal_[s]) continue;
    for (int i = i0; i < i1; i++) {
      float c[3];
      buildColor(builtPal_[s], (i + 0.5f) / LUTN, c);
      lut_[s][i] = pack565(c);
    }
  }
}

}  // namespace kaleido
