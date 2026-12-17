// reaction.h - reaction-diffusion mode (portable, no Arduino dependencies)
//
// A Gray-Scott reaction-diffusion simulation: two chemicals, U and V, spread
// out and react (U + 2V -> 3V, V slowly dies, U is slowly fed back in). Seeds
// of V grow, split and curl into coral, worm, maze and spot patterns.
//
// Every so often (timed in simulation steps) a new generation starts: a dark ring sweeps out from
// the centre, dissolving the old pattern, and a new one (different feed/kill
// rates, different colours) grows in behind it, like the ring wipe of the
// kaleidoscope's symmetry changes.
//
// How it stays fast at full resolution:
//   * The simulation has the same mirror symmetry as the kaleidoscope: it runs
//     on one quadrant, with mirror (zero-flux) edges along the X and Y axes,
//     which is exactly the full-screen simulation with mirrored contents. The
//     display mirrors the quadrant as usual.
//   * The grid is coarser than the screen (one cell = CELL x CELL pixels:
//     120x120 cells for the LCD's 240x240 quadrant, 78x78 for the AMOLED,
//     whose grid sits in PSRAM and must mostly fit the 32 KB data cache) and
//     only covers the round screen. Each pixel is a bilinear blend of the V
//     field; the colour comes from a 1024-entry palette LUT, so the outlines
//     (palette bands) stay sharp at full resolution.
//   * U and V are 14-bit fixed point, packed into one 32-bit word per cell
//     (U low, V high), so the four neighbours of both chemicals are summed
//     with three adds.
//   * The grid is updated in place, row by row, keeping the old copy of the
//     previous and current row in a small buffer, so the grid itself is only
//     stored once (~58 KB on the LCD, 25 KB on the AMOLED). The rows are split into bands that both cores take
//     from a shared counter; the rows on band edges are saved before each
//     step (beginStep()).
//   * Several simulation steps run per frame. The firmware adapts the step
//     count to the time left in the frame, so the frame rate never drops.
//
// Touch (see wisp.ino): a finger drops V where it touches, so drawing on the
// screen leaves trails that grow into the pattern.
//
// Threading: per frame, call prepare(), then paint() as needed, then for each
// step beginStep() once and stepBand() for every band (from any core, each
// band once). preparePalette() slices may run on any core after prepare().
// Then renderRowRange() for the rows (from any core). The phases must not overlap.
#pragma once
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize("O2")
#endif
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "board_select.h"

// Grid cell size in pixels (2 or 3; any size >= 2 works).
#ifndef WISP_RD_CELL
#if defined(WISP_BOARD_AMOLED175)
#define WISP_RD_CELL 3
#else
#define WISP_RD_CELL 2
#endif
#endif

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define REACTION_HOT __attribute__((noinline)) IRAM_ATTR
#else
#define REACTION_HOT
#endif

namespace kaleido {

class Reaction {
 public:
  static constexpr int QW      = WISP_QW;       // quadrant width/height (px)
  static constexpr int CELL    = WISP_RD_CELL;  // one cell = CELL x CELL px
  static constexpr int N       = (QW + CELL - 1) / CELL;  // grid cells per side
  static constexpr int S       = N + 1;         // grid row stride (column N and row N: outside the circle)
  static constexpr int NBANDS  = 6;             // row bands per step (shared out between the cores)
  static constexpr int WORKERS = 2;             // threads that may call stepBand() at once
  static constexpr int LUTN    = 1024;
  static constexpr int32_t ONE = 16384;         // 1.0 in the 14-bit fixed point
  static constexpr int32_t TOP = ONE - 1;       // largest stored value (keeps the packed sums from carrying)

  // ---- tuning ----
  float diffU = 0.20f, diffV = 0.10f;  // diffusion per step (5-point Laplacian; keep diffU <= 0.25)
  // The generation cycle is timed in simulation steps, not seconds, so the
  // ring and the growth behind it keep in step however many steps per frame
  // the board manages (touch energy still speeds it up).
  float waveStepsPerCell = 40.f;    // steps per cell of radius for the dissolving ring to reach the rim
  float settleSteps  = 2500.f;  // then this long before the next generation starts
  float killWidth    = 6.f;     // cells: width of the dissolving ring
  float seedSteps    = 250.f;   // while the ring travels, a few seeds are dropped behind it this often
  float brushRadius  = WISP_PX(10.f);  // px: finger brush radius
  float quietLevel   = 0.004f; // mean V below this counts as "died out" ...
  float quietSeconds = 1.5f;   // ... for this long, then new seeds are dropped

  // Allocates the grid (~60 KB). `alloc` picks the memory.
  bool begin(void* (*alloc)(size_t bytes)) {
    // cells inside the circle (plus a margin) are simulated
    int total = 0;
    for (int y = 0; y < N; y++) {
      int n = 0;
      for (int x = 0; x < N; x++) {
        const float cx = CELL * (x + 0.5f), cy = CELL * (y + 0.5f), r = QW + 2.f * CELL;
        if (cx * cx + cy * cy < r * r) n = x + 1;
      }
      simLen_[y] = (uint8_t)n;
      total += n;
    }
    cells_ = total;
    // bands of roughly equal work
    int acc = 0, b = 1;
    bandStart_[0] = 0;
    for (int y = 0; y < N && b < NBANDS; y++) {
      acc += simLen_[y];
      if (acc * NBANDS >= total * b) bandStart_[b++] = y + 1;
    }
    while (b < NBANDS) bandStart_[b++] = N;
    bandStart_[NBANDS] = N;

    grid_ = (uint32_t*)alloc((size_t)S * S * sizeof(uint32_t));
    // small, hot buffers: saved band-edge rows, per-worker row copies, rates, two palettes
    const size_t rows = (size_t)(2 * NBANDS + 2 * WORKERS) * ROWW;
    hot_ = (uint32_t*)alloc((rows + R2N) * sizeof(uint32_t) + 2 * LUTN * sizeof(uint16_t) + 2 * QW);
    if (!grid_ || !hot_) return false;
    above_ = hot_;
    below_ = hot_ + NBANDS * ROWW;
    tmp_   = hot_ + 2 * NBANDS * ROWW;
    rate_  = hot_ + rows;
    lut_[0] = (uint16_t*)(hot_ + rows + R2N);
    lut_[1] = lut_[0] + LUTN;
    memset(lut_[0], 0, 2 * LUTN * sizeof(uint16_t));
    // pixel column -> left grid column (+1) and bilinear weight (see renderRowRange())
    colI_ = (uint8_t*)(lut_[1] + LUTN);
    colW_ = colI_ + QW;
    for (int px = 0; px < QW; px++) {
      int i, w;
      blendPos(px, i, w);
      colI_[px] = (uint8_t)(i + 1);
      colW_[px] = (uint8_t)w;
    }
    reset(1);
    return true;
  }

  // Starts over: everything at rest (U = 1, V = 0) and a first generation
  // growing out from the centre.
  void reset(uint32_t seed) {
    for (int i = 0; i < S * S; i++) grid_[i] = (uint32_t)TOP;
    rng_ = seed * 2654435761u + 0x9E3779B9u;
    if (!rng_) rng_ = 1;
    gen_ = (int)(rand32() % 64);  // start somewhere different each time
    age_ = 0.f;
    seedT_ = 0.f;
    quiet_ = 0.f;
    lastT_ = -1.0;
    drop(0.f, 0.f, 6.f, 1.f);
    for (int i = 0; i < 2; i++) builtPal_[i] = -1;
  }

  // Per frame, before the steps. t = shape clock (seconds; touch makes it run
  // faster), dt = real frame time. Advances the generation cycle, sets the
  // feed/kill rate per radius and drops seeds.
  void prepare(double t, float dt) {
    // how fast the shape clock runs (1 when calm): scales the cycle's step clock
    const float d = lastT_ < 0.0 ? 0.f : (float)(t - lastT_);
    lastT_ = t;
    speed_ = dt > 0.f ? d / dt : 1.f;
    if (!(speed_ >= 0.f)) speed_ = 0.f;
    if (speed_ > 4.f) speed_ = 4.f;
    const float waveLen = waveStepsPerCell * N;
    if (age_ >= waveLen + settleSteps) {  // next generation: the ring starts from the centre
      age_ = 0.f;
      seedT_ = 0.f;
      gen_++;
      drop(0.f, 0.f, 6.f, 1.f);
    }
    // the dissolving ring: rw = its outer edge (cells); inside it the new
    // generation's rates, outside the old one's
    const float reach = (float)N + killWidth + 4.f;
    waving_ = age_ < waveLen;
    rw_ = waving_ ? reach * age_ / waveLen : 1e9f;
    if (waving_) {
      if (age_ - seedT_ >= seedSteps) {  // keep the new pattern close behind the ring
        seedT_ = age_;
        const float r = rw_ - killWidth - 6.f;
        if (r > 4.f)
          for (int i = 0; i < 3; i++) {
            const float a = rand01() * 1.5707963f;
            drop(r * cosf(a), r * sinf(a), 2.5f, 1.f);
          }
      }
    }
    const Preset& pn = PRESETS[gen_ % NPRESET];
    const Preset& po = PRESETS[(gen_ + NPRESET - 1) % NPRESET];
    const Preset  pk = {0.025f, 0.100f};  // dissolves V within a few dozen steps
    for (int i = 0; i < R2N; i++) {
      const float r = sqrtf((i + 0.5f) * (1 << R2SHIFT));
      const float wNew = 1.f - smooth((r - (rw_ - killWidth)) * 0.5f + 0.5f);
      const float wOld = smooth((r - rw_) * 0.5f + 0.5f);
      const float wKill = 1.f - wNew - wOld;
      const float F = pn.F * wNew + po.F * wOld + pk.F * wKill;
      const float k = pn.k * wNew + po.k * wOld + pk.k * wKill;
      rate_[i] = (uint32_t)(F * 65536.f + 0.5f) | ((uint32_t)((F + k) * 65536.f + 0.5f) << 16);
    }
    DU_ = (int32_t)(diffU * 1024.f + 0.5f);
    DV_ = (int32_t)(diffV * 1024.f + 0.5f);
    // palettes: slot gen & 1 = this generation, the other the previous one
    for (int s = 0; s < 2; s++) {
      const int want = (gen_ & 1) == s ? gen_ : gen_ - 1;
      buildPal_[s] = builtPal_[s] != want;
      builtPal_[s] = want;
    }
    // died out (e.g. a preset that only keeps spots alive): drop new seeds
    int64_t sum = 0;
    for (int bnd = 0; bnd < NBANDS; bnd++) sum += bandSum_[bnd];
    const float mean = (float)sum / ((float)cells_ * ONE);
    quiet_ = mean < quietLevel ? quiet_ + dt : 0.f;
    if (quiet_ > quietSeconds) { seedRandom(5); quiet_ = 0.f; }
  }

  // Drops V along the finger's path, from screen point (x0, y0) to (x1, y1)
  // (screen pixels). Mirrored, like everything else.
  void paint(float x0, float y0, float x1, float y1) {
    const float c = WISP_SCREEN * 0.5f;
    const float dx = x1 - x0, dy = y1 - y0;
    const float len = sqrtf(dx * dx + dy * dy);
    const float step = brushRadius * 0.4f;
    const int   n = len > step ? (int)(len / step) : 0;
    for (int i = 0; i <= n; i++) {
      const float k = n ? (float)i / n : 1.f;
      drop(fabsf(x0 + dx * k - c) / CELL, fabsf(y0 + dy * k - c) / CELL, brushRadius / CELL, 0.8f);
    }
  }

  // Before each step's bands (single thread).
  void beginStep() {
    age_ += speed_;
    // zero-flux rim: each cell just outside the circle copies the cell inside
    // it, one row up (the right-hand neighbour is handled in stepBand())
    for (int y = 1; y <= N; y++) {
      const int a = y < N ? simLen_[y] : 0, b = simLen_[y - 1];
      uint32_t* row = grid_ + y * S;
      for (int x = a; x < b; x++) row[x] = row[x - S];
    }
    // save the rows on band edges
    for (int b = 1; b < NBANDS; b++) {
      const int y = bandStart_[b];
      if (y <= 0 || y >= N) continue;
      if (y < bandStart_[b + 1])   // band b reads the row above it
        memcpy(above_ + b * ROWW, grid_ + (y - 1) * S, (size_t)(simLen_[y] + 1) * sizeof(uint32_t));
      if (bandStart_[b - 1] < y)   // band b-1 reads the row below it
        memcpy(below_ + (b - 1) * ROWW, grid_ + y * S, (size_t)(simLen_[y - 1] + 1) * sizeof(uint32_t));
    }
  }

  // One simulation step for band `band` (0..NBANDS-1). `worker` (0..WORKERS-1)
  // picks the row buffers: threads running at the same time need different ones.
  REACTION_HOT void stepBand(int band, int worker);

  // Builds entries [i0, i1) of the palettes that changed in prepare().
  void preparePalette(int i0 = 0, int i1 = LUTN);

  // Renders pixels [xa, xb) of quadrant row qy into quad[quadRow(qy) ..].
  REACTION_HOT void renderRowRange(uint16_t* quad, int qy, int xa, int xb) const;

  int generation() const { return gen_; }

 private:
  static constexpr int ROWW = S + 2;  // row buffer width (1 cell of padding at the front)
  static constexpr int D    = 2 * CELL;  // bilinear weights are in units of 1/D
  // Pixel p (centre p + 0.5) samples the grid at (p + 0.5) / CELL - 0.5 =
  // i + w / D: cells i and i + 1 with weights D - w and w (i may be -1, the
  // mirror of cell 0).
  static void blendPos(int p, int& i, int& w) {
    const int q = 2 * p + 1 - CELL;
    i = q >= 0 ? q / D : -1;
    w = q - i * D;
  }
  // feed/kill rates by squared radius: rate_[(x(x+1) + y(y+1)) >> R2SHIFT]
  static constexpr int R2SHIFT = 5;
  static constexpr int R2N = ((2 * N * (N + 1)) >> R2SHIFT) + 2;
  struct Preset { float F, k; };
  // feed/kill pairs (Pearson / Sims), one per generation in turn
  static constexpr int NPRESET = 5;
  static constexpr Preset PRESETS[NPRESET] = {
    {0.0545f, 0.0620f},  // coral
    {0.0367f, 0.0649f},  // mitosis (spots that divide)
    {0.0300f, 0.0565f},  // labyrinth
    {0.0460f, 0.0630f},  // worms
    {0.0260f, 0.0550f},  // spots and loops
  };

  static float smooth(float x) {
    if (x <= 0.f) return 0.f;
    if (x >= 1.f) return 1.f;
    return x * x * (3.f - 2.f * x);
  }
  uint32_t rand32() {
    rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
    return rng_;
  }
  float rand01() { return (rand32() >> 8) * (1.f / 16777216.f); }

  // A soft disc of V (and less U) at cell coordinates (cx, cy), radius r cells.
  void drop(float cx, float cy, float r, float strength) {
    // cell i spans [i, i + 1) in these units
    const int y0 = (int)floorf(cy - r - 0.5f), y1 = (int)ceilf(cy + r - 0.5f);
    const int x0 = (int)floorf(cx - r - 0.5f), x1 = (int)ceilf(cx + r - 0.5f);
    for (int y = y0 < 0 ? 0 : y0; y <= y1 && y < N; y++) {
      const int n = simLen_[y];
      for (int x = x0 < 0 ? 0 : x0; x <= x1 && x < n; x++) {
        const float ex = x + 0.5f - cx, ey = y + 0.5f - cy;
        float w = 1.f - (ex * ex + ey * ey) / (r * r);
        if (w <= 0.f) continue;
        w = (w > 0.5f ? 1.f : w * 2.f) * strength;
        uint32_t& c = grid_[y * S + x];
        int32_t u = (int32_t)(c & 0xFFFF), v = (int32_t)(c >> 16);
        const int32_t vt = (int32_t)(w * 0.30f * ONE), ut = (int32_t)(ONE - w * 0.50f * ONE);
        if (v < vt) v = vt;
        if (u > ut) u = ut;
        c = (uint32_t)u | ((uint32_t)v << 16);
      }
    }
  }
  void seedRandom(int count) {
    for (int i = 0; i < count; i++) {
      const float r = (0.15f + 0.75f * sqrtf(rand01())) * N;
      const float a = rand01() * 1.5707963f;
      drop(r * cosf(a), r * sinf(a), 2.5f + 3.f * rand01(), 1.f);
    }
  }

  void buildColor(int pal, float h, float* c) const;

  uint32_t* grid_ = nullptr;      // S x S cells: U (low 16 bits) | V (high 16 bits)
  uint32_t* hot_ = nullptr;
  uint32_t* above_ = nullptr;     // per band: old copy of the row above its first row
  uint32_t* below_ = nullptr;     // per band: old copy of the row below its last row
  uint32_t* tmp_ = nullptr;       // per worker: two row copies
  uint32_t* rate_ = nullptr;      // R2N entries: F (low 16 bits) | F + k (high 16 bits), Q16
  uint16_t* lut_[2] = {nullptr, nullptr};  // palettes of even / odd generations
  uint8_t*  colI_ = nullptr;      // QW: left grid column + 1 per pixel column
  uint8_t*  colW_ = nullptr;      // QW: its right neighbour's weight (of D)
  int       builtPal_[2] = {-1, -1};       // generation each palette slot holds
  bool      buildPal_[2] = {true, true};   // rebuild this frame
  int       bandStart_[NBANDS + 1];
  int32_t   bandSum_[NBANDS] = {};  // sum of V per band (last step)
  uint8_t   simLen_[N];
  int       cells_ = 0;
  int32_t   DU_ = 0, DV_ = 0;
  uint32_t  rng_ = 1;
  int       gen_ = 0;
  float     age_ = 0.f, seedT_ = 0.f, quiet_ = 0.f, rw_ = 1e9f, speed_ = 1.f;  // age_, seedT_: steps
  bool      waving_ = false;
  double    lastT_ = -1.0;
};

}  // namespace kaleido

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
