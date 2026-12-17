// starfield.h - hyperspace starfield mode (portable, no Arduino dependencies)
//
// A few hundred glowing stars fly towards the viewer out of the depths. Each
// star is drawn as a streak from where it is now back along its recent motion,
// with a soft halo, a whiter core and a tail that fades out. Stars change
// colour over time and pulse at their own rates.
//
//   * Touch: the finger is a gentle gravity well. Stars bend towards it and
//     swirl around it; rubbing (touch energy) speeds the flight up a little,
//     with longer streaks.
//   * Tap (burst()): a supernova at the tap (a white flash bursting into
//     sparks), a shockwave ring racing out from it that flings the stars
//     outwards and lights them up as it passes, and a flash of colour over
//     the whole background that fades away.
//   * Tilt support is built in (prepare()'s gx, gy) but off: tiltAccel = 0.
//
// Unlike the other modes this one is not mirrored: it renders the whole screen,
// in chunks of full screen lines (board::streamAcquire()), shortly before the
// display needs them, so no full frame buffer is ever stored.
//
// How it stays fast:
//   * Per frame, prepare() moves the stars and turns each one into a segment
//     (head, tail, glow radius, a 16-step colour ramp from halo to white core),
//     sorted into the 16-line chunks it touches.
//   * renderChunk() works line by line: for every segment crossing the line it
//     only visits the few pixels within its glow (an exact span along the
//     streak), adds the colour into a per-line accumulator (two 32-bit words per
//     pixel: red | green << 16, and blue, so overlaps simply add up), then
//     converts the touched part of the line to RGB565 with saturation and
//     clears it. The rest of the line is plain black.
//   * Chunks are shared by both cores (renderChunk() is thread safe per worker).
//   * prepare() can be split over both cores too (moveStars / buildSegments).
//   * pixelBudget: when a frame would draw too many glow pixels (long streaks
//     while rubbing), the streaks get thinner, then shorter, to hold 60 fps.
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

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define STARFIELD_HOT __attribute__((noinline)) IRAM_ATTR
#else
#define STARFIELD_HOT
#endif

namespace kaleido {

class Starfield {
 public:
  static constexpr int W = WISP_SCREEN;          // screen width = height
  static constexpr int LINES = 16;               // lines per chunk (matches board::STREAM_LINES)
  static constexpr int CHUNKS = (W + LINES - 1) / LINES;
  static constexpr int MAXSTARS = 600;
  static constexpr int LEVELS = 16;              // colour ramp steps (halo .. core)
  static constexpr int LISTCAP = 6144;           // segment-in-chunk entries
  static constexpr int MAXSHOCKS = 4;            // shockwaves (and supernovas) at once
  static constexpr int NSPARK = 48;              // supernova sparks (shared)
  static constexpr int SPECIAL = MAXSTARS - MAXSHOCKS - NSPARK;  // their segments (stars are capped below)

  // ---- tuning ----
  int   count       = 420;      // stars
  float zNear       = 0.06f;    // stars closer than this are recycled (depth units; far = 1)
  float cruise      = 0.30f;    // forward speed (depth units / s)
  float boost       = 0.8f;     // forward speed up to (1 + boost)x with full touch energy
  float launchBoost = 7.0f;     // extra speed right after switching to this mode (decays)
  float launchSeconds = 1.4f;
  float tiltAccel   = 0.0f;     // lateral acceleration per g of tilt (world units / s^2)
  float tiltDead    = 0.06f;    // g; tilt below this is ignored (resting on a table)
  float drag        = 1.6f;     // lateral velocity decay (1/s)
  float wellPull    = WISP_PX(0.6e5f);  // finger attraction (px^2/s^2; force ~ 1/distance)
  float wellSwirl   = WISP_PX(0.35e5f); // tangential (swirl) part
  float wellSoft    = WISP_PX(50.f);    // softening distance (px)
  float maxSpeed    = WISP_PX(260.f);   // sideways speed limit on screen (px/s)
  float streakFrames = 2.2f;    // streak length in frames of motion
  float streakBoost = 0.6f;     // up to (1 + streakBoost)x longer with touch energy
  float streakMax   = WISP_PX(150.f);   // px
  float glowNear    = WISP_PX(0.55f);   // glow radius (px) = glowBase + glowNear / z, at most glowMax
  float glowBase    = WISP_PX(1.3f);
  float glowMax     = WISP_PX(6.5f);
  float hueSpeed    = 0.05f;    // colour drift (cycles / s)
  float pulseMin    = 0.8f, pulseMax = 2.4f;   // per-star pulse rate range (Hz)
  float pulseDepth  = 0.55f;    // brightness swing of the pulse
  float saturation  = 0.80f;
  float whiteCore   = 0.85f;    // how white the brightest part gets
  float pixelBudget = WISP_PX(WISP_PX(60000.f));  // glow pixels per frame; streaks shorten beyond it
  // shockwave (tap)
  float shockSpeed   = WISP_PX(560.f);   // ring speed (px/s)
  float shockSeconds = 0.9f;             // ring lifetime
  float shockWidth   = WISP_PX(40.f);    // ring half width (px)
  float shockPush    = WISP_PX(4500.f);  // outward push at the ring's peak (px/s^2)
  float shockFlash   = 1.8f;             // brightness boost as the ring passes
  // supernova at the tap
  float novaGlow     = WISP_PX(28.f);    // flash radius (px)
  float novaSeconds  = 0.7f;             // flash, then the glow fades
  int   sparksPerTap = 24;
  float sparkSpeed   = WISP_PX(420.f);   // px/s (random 30..100%)
  float sparkLife    = 1.3f;             // seconds (random 60..100%)
  // background flash
  float bgFlash      = 0.40f;            // peak background brightness (0..1)
  float bgSeconds    = 1.1f;             // fade time

  // alloc: returns memory (no alignment needs beyond 4 bytes) or nullptr.
  bool begin(void* (*alloc)(size_t)) {
    stars_ = (Star*)alloc(sizeof(Star) * MAXSTARS);
    segs_ = (Seg*)alloc(sizeof(Seg) * MAXSTARS);
    list_ = (uint16_t*)alloc(sizeof(uint16_t) * LISTCAP);
    spark_ = (Spark*)alloc(sizeof(Spark) * NSPARK);
    if (!spark_) return false;
    for (int w = 0; w < 2; w++) {
      acc_[w] = (uint32_t*)alloc(sizeof(uint32_t) * 2 * W);
      if (!acc_[w]) return false;
      memset(acc_[w], 0, sizeof(uint32_t) * 2 * W);
      own_[w] = acc_[w];
    }
    if (!stars_ || !segs_ || !list_) return false;
    // ramp level over (q = 16 d^2 / r^2 in [0, 64), position along the streak 0 = head .. 15)
    for (int i = 0; i < 64; i++) {
      const float q = i / 16.f;
      const float g = 0.72f * expf(-q * 3.2f) + 0.28f * expf(-q * 0.9f) - 0.28f * expf(-4.f * 0.9f);
      for (int j = 0; j < 16; j++) {
        const float t = j / 15.f;
        const float f = 1.f - 0.92f * t * (2.f - t);
        lut_[i][j] = (uint8_t)((int)(g * 255.f + 0.5f) * (int)(f * 255.f + 0.5f) >> 12);
      }
    }
    reset(12345);
    return true;
  }

  // A tap at (x, y) (screen px): supernova, shockwave and background flash.
  void burst(float x, float y, float strength = 1.f) {
    int slot = 0;
    for (int k = 0; k < MAXSHOCKS; k++) {  // a free slot, else the oldest
      if (shocks_[k].a <= 0.f && !novas_[k].on) { slot = k; break; }
      if (shocks_[k].age > shocks_[slot].age) slot = k;
    }
    const float hue = srnd();
    shocks_[slot] = Shock{x, y, 0.f, strength, 0.f, strength};
    novas_[slot] = Nova{x, y, 0.f, hue, true};
    for (int j = 0; j < sparksPerTap; j++) {
      Spark& p = spark_[nextSpark_];
      nextSpark_ = (nextSpark_ + 1) % NSPARK;
      const float a = srnd() * 6.2831853f;
      const float v = sparkSpeed * (0.3f + 0.7f * srnd());
      const float h = srnd() < 0.25f ? hue + 0.5f : hue + (srnd() - 0.5f) * 0.16f;
      p = Spark{x, y, cosf(a) * v, sinf(a) * v, 0.f, sparkLife * (0.6f + 0.4f * srnd()), h,
                glowBase * (1.3f + 0.7f * srnd())};
    }
    bgHue_ = hue;
    bgAge_ = 0.f;
  }

  // Fills the field (call when switching to this mode); the stars launch with a boost.
  void reset(uint32_t seed) {
    for (int k = 0; k < LEVELS; k++) {  // colour ramp: halo in the star's colour, brightening into a white core
      const float f = (float)k / (LEVELS - 1);
      float w = (f - 0.55f) / 0.45f;
      w = w < 0.f ? 0.f : w * w * whiteCore;
      rampC_[k] = (int32_t)(1.15f * f * (1.f - w) * 4096.f);
      rampW_[k] = (int32_t)(1.15f * f * w * 4096.f);
    }
    for (int i = 0; i < MAXSTARS; i++) {  // every star has its own random sequence (thread safe)
      uint32_t h = (seed + 1) * 2654435761u ^ (uint32_t)(i + 1) * 2246822519u;
      h ^= h >> 15; h *= 2654435761u; h ^= h >> 13;
      stars_[i].rng = h | 1;
    }
    for (int i = 0; i < count; i++) spawn(stars_[i], zNear + (1.f - zNear) * rnd(stars_[i]));
    launch_ = 1.f;
    drift_x_ = drift_y_ = 0.f;
    for (auto& h : shocks_) h.a = 0.f;
    for (auto& n : novas_) n.on = false;
    for (int j = 0; j < NSPARK; j++) spark_[j].life = 0.f;
    bgAge_ = 1e9f;
    bg_[0] = bg_[1] = 0;
    srng_ = (seed * 747796405u + 2891336453u) | 1;
  }

  // Moves the stars and builds this frame's segments.
  //   dt      seconds since the last frame
  //   time    animation time (s) for colours and pulses
  //   gx, gy  gravity along the screen's x (right) and y (down) axes, in g
  //   down, fx, fy  finger (screen px)
  //   energy  touch energy 0..1 (stir.h)
  // One call does it all; or, split over two cores: prepareBegin, then
  // moveStars(w) on both (w = 0, 1), prepareMid, buildSegments(w) on both, sortSegments.
  void prepare(float dt, float time, float gx, float gy, bool down, float fx, float fy, float energy) {
    prepareBegin(dt, time, gx, gy, down, fx, fy, energy);
    moveStars(0); moveStars(1);
    prepareMid();
    buildSegments(0); buildSegments(1);
    sortSegments();
  }
  void prepareBegin(float dt, float time, float gx, float gy, bool down, float fx, float fy, float energy) {
    if (dt > 0.1f) dt = 0.1f;
    launch_ -= dt / launchSeconds;
    if (launch_ < 0.f) launch_ = 0.f;
    const float l = launch_ * launch_;
    const float vz = cruise * (1.f + boost * energy + launchBoost * l);
    // tilt -> lateral acceleration (screen x right, y down)
    float ax = deadzone(gx) * tiltAccel, ay = deadzone(gy) * tiltAccel;
    drift_x_ = ax / drag;  // where the tilt alone takes a star's lateral velocity
    drift_y_ = ay / drag;
    vz_ = vz;
    const float damp = expf(-drag * dt);
    const float streak = streakFrames * (1.f + streakBoost * (energy > l ? energy : l));
    f_ = Frame{dt, time * hueSpeed, ax, ay, damp, streak, fx, fy, down};
    // shockwaves: ring radius and strength this frame
    shockBoost_ = 0.f;
    for (auto& h : shocks_) {
      if (h.a <= 0.f) continue;
      h.age += dt;
      const float k = 1.f - h.age / shockSeconds;
      if (k <= 0.f) { h.a = 0.f; continue; }
      h.r = shockSpeed * h.age * (1.3f - 0.3f * h.age / shockSeconds);  // eases off a little
      h.a = h.amp * k * k;
      if (h.a > shockBoost_) shockBoost_ = h.a;
    }
    // background flash: quick rise, slow fade (accumulator units, see renderChunk)
    bgAge_ += dt;
    bg_[0] = bg_[1] = 0;
    if (bgAge_ < bgSeconds) {
      const float t = bgAge_ / bgSeconds;
      const float rise = bgAge_ < 0.05f ? bgAge_ / 0.05f : 1.f;
      const float lvl = bgFlash * rise * (1.f - t) * (1.f - t);
      float c[3];
      hsv(bgHue_, 0.85f, 1.f, c);
      const uint32_t r = (uint32_t)(c[0] * lvl * 496.f), g = (uint32_t)(c[1] * lvl * 1008.f), b = (uint32_t)(c[2] * lvl * 496.f);
      bg_[0] = r | (g << 16);
      bg_[1] = b;
    }
  }
  // Moves half the stars (worker 0 or 1) and parks their segments' inputs.
  void moveStars(int worker) {
    const float dt = f_.dt, hueT = f_.hueT, ax = f_.ax, ay = f_.ay, damp = f_.damp, streak = f_.streak;
    const float fx = f_.fx, fy = f_.fy, vz = vz_;
    const bool down = f_.down;
    const float R = W * 0.5f, F = R;
    const float invF = 1.f / F;
    const int n = count > SPECIAL ? SPECIAL : count;
    float sumL = 0.f, sumD = 0.f;
    for (int i = worker ? n / 2 : 0, ie = worker ? n : n / 2; i < ie; i++) {
      Star& s = stars_[i];
      // finger: screen-space pull (~1/d) plus swirl, scaled into world units at this depth
      float awx = ax, awy = ay;
      if (down) {
        const float dx = fx - s.sx, dy = fy - s.sy;
        const float d2 = dx * dx + dy * dy + wellSoft * wellSoft;
        const float k = s.z * invF / d2;
        awx += (wellPull * dx - wellSwirl * dy) * k;
        awy += (wellPull * dy + wellSwirl * dx) * k;
      }
      float glow = 0.f;  // shockwave rings passing this star
      if (shockBoost_ > 0.f) {
        for (const Shock& h : shocks_) {
          if (h.a <= 0.f) continue;
          const float dx = s.sx - h.x, dy = s.sy - h.y, d2 = dx * dx + dy * dy;
          const float lo = h.r - shockWidth, hi = h.r + shockWidth;
          if (d2 >= hi * hi || (lo > 0.f && d2 <= lo * lo)) continue;
          const float d = sqrtf(d2) + 0.5f;
          const float u = (d - h.r) / shockWidth;
          const float pk = (1.f - u * u) * h.a;
          const float k = shockPush * pk * s.z * invF / d;
          awx += dx * k;
          awy += dy * k;
          glow += pk;
        }
        if (glow > 1.5f) glow = 1.5f;
      }
      s.vx = s.vx * damp + awx * dt;
      s.vy = s.vy * damp + awy * dt;
      {  // speed limit (on screen), so slingshots don't turn into long random lines
        const float vmax = maxSpeed * (1.f + 3.f * shockBoost_) * s.z * invF;
        const float v2 = s.vx * s.vx + s.vy * s.vy;
        if (v2 > vmax * vmax) {
          const float k = vmax / sqrtf(v2);
          s.vx *= k; s.vy *= k;
        }
      }
      s.x += s.vx * dt;
      s.y += s.vy * dt;
      s.z -= vz * dt;
      const float psx = s.sx, psy = s.sy;
      bool fresh = false;
      if (s.z < zNear) { spawn(s, 0.85f + 0.15f * rnd(s)); fresh = true; }
      float iz = 1.f / s.z;
      s.sx = R + F * s.x * iz;
      s.sy = R + F * s.y * iz;
      {
        const float ex = s.sx - R, ey = s.sy - R;
        if (!fresh && ex * ex + ey * ey > R * R * 1.21f) {  // left the screen
          respawnEdge(s, F);
          fresh = true;
          iz = 1.f / s.z;
        }
      }
      // segment: head at the star, tail back along its screen motion
      Seg& g = segs_[i];
      float tx = 0.f, ty = 0.f;
      if (!fresh && s.age > 0) {
        tx = (psx - s.sx) * streak;
        ty = (psy - s.sy) * streak;
        const float len2 = tx * tx + ty * ty;
        if (len2 > streakMax * streakMax) {
          const float k = streakMax / sqrtf(len2);
          tx *= k; ty *= k;
        }
      }
      if (s.age < 255) s.age++;
      // brightness: fade in from the depths, pulse
      float b = (1.f - s.z) * 2.2f;
      b = b > 1.f ? 1.f : b;
      b *= b;
      s.phase += dt * s.rate;  // pulse phase (cycles), kept in [0, 1)
      if (s.phase >= 1.f) s.phase -= (float)(int)s.phase;
      const float pulse = 1.f - pulseDepth * 0.5f * (1.f + sinCycle(s.phase));
      b *= pulse;
      if (s.fadeIn < 1.f) { b *= s.fadeIn; s.fadeIn += dt * 3.f; }
      float r = glowBase + glowNear * iz;
      if (r > glowMax) r = glowMax;
      r *= 0.85f + 0.3f * pulse;
      if (glow > 0.f) { b *= 1.f + shockFlash * glow; r *= 1.f + 0.5f * glow; }
      // park the segment's inputs (built below, once the streak scale is known)
      g.hx = s.sx; g.hy = s.sy; g.dx = tx; g.dy = ty; g.reach = r; g.s = b; g.slope = hueT + s.hue;
      if (b >= 0.02f) {  // pixel cost estimate: (length + 2 reach) * 2 reach
        const float w = 2.6f * r;
        const float ax_ = tx < 0.f ? -tx : tx, ay_ = ty < 0.f ? -ty : ty;
        const float len = ax_ > ay_ ? ax_ + 0.4f * ay_ : ay_ + 0.4f * ax_;
        sumL += w * len;
        sumD += w * w;
      }
    }
    sumL_[worker] = sumL; sumD_[worker] = sumD;
  }
  // After both moveStars: the streak scale for the pixel budget.
  void prepareMid() {
    const float sumL = sumL_[0] + sumL_[1], sumD = sumD_[0] + sumD_[1];
    // keep the frame within the pixel budget: thinner streaks first (down to 3/4), then shorter
    float kl = 1.f, kr = 1.f;
    if (sumL > 0.f && sumL + sumD > pixelBudget) {
      kr = sqrtf(pixelBudget / (sumL + sumD));
      if (kr < 0.75f) kr = 0.75f;
      kl = (pixelBudget - kr * kr * sumD) / (kr * sumL);
      if (kl > 1.f) kl = 1.f;
      if (kl < 0.2f) kl = 0.2f;
    }
    scale_ = kl;
    kr_ = kr;
    updateBursts();
  }
  // Builds half the segments (worker 0 or 1).
  void buildSegments(int worker) {
    const float kl = scale_, kr = kr_;
    const int n = count > SPECIAL ? SPECIAL : count;
    for (int i = worker ? n / 2 : 0, ie = worker ? n : n / 2; i < ie; i++) {
      Seg& g = segs_[i];
      setSegment(g, g.hx, g.hy, g.dx * kl, g.dy * kl, g.reach * kr, g.s, g.slope);
    }
  }
  // After both buildSegments: sorts the segments into chunks (counting sort).
  void sortSegments() {
    const int n = count > SPECIAL ? SPECIAL : count;
    int cnt[CHUNKS + 1];
    for (int c = 0; c <= CHUNKS; c++) cnt[c] = 0;
    for (int i = 0; i < MAXSTARS; i++) {
      if (i == n) i = SPECIAL;  // the stars, then the supernovas and sparks
      const Seg& g = segs_[i];
      if (g.c0 > g.c1) continue;
      for (int c = g.c0; c <= g.c1; c++) cnt[c + 1]++;
    }
    for (int c = 0; c < CHUNKS; c++) cnt[c + 1] += cnt[c];
    if (cnt[CHUNKS] > LISTCAP) {  // way too many (shouldn't happen): drop the overflow
      for (int c = 0; c <= CHUNKS; c++) if (cnt[c] > LISTCAP) cnt[c] = LISTCAP;
    }
    for (int c = 0; c <= CHUNKS; c++) start_[c] = (uint16_t)cnt[c];
    for (int i = 0; i < MAXSTARS; i++) {
      if (i == n) i = SPECIAL;
      const Seg& g = segs_[i];
      if (g.c0 > g.c1) continue;
      for (int c = g.c0; c <= g.c1; c++) {
        const int at = cnt[c]++;
        if (at < start_[c + 1]) list_[at] = (uint16_t)i;
      }
    }
  }

  // Renders lines chunk*LINES .. (at most LINES) into dst (stride W pixels).
  // worker: 0 or 1 (each worker has its own line accumulator).
  void renderChunk(uint16_t* dst, int chunk, int worker);

  // Puts the line accumulators into mem (fast memory while it's available;
  // nullptr: back to the ones from begin()). Needs accumulatorBytes().
  static constexpr size_t accumulatorBytes() { return 2 * W * 2 * sizeof(uint32_t); }
  void useAccumulators(void* mem) {
    if (!mem) {
      for (int w = 0; w < 2; w++) acc_[w] = own_[w];
      return;
    }
    memset(mem, 0, accumulatorBytes());
    uint32_t* a = (uint32_t*)mem;
    for (int w = 0; w < 2; w++) acc_[w] = a + w * 2 * W;
  }

  // How much the streaks were shortened to stay within pixelBudget (1 = not at all).
  float streakScale() const { return scale_; }

  // Stars currently on the screen (for the stats line).
  int visible() const {
    int on = 0;
    const float R = W * 0.5f;
    for (int i = 0; i < count && i < MAXSTARS; i++) {
      const float ex = stars_[i].sx - R, ey = stars_[i].sy - R;
      on += ex * ex + ey * ey < R * R;
    }
    return on;
  }

 private:
  struct Star {
    float x, y, z;      // world (x, y in units where |x / z| = 1 is the screen rim)
    float vx, vy;       // lateral velocity
    float sx, sy;       // screen position (px)
    float hue, phase, rate, fadeIn;
    int   age;
    uint32_t rng;
  };
  struct Seg {
    float hx, hy;       // head (px)
    float dx, dy;       // head -> tail
    float invLen2;      // 1 / |d|^2 (0 for a dot)
    float invLen;       // 1 / |d|
    float s;            // 4 / r (distance * s squared = q)
    float reach;        // glow extent (2r)
    float invDyAbs;     // |d| / |dy| * reach, or -1 (use the bounding box)
    float slope;        // dx / dy
    int16_t x0, x1, y0, y1;  // bounding box (px, inclusive)
    int16_t c0, c1;     // chunk range (c0 > c1: not drawn)
    uint32_t col[LEVELS][2];  // per level: red | green << 16, blue
  };

  static float rnd(Star& s) {  // 0..1
    uint32_t r = s.rng;
    r ^= r << 13; r ^= r >> 17; r ^= r << 5;
    s.rng = r;
    return (r >> 8) * (1.f / 16777216.f);
  }
  float deadzone(float g) const {
    if (g > tiltDead) return g - tiltDead;
    if (g < -tiltDead) return g + tiltDead;
    return 0.f;
  }

  void spawn(Star& s, float z) {
    // uniform over the screen disc, at depth z
    float px, py;
    do { px = rnd(s) * 2.f - 1.f; py = rnd(s) * 2.f - 1.f; } while (px * px + py * py > 1.f);
    s.z = z;
    s.x = px * z * 1.05f;
    s.y = py * z * 1.05f;
    s.vx = drift_x_ * (0.6f + 0.4f * rnd(s));
    s.vy = drift_y_ * (0.6f + 0.4f * rnd(s));
    newLook(s);
  }
  // Re-enters a star that left the screen sideways: on the opposite rim if it
  // was carried across the screen (tilt / swirl), else from the depths.
  // On the screen a star at p (px from the centre) moves at F*v/z + p*vz/z: the
  // first part is its sideways drift, the second the outward rush of the
  // forward flight. It can only come in over the rim where the drift beats the rush.
  void respawnEdge(Star& s, float F) {
    (void)F;
    const float lat = sqrtf(s.vx * s.vx + s.vy * s.vy);
    const float rr = 1.02f + 0.05f * rnd(s);  // spawn radius (screen radii)
    const float c = rr * vz_ * 1.15f / (lat + 1e-6f);  // need cos(angle to -v) > c
    if (c >= 0.95f) { spawn(s, 0.85f + 0.15f * rnd(s)); return; }
    const float spread = acosf(c);
    const float a = atan2f(-s.vy, -s.vx) + (rnd(s) * 2.f - 1.f) * spread;
    const float z = 0.15f + 0.85f * rnd(s);
    s.z = z;
    s.x = rr * cosf(a) * z;
    s.y = rr * sinf(a) * z;
    newLook(s);
    s.fadeIn = 1.f;  // comes in from off screen: no need to fade in
  }
  void newLook(Star& s) {
    s.sx = W * 0.5f + W * 0.5f * s.x / s.z;
    s.sy = W * 0.5f + W * 0.5f * s.y / s.z;
    s.hue = rnd(s);
    s.phase = rnd(s);
    s.rate = pulseMin + (pulseMax - pulseMin) * rnd(s);
    s.fadeIn = 0.f;
    s.age = 0;
  }

  struct Shock { float x, y, age, amp, r, a; };  // a: current strength (0: free)
  struct Nova { float x, y, age, hue; bool on; };
  struct Spark { float x, y, vx, vy, age, life, hue, r; };  // life <= 0: unused

  float srnd() {  // 0..1, for the bursts
    uint32_t r = srng_;
    r ^= r << 13; r ^= r >> 17; r ^= r << 5;
    srng_ = r;
    return (r >> 8) * (1.f / 16777216.f);
  }
  // The supernovas and sparks (one core, after the stars moved).
  void updateBursts() {
    const float dt = f_.dt;
    for (int k = 0; k < MAXSHOCKS; k++) {
      Nova& n = novas_[k];
      Seg& g = segs_[SPECIAL + k];
      g.c0 = 1; g.c1 = 0;
      if (!n.on) continue;
      n.age += dt;
      const float t = n.age, t0 = 0.06f;
      float r, b;
      if (t < t0) {  // the flash grows
        const float u = t / t0;
        r = glowBase * 3.f + (novaGlow - glowBase * 3.f) * u;
        b = 1.6f + 1.6f * u;
      } else {       // and fades, shrinking
        const float u = (t - t0) / (novaSeconds - t0);
        if (u >= 1.f) { n.on = false; continue; }
        r = novaGlow * (1.f - 0.8f * u);
        b = 3.2f * (1.f - u) * (1.f - u);
      }
      setSegment(g, n.x, n.y, 0.f, 0.f, r, b, n.hue);
    }
    const float damp = expf(-1.4f * dt);
    for (int j = 0; j < NSPARK; j++) {
      Spark& p = spark_[j];
      Seg& g = segs_[SPECIAL + MAXSHOCKS + j];
      g.c0 = 1; g.c1 = 0;
      if (p.life <= 0.f) continue;
      p.age += dt;
      if (p.age >= p.life) { p.life = 0.f; continue; }
      p.vx *= damp; p.vy *= damp;
      p.x += p.vx * dt; p.y += p.vy * dt;
      const float k = 1.f - p.age / p.life;
      // streak back along the motion (never past where it started)
      float tx = -p.vx * 0.14f, ty = -p.vy * 0.14f;
      const float sp = sqrtf(p.vx * p.vx + p.vy * p.vy) + 1e-3f;
      const float most = sp * p.age, len = sp * 0.14f;
      if (len > most) { tx *= most / len; ty *= most / len; }
      setSegment(g, p.x, p.y, tx, ty, p.r, 2.2f * k * sqrtf(k), p.hue);
    }
  }

  void setSegment(Seg& g, float hx, float hy, float dx, float dy, float r, float b, float hue) {
    g.c0 = 1; g.c1 = 0;
    if (b < 0.02f) return;
    const float reach = 1.3f * r;  // where the glow's ramp level drops to 0 (q = 27 in lut_)
    float xa = hx < hx + dx ? hx : hx + dx, xb = hx < hx + dx ? hx + dx : hx;
    float ya = hy < hy + dy ? hy : hy + dy, yb = hy < hy + dy ? hy + dy : hy;
    xa -= reach; xb += reach; ya -= reach; yb += reach;
    if (xb < 0.f || ya > W - 1 || yb < 0.f || xa > W - 1) return;
    g.hx = hx; g.hy = hy; g.dx = dx; g.dy = dy;
    const float len2 = dx * dx + dy * dy;
    g.invLen2 = len2 > 0.25f ? 1.f / len2 : 0.f;
    if (g.invLen2 == 0.f) g.dx = g.dy = 0.f;
    g.invLen = sqrtf(g.invLen2);
    g.s = 4.f / r;
    g.reach = reach;
    const float ady = dy < 0 ? -dy : dy;
    g.invDyAbs = (g.invLen2 != 0.f && ady > 0.5f) ? sqrtf(len2) / ady * reach : -1.f;
    g.slope = g.invDyAbs > 0.f ? dx / dy : 0.f;
    g.x0 = (int16_t)(xa < 0.f ? 0 : xa);
    g.x1 = (int16_t)(xb > W - 1 ? W - 1 : xb);
    g.y0 = (int16_t)(ya < 0.f ? 0 : ya);
    g.y1 = (int16_t)(yb > W - 1 ? W - 1 : yb);
    g.c0 = g.y0 / LINES;
    g.c1 = g.y1 / LINES;
    // colour ramp (fixed point): level k = b * (colour * rampC_[k] + white * rampW_[k])
    float c[3];
    hsv(hue, saturation, 1.f, c);
    const int32_t cr = (int32_t)(c[0] * b * 496.f), cg = (int32_t)(c[1] * b * 1008.f), cb = (int32_t)(c[2] * b * 496.f);
    const int32_t wr = (int32_t)(b * 496.f), wg = (int32_t)(b * 1008.f);
    for (int k = 0; k < LEVELS; k++) {
      const int32_t C = rampC_[k], Wt = rampW_[k];
      const uint32_t R5 = (uint32_t)(cr * C + wr * Wt) >> 12;
      const uint32_t G6 = (uint32_t)(cg * C + wg * Wt) >> 12;
      const uint32_t B5 = (uint32_t)(cb * C + wr * Wt) >> 12;
      g.col[k][0] = R5 | (G6 << 16);
      g.col[k][1] = B5;
    }
  }

  // sin(2 pi x) for x in [0, 1), to about 0.1%
  static float sinCycle(float x) {
    const float t = 1.f - 2.f * x;  // sin(2 pi x) = sin(pi t), t in (-1, 1]
    float y = 4.f * t * (1.f - (t < 0.f ? -t : t));
    y = 0.225f * (y * (y < 0.f ? -y : y) - y) + y;
    return y;
  }
  static void hsv(float hue, float sat, float val, float* c) {
    hue -= floorf(hue);
    const float hh = hue * 6.f;
    const int sec = (int)hh;
    const float f = hh - sec;
    const float p = val * (1.f - sat), q = val * (1.f - sat * f), t = val * (1.f - sat * (1.f - f));
    switch (sec) {
      case 0: c[0] = val; c[1] = t; c[2] = p; break;
      case 1: c[0] = q; c[1] = val; c[2] = p; break;
      case 2: c[0] = p; c[1] = val; c[2] = t; break;
      case 3: c[0] = p; c[1] = q; c[2] = val; break;
      case 4: c[0] = t; c[1] = p; c[2] = val; break;
      default: c[0] = val; c[1] = p; c[2] = q; break;
    }
  }

  Star* stars_ = nullptr;
  Seg* segs_ = nullptr;
  uint16_t* list_ = nullptr;
  uint16_t start_[CHUNKS + 1] = {};
  uint32_t* acc_[2] = {};   // per pixel: red | green << 16, blue
  uint32_t* own_[2] = {};
  uint8_t lut_[64][16] = {};   // ramp level by (q, position along the streak)
  int32_t rampC_[LEVELS] = {}, rampW_[LEVELS] = {};
  float launch_ = 0.f;
  float scale_ = 1.f, kr_ = 1.f;
  float sumL_[2] = {}, sumD_[2] = {};
  struct Frame { float dt, hueT, ax, ay, damp, streak, fx, fy; bool down; } f_ = {};
  float drift_x_ = 0.f, drift_y_ = 0.f;
  float vz_ = 0.f;
  Shock shocks_[MAXSHOCKS] = {};
  Nova novas_[MAXSHOCKS] = {};
  Spark* spark_ = nullptr;   // NSPARK (from begin()'s alloc)
  int nextSpark_ = 0;
  uint32_t srng_ = 1;
  float bgAge_ = 1e9f, bgHue_ = 0.f;
  uint32_t bg_[2] = {};      // background colour in accumulator units (red | green << 16, blue)
  float shockBoost_ = 0.f;   // strongest shockwave this frame
};

}  // namespace kaleido

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
