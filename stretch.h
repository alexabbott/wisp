// stretch.h - "drag to stretch" touch interaction (portable, no Arduino dependencies)
//
// Recreates the stretch in the reference video: drag a finger across the
// screen and the part of the pattern under it is pulled along behind the
// finger, so the shapes there stretch out into teardrops and streaks. Nothing
// happens to a finger that is just resting on the screen, and the stretch
// relaxes as soon as the finger stops or lifts.
//
// Unlike the rest of the pattern this effect is NOT mirrored: only the area
// under the finger stretches. The kaleidoscope is rendered as usual (one
// quadrant, mirrored by the display), then StretchWarp resamples a patch
// around the finger out of that image and the display shows the patch on top,
// at its real position (see board::backPatch).
//
// Touches that start near the rim turn the pattern instead (see spin.h).
//
// Threading: Stretch::touch() and Stretch::advance() may run on different
// tasks/cores. touch() only writes the finger state, advance() only writes the
// stretch it outputs.
#pragma once
#include <math.h>
#include <stdint.h>

// On the ESP32 the warp loop lives in IRAM (like the renderer's), so it never
// waits on flash while the patch is streamed out to PSRAM.
#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define STRETCH_HOT __attribute__((noinline)) IRAM_ATTR
#else
#define STRETCH_HOT
#endif

namespace kaleido {

class Stretch {
 public:
  // ---- tuning ----
  float centerX = 240.f, centerY = 240.f;  // screen centre (touch coordinates)
  float rimRadius      = 130.f;  // touches starting farther out than this turn the rim instead
  float radius         = 60.f;   // px: largest stretched area around the finger (radius)
  float minRadius      = 36.f;   // px: smallest stretched area (slow drags)
  float radiusPerPull  = 2.0f;   // stretched area grows with the stretch (keep >= 1.7, or it folds)
  float maxPull        = 32.f;   // px: longest stretch (keep below ~0.6 * radius)
  float trailSeconds   = 0.30f;  // how long the stretch trails the finger (longer = longer streaks)
  float releaseSeconds = 0.10f;  // how quickly it relaxes after the finger lifts

  // Feed a touch sample. dt = seconds since the previous sample.
  void touch(float dt, bool pressed, float x, float y) {
    if (dt <= 0.f) return;
    if (pressed && !wasPressed_) {  // new touch: stretch unless it started on the rim
      const float dx = x - centerX, dy = y - centerY;
      dragging_ = dx * dx + dy * dy <= rimRadius * rimRadius;
      ax_ = x; ay_ = y;
    }
    if (!pressed) dragging_ = false;
    wasPressed_ = pressed;
    if (!dragging_) return;
    fx_ = x; fy_ = y;
    // The anchor chases the finger, so the stretch (finger - anchor) only
    // exists while the finger is moving and fades when it stops.
    const float k = 1.f - expf(-dt / trailSeconds);
    ax_ = ax_ + (x - ax_) * k;
    ay_ = ay_ + (y - ay_) * k;
  }

  // Advance by dt seconds of real time (once per rendered frame).
  void advance(float dt) {
    if (dt <= 0.f) return;
    float tx = 0.f, ty = 0.f, tau = releaseSeconds;
    if (dragging_) {
      tx = fx_ - ax_; ty = fy_ - ay_;
      tau = 0.025f;  // smooths the 100 Hz touch steps
      cx_ = fx_; cy_ = fy_;
    }
    const float k = 1.f - expf(-dt / tau);
    px_ += (tx - px_) * k;
    py_ += (ty - py_) * k;
  }

  // Current stretch: content is dragged by (x, y) px around centreX/Y().
  // Soft-limited so it never folds over.
  void pull(float& x, float& y) const {
    const float d = sqrtf(px_ * px_ + py_ * py_);
    if (d < 1e-3f) { x = y = 0.f; return; }
    const float s = maxPull * tanhf(d / maxPull) / d;
    x = px_ * s; y = py_ * s;
  }
  // Size of the stretched area for a given pull: small, quick-to-draw areas
  // for gentle drags, up to `radius` for fast ones.
  float radiusFor(float x, float y) const {
    float r = radiusPerPull * sqrtf(x * x + y * y);
    return r < minRadius ? minRadius : (r > radius ? radius : r);
  }
  float centreX() const { return cx_; }   // where the finger is (or last was)
  float centreY() const { return cy_; }
  bool  dragging() const { return dragging_; }

 private:
  // written by touch()
  volatile bool  dragging_ = false;
  volatile float fx_ = 240.f, fy_ = 240.f, ax_ = 240.f, ay_ = 240.f;
  bool wasPressed_ = false;
  // written by advance()
  float px_ = 0.f, py_ = 0.f, cx_ = 240.f, cy_ = 240.f;
};

// Resamples the stretched patch out of the rendered (mirrored) quadrant.
// Screen point p shows the image at p - pull * k(|p - centre|), with
// k = (1 - d^2/radius^2)^2: the content around the finger is pulled along
// with it, stretched out behind and squeezed ahead. The displacement is
// evaluated on a coarse grid and interpolated per pixel; pixels are
// bilinearly filtered so stretched shapes stay smooth.
class StretchWarp {
 public:
  static constexpr int PATCH = 256;  // max patch width/height (patch buffer stride)
  static constexpr int QW = 240, SCREEN = 480;

  // Sets up a frame. Returns false if there's nothing to stretch.
  bool prepare(float cx, float cy, float pullX, float pullY, float radius) {
    on_ = false;
    if (pullX * pullX + pullY * pullY < 0.04f) return false;
    if (radius > PATCH / 2 - 2) radius = PATCH / 2 - 2;
    int x0 = (int)floorf(cx - radius), y0 = (int)floorf(cy - radius);
    int x1 = (int)ceilf(cx + radius) + 1, y1 = (int)ceilf(cy + radius) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > SCREEN) x1 = SCREEN;
    if (y1 > SCREEN) y1 = SCREEN;
    if (x1 - x0 < 2 || y1 - y0 < 2) return false;
    x0_ = x0; y0_ = y0; w_ = x1 - x0; h_ = y1 - y0;
    cx_ = cx; cy_ = cy;
    // Only redraw where the content moves by at least half a pixel: the
    // displacement |pull| * (1 - d^2/R^2)^2 is smaller than that near the edge.
    const float pl = sqrtf(pullX * pullX + pullY * pullY);
    const float edge = pl > 0.5f ? 1.f - sqrtf(0.5f / pl) : 0.f;
    r2_ = radius * radius * edge;
    const float inv2 = 1.f / (radius * radius);
    gw_ = (w_ + G - 1) / G + 1;
    gh_ = (h_ + G - 1) / G + 1;
    for (int m = 0; m < gh_; m++) {
      for (int k = 0; k < gw_; k++) {
        const float X = (float)(x0 + k * G), Y = (float)(y0 + m * G);
        const float dx = X - cx, dy = Y - cy;
        float q = 1.f - (dx * dx + dy * dy) * inv2;
        q = q > 0.f ? q * q : 0.f;
        node_[m][k][0] = (int32_t)((X - pullX * q) * 256.f + 0.5f);
        node_[m][k][1] = (int32_t)((Y - pullY * q) * 256.f + 0.5f);
      }
    }
    on_ = true;
    return true;
  }

  bool on() const { return on_; }
  int  x0() const { return x0_; }
  int  y0() const { return y0_; }
  int  width() const { return w_; }
  int  height() const { return h_; }

  // Fills patch row `row` (0..height()-1, stride PATCH) from the quadrant.
  // Only the disc around the finger is displaced, so only that part of the
  // row is written: span[0]..span[1] (patch x, end exclusive; equal = empty).
  // The display shows the mirrored quadrant everywhere else. (stretch.cpp)
  STRETCH_HOT void renderRow(const uint16_t* quad, uint16_t* patch, int16_t* span, int row) const;

 private:
  static constexpr int G = 8;                            // grid spacing (px)
  static constexpr int GN = PATCH / G + 2;
  static constexpr uint32_t MASK = 0x07E0F81Fu;          // RGB565 spread for blending
  static inline uint32_t spread(uint16_t c) { return (c | ((uint32_t)c << 16)) & MASK; }

  bool    on_ = false;
  int     x0_ = 0, y0_ = 0, w_ = 0, h_ = 0, gw_ = 0, gh_ = 0;
  float   cx_ = 0.f, cy_ = 0.f, r2_ = 1.f;
  int32_t node_[GN][GN][2];
};

}  // namespace kaleido
