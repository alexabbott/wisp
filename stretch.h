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
#include <limits.h>
#include "board_select.h"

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
  float centerX = WISP_SCREEN * 0.5f, centerY = WISP_SCREEN * 0.5f;  // screen centre (touch coordinates)
  float rimRadius      = WISP_PX(130.f);  // touches starting farther out than this turn the rim instead
  // The stretched area is an ellipse around the finger, long along the drag
  // and narrower across it (cheaper to draw, and the stretch only needs room
  // along the drag). It grows with the stretch.
  float length         = WISP_PX(92.f);  // px: largest half-length of the area (along the drag)
  float widthRatio     = 0.45f;  // half-width = this * half-length ...
  float minWidth       = WISP_PX(34.f);  // ... but at least this (px)
  float minLength      = WISP_PX(40.f);  // px: smallest half-length (slow drags)
  float lengthPerPull  = 1.75f;  // half-length grows with the stretch (keep >= 1.65, or it folds)
  float maxPull        = WISP_PX(54.f);  // px: longest stretch (keep below ~0.6 * length)
  float trailSeconds   = 0.35f;  // how long the stretch trails the finger (longer = longer streaks)
  float releaseSeconds = 0.10f;  // how quickly it relaxes after the finger lifts
#if WISP_TOUCH_UNEVEN
  // This touch controller reports every 17 or 33 ms, unevenly: glide between
  // the reports so the stretch follows the finger smoothly.
  float followSeconds  = 0.035f;
#else
  float followSeconds  = 0.025f;  // smooths the 100 Hz touch steps
#endif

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
    const bool dragging = dragging_;
    if (dragging) {
      tx = fx_ - ax_; ty = fy_ - ay_;
      tau = followSeconds;
#if WISP_TOUCH_UNEVEN
      if (!wasDragging_) { cx_ = fx_; cy_ = fy_; }  // a new drag starts under the finger
      const float kc = 1.f - expf(-dt / followSeconds);
      cx_ += (fx_ - cx_) * kc;
      cy_ += (fy_ - cy_) * kc;
#else
      cx_ = fx_; cy_ = fy_;
#endif
    }
    wasDragging_ = dragging;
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
  // for gentle drags, up to `length` for fast ones.
  void areaFor(float x, float y, float& along, float& across) const {
    float a = lengthPerPull * sqrtf(x * x + y * y);
    a = a < minLength ? minLength : (a > length ? length : a);
    float c = widthRatio * a;
    if (c < minWidth) c = minWidth;
    if (c > a) c = a;
    along = a; across = c;
  }
  float centreX() const { return cx_; }   // where the finger is (or last was)
  float centreY() const { return cy_; }
  bool  dragging() const { return dragging_; }

 private:
  // written by touch()
  volatile bool  dragging_ = false;
  volatile float fx_ = WISP_SCREEN * 0.5f, fy_ = WISP_SCREEN * 0.5f, ax_ = WISP_SCREEN * 0.5f, ay_ = WISP_SCREEN * 0.5f;
  bool wasPressed_ = false;
  // written by advance()
  float px_ = 0.f, py_ = 0.f, cx_ = WISP_SCREEN * 0.5f, cy_ = WISP_SCREEN * 0.5f;
  bool  wasDragging_ = false;
};

// Resamples the stretched patch out of the rendered (mirrored) quadrant.
// Screen point p shows the image at p - pull * k(p), with k = (1 - e)^2 and
// e = a^2/along^2 + c^2/across^2 (a, c: offset from the finger along and
// across the pull): the content around the finger is pulled along with it,
// stretched out behind and squeezed ahead. The displacement is evaluated on
// a coarse grid and interpolated per pixel; stretched pixels are bilinearly
// filtered so they stay smooth.
class StretchWarp {
 public:
  static constexpr int PATCH = 256;  // max patch width/height (patch buffer stride)
  static constexpr int QW = WISP_QW, QS = WISP_QSTRIDE, SCREEN = WISP_SCREEN;

  // Sets up a frame. Returns false if there's nothing to stretch.
  bool prepare(float cx, float cy, float pullX, float pullY, float along, float across) {
    on_ = false;
    const float pl = sqrtf(pullX * pullX + pullY * pullY);
    if (pl < 0.5f) return false;  // moves nothing by half a pixel
    const float lim = PATCH / 2 - 2;
    if (along > lim) along = lim;
    if (across > along) across = along;
    const float ux = pullX / pl, uy = pullY / pl;
    const float iA = 1.f / (along * along), iC = 1.f / (across * across);
    // bounding box of the ellipse
    const float hx = sqrtf(along * along * ux * ux + across * across * uy * uy);
    const float hy = sqrtf(along * along * uy * uy + across * across * ux * ux);
    int x0 = (int)floorf(cx - hx), y0 = (int)floorf(cy - hy);
    int x1 = (int)ceilf(cx + hx) + 1, y1 = (int)ceilf(cy + hy) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > SCREEN) x1 = SCREEN;
    if (y1 > SCREEN) y1 = SCREEN;
    if (x1 - x0 < 2 || y1 - y0 < 2) return false;
    x0_ = x0; y0_ = y0; w_ = x1 - x0; h_ = y1 - y0;
    cx_ = cx; cy_ = cy;
    // e = ka*dx^2 + kb*dx*dy + kc*dy^2
    const float ka = ux * ux * iA + uy * uy * iC;
    const float kb = 2.f * ux * uy * (iA - iC);
    const float kc = uy * uy * iA + ux * ux * iC;
    ka_ = ka; kb_ = kb; kc_ = kc;
    // Only redraw where the content moves by at least half a pixel:
    // pull * (1 - e)^2 >= 0.5  <=>  e <= 1 - sqrt(0.5 / pull).
    edge_ = 1.f - sqrtf(0.5f / pl);
    gw_ = (w_ + G - 1) / G + 1;
    gh_ = (h_ + G - 1) / G + 1;
    int32_t lo = INT32_MAX, hi = INT32_MIN;
    float far2 = 0.f;  // furthest node from the screen centre, squared (px)
    for (int m = 0; m < gh_; m++) {
      for (int k = 0; k < gw_; k++) {
        const float X = (float)(x0 + k * G), Y = (float)(y0 + m * G);
        const float dx = X - cx, dy = Y - cy;
        float q = 1.f - (ka * dx * dx + kb * dx * dy + kc * dy * dy);
        q = q > 0.f ? q * q : 0.f;
        const int32_t sx = (int32_t)((X - pullX * q) * 256.f + 0.5f);
        const int32_t sy = (int32_t)((Y - pullY * q) * 256.f + 0.5f);
        node_[m][k][0] = sx;
        node_[m][k][1] = sy;
        if (sx < lo) lo = sx;
        if (sy < lo) lo = sy;
        if (sx > hi) hi = sx;
        if (sy > hi) hi = sy;
        const float ox = sx * (1.f / 256.f) - (QW - 0.5f), oy = sy * (1.f / 256.f) - (QW - 0.5f);
        if (ox * ox + oy * oy > far2) far2 = ox * ox + oy * oy;
      }
    }
    // every sample well inside the screen: the per-pixel edge clamps can go
#if WISP_PACKED_QUAD
    // every sample (and its bilinear neighbours) well inside the circle: no row-length clamps
    (void)lo; (void)hi;
    inside_ = far2 <= (float)((QW - 4) * (QW - 4));
#else
    (void)far2;
    inside_ = lo >= 2 * 256 && hi <= (SCREEN - 3) * 256;
#endif
    on_ = true;
    return true;
  }

  bool on() const { return on_; }
  int  x0() const { return x0_; }
  int  y0() const { return y0_; }
  int  width() const { return w_; }
  int  height() const { return h_; }

  // Fills patch row `row` (0..height()-1, stride PATCH) from the quadrant.
  // Only the ellipse around the finger is displaced, so only that part of the
  // row is written: span[0]..span[1] (patch x, end exclusive; equal = empty).
  // The display shows the mirrored quadrant everywhere else. (stretch.cpp)
  STRETCH_HOT void renderRow(const uint16_t* quad, uint16_t* patch, int16_t* span, int row) const;

 private:
  static constexpr int G = 8;                            // grid spacing (px)
  static constexpr int GN = PATCH / G + 2;
  static constexpr uint32_t MASK = 0x07E0F81Fu;          // RGB565 spread for blending
#if WISP_PIXEL_BE
  // same values as below, without the byte swaps: [x:x] rotated by 8 is [rgb:rgb]
  static inline uint32_t spread(uint32_t c) { c |= c << 16; return ((c >> 8) | (c << 24)) & MASK; }
  static inline uint16_t unspread(uint32_t c) { c |= (c >> 16) | (c << 16); return (uint16_t)((c >> 8) | (c << 24)); }
#else
  static inline uint32_t spread(uint32_t c) { c = pixelToRgb(c); return (c | (c << 16)) & MASK; }
  static inline uint16_t unspread(uint32_t c) { return rgbToPixel((c | (c >> 16)) & 0xFFFF); }
#endif

  bool    on_ = false;
  int     x0_ = 0, y0_ = 0, w_ = 0, h_ = 0, gw_ = 0, gh_ = 0;
  float   cx_ = 0.f, cy_ = 0.f, ka_ = 0.f, kb_ = 0.f, kc_ = 0.f, edge_ = 0.f;
  bool    inside_ = false;
  template <bool CLAMP> inline __attribute__((always_inline)) void warpSpan(const uint16_t* quad, uint16_t* out, int row, int a, int b) const;
  int32_t node_[GN][GN][2];
};

}  // namespace kaleido
