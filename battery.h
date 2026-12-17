// battery.h - "hold to see the battery" (portable, no Arduino dependencies)
//
// Hold a finger still anywhere on the screen for 3 seconds and the battery
// charge fades in at the centre in big block digits ("87%") on a dark rounded
// panel, stays for 3 seconds and fades out again.
//
// Hold        the gesture: fires once per touch, 3 s after a still finger went down.
// BatteryBadge  the fade and the drawing. Like the stretch (stretch.h) the badge
//             is not mirrored: it's drawn into the display's patch (board::backPatch()),
//             resampled out of the finished quadrant, so the pattern keeps moving
//             behind it. While the badge shows it uses the patch, so a stretch
//             isn't drawn during those few seconds.
//
// Threading: Hold::touch() runs on the touch task. BatteryBadge::show()/advance()
// run on the render task; renderRow() runs on both cores for different rows.
#pragma once
#include <stdint.h>
#include <math.h>
#include "board_select.h"

namespace kaleido {

// Rough charge of a single-cell LiPo from its voltage (resting, light load).
static inline int batteryPercentFromVolts(float v) {
  static const float kV[] = {3.30f, 3.45f, 3.68f, 3.74f, 3.77f, 3.79f, 3.82f, 3.87f, 3.92f, 4.00f, 4.10f, 4.20f};
  static const float kP[] = {0.f,   5.f,   10.f,  20.f,  30.f,  40.f,  50.f,  60.f,  70.f,  79.f,  90.f,  100.f};
  if (v <= kV[0]) return 0;
  for (int i = 1; i < 12; i++)
    if (v < kV[i]) return (int)(kP[i - 1] + (kP[i] - kP[i - 1]) * (v - kV[i - 1]) / (kV[i] - kV[i - 1]) + 0.5f);
  return 100;
}

class Hold {
 public:
  // ---- tuning ----
  float seconds = 3.0f;           // how long to hold
  float maxMove = WISP_PX(30.f);  // px: moving farther than this cancels the hold

  // Feed a touch sample. dt = seconds since the previous sample. Returns true
  // once, at the moment a hold completes (the finger is still down).
  bool touch(float dt, bool pressed, float x, float y) {
    bool fired = false;
    if (pressed && !down_) {  // finger down
      x0_ = x; y0_ = y; held_ = 0.f; armed_ = true;
    } else if (pressed && armed_) {
      held_ += dt;
      const float mx = x - x0_, my = y - y0_;
      if (mx * mx + my * my > maxMove * maxMove) armed_ = false;
      else if (held_ >= seconds) { armed_ = false; fired = true; }
    }
    down_ = pressed;
    return fired;
  }

 private:
  bool  down_ = false, armed_ = false;
  float x0_ = 0.f, y0_ = 0.f, held_ = 0.f;
};

class BatteryBadge {
 public:
  static constexpr int MAXW = 256;  // widest badge (px); the patch must be at least this wide

  // ---- tuning ----
  float fadeInSeconds  = 0.18f;
  float showSeconds    = 3.0f;   // fully visible
  float fadeOutSeconds = 0.30f;
  float panelDarken    = 0.62f;  // how much the panel darkens the pattern behind it (0..1)
  float maxCell        = WISP_PX(13.f);  // size of one block of a digit (px)

  // Starts showing `percent` (0..100, or -1 for unknown: "--%").
  void show(int percent) {
    layout(percent);
    // already showing: carry on from the current brightness instead of flashing
    t_ = running_ ? fadeInSeconds * a_ : 0.f;
    running_ = true;
  }

  // Advances the fade. Returns true while the badge is visible this frame.
  bool advance(float dt) {
    if (!running_) return false;
    t_ += dt;
    float a;
    if (t_ < fadeInSeconds) a = t_ / fadeInSeconds;
    else if (t_ < fadeInSeconds + showSeconds) a = 1.f;
    else a = 1.f - (t_ - fadeInSeconds - showSeconds) / fadeOutSeconds;
    if (a <= 0.f) { running_ = false; a_ = 0.f; A_ = 0; return false; }
    a_ = a;
    a = a * a * (3.f - 2.f * a);  // smoothstep
    A_ = (uint32_t)(a * 32.f + 0.5f);
    kd_ = 32u - (uint32_t)(panelDarken * a * 32.f + 0.5f);
    return A_ > 0;
  }

  // Patch rectangle on the screen.
  int x0() const { return x0_; }
  int y0() const { return y0_; }
  int width() const { return w_; }
  int height() const { return h_; }

  // Draws the badge over full screen line `sy` in place (the starfield, which
  // renders whole lines instead of a mirrored quadrant). Thread safe per line.
  void overlayLine(uint16_t* line, int sy) const {
    const int row = sy - y0_;
    if (row < 0 || row >= h_) return;
    int a, b;
    const uint32_t bit = rowSpan(row, a, b);
    for (int i = a; i < b; i++) line[x0_ + i] = shade(line[x0_ + i], cols_[i] & bit);
  }

  // Fills patch row `row` (stride `stride` px) and its shown span [span[0], span[1]).
  void renderRow(const uint16_t* quad, uint16_t* patch, int stride, int16_t* span, int row) const {
    span[0] = span[1] = 0;
    int a, b;
    const uint32_t bit = rowSpan(row, a, b);
    if (a >= b) return;
    span[0] = (int16_t)a;
    span[1] = (int16_t)b;
    // screen row -> mirrored quadrant row
    const int sy = y0_ + row;
    const int qy = sy >= QW ? sy - QW : QW - 1 - sy;
    const uint16_t* src = quad + quadRow(qy);
#if WISP_PACKED_QUAD
    const int len = quadLen(qy);  // past the end: black pad
#else
    const int len = QW - 1;
#endif
    uint16_t* out = patch + row * stride;
    for (int i = a; i < b; i++) {
      const int sx = x0_ + i;
      int qx = sx >= QW ? sx - QW : QW - 1 - sx;
      if (qx > len) qx = len;
      out[i] = shade(src[qx], cols_[i] & bit);
    }
  }

 private:
  // Badge row `row`: the columns inside the rounded panel [a, b), and which
  // block row of the digits it crosses (bit, 0 = none).
  uint32_t rowSpan(int row, int& a, int& b) const {
    int inset = 0;
    const int d = row < rad_ ? rad_ - 1 - row : (row >= h_ - rad_ ? row - (h_ - rad_) : -1);
    if (d >= 0) {
      const float e = d + 0.5f, r = (float)rad_;
      inset = (int)(r - sqrtf(r * r - e * e) + 0.5f);
    }
    a = inset; b = w_ - inset;
    // which row of the digits' 5x7 blocks (0 = none, between blocks)
    uint32_t bit = 0;
    const int ty = row - ty_;
    if (ty >= 0 && ty < 7 * cell_) {
      const int gy = ty / cell_;
      if (ty - gy * cell_ < cell_ - gap_) bit = 1u << gy;
    }
    return bit;
  }
  // One pixel (board order): darkened by the panel, mixed towards white on a block.
  uint16_t shade(uint16_t px, bool block) const {
    const uint32_t c = pixelToRgb(px);
    uint32_t g = (c | (c << 16)) & MASK;
    g = ((g * kd_) >> 5) & MASK;                              // dark panel
    if (block) g += (((WHITE - g) * A_) >> 5) & MASK;         // white block
    return rgbToPixel((g | (g >> 16)) & 0xFFFF);
  }

  static constexpr int QW = WISP_QW;
  static constexpr uint32_t MASK = 0x07E0F81Fu;  // RGB565 spread as 0g0rb: room to multiply by 32
  static constexpr uint32_t WHITE = MASK;

  // 5x7 block glyphs, one byte per row (top first), bit 4 = left column.
  static const uint8_t* glyph(char ch) {
    static const uint8_t kDigits[10][7] = {
      {0x1F, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1F},  // 0
      {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E},  // 1
      {0x1F, 0x01, 0x01, 0x1F, 0x10, 0x10, 0x1F},  // 2
      {0x1F, 0x01, 0x01, 0x0F, 0x01, 0x01, 0x1F},  // 3
      {0x11, 0x11, 0x11, 0x1F, 0x01, 0x01, 0x01},  // 4
      {0x1F, 0x10, 0x10, 0x1F, 0x01, 0x01, 0x1F},  // 5
      {0x1F, 0x10, 0x10, 0x1F, 0x11, 0x11, 0x1F},  // 6
      {0x1F, 0x01, 0x01, 0x02, 0x04, 0x04, 0x04},  // 7
      {0x1F, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x1F},  // 8
      {0x1F, 0x11, 0x11, 0x1F, 0x01, 0x01, 0x1F},  // 9
    };
    static const uint8_t kPercent[7] = {0x19, 0x1A, 0x02, 0x04, 0x08, 0x0B, 0x13};
    static const uint8_t kDash[7]    = {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
    if (ch >= '0' && ch <= '9') return kDigits[ch - '0'];
    return ch == '%' ? kPercent : kDash;
  }

  void layout(int percent) {
    char text[5];
    int n = 0;
    if (percent < 0) { text[n++] = '-'; text[n++] = '-'; }
    else {
      if (percent > 100) percent = 100;
      if (percent >= 100) text[n++] = '1';
      if (percent >= 10) text[n++] = (char)('0' + (percent / 10) % 10);
      text[n++] = (char)('0' + percent % 10);
    }
    text[n++] = '%';
    // columns of blocks: 5 per character, 1 between characters
    const int nc = n * 6 - 1;
    uint8_t colMask[4 * 6];
    for (int c = 0; c < nc; c++) {
      colMask[c] = 0;
      if (c % 6 == 5) continue;
      const uint8_t* g = glyph(text[c / 6]);
      for (int r = 0; r < 7; r++)
        if (g[r] & (0x10 >> (c % 6))) colMask[c] |= (uint8_t)(1u << r);
    }
    // size: one block margin around the text, at most MAXW wide
    int cell = (int)maxCell;
    if ((nc + 2) * cell > MAXW) cell = MAXW / (nc + 2);
    if (cell < 2) cell = 2;
    cell_ = cell;
    gap_ = cell >= 6 ? cell / 6 : 0;  // dark seam between blocks
    const int padX = cell, padY = cell * 3 / 4;
    w_ = nc * cell - gap_ + 2 * padX;
    h_ = 7 * cell - gap_ + 2 * padY;
    rad_ = cell;
    x0_ = WISP_SCREEN / 2 - w_ / 2;
    y0_ = WISP_SCREEN / 2 - h_ / 2;
    ty_ = padY;
    for (int i = 0; i < w_; i++) {
      const int tx = i - padX;
      cols_[i] = 0;
      if (tx < 0 || tx >= nc * cell) continue;
      const int c = tx / cell;
      if (tx - c * cell < cell - gap_) cols_[i] = colMask[c];
    }
  }

  bool running_ = false;
  float t_ = 0.f, a_ = 0.f;
  uint32_t A_ = 0, kd_ = 32;  // white mix and panel brightness, in 1/32
  int x0_ = 0, y0_ = 0, w_ = 0, h_ = 0, rad_ = 0;
  int cell_ = 8, gap_ = 1, ty_ = 0;
  uint8_t cols_[MAXW] = {};  // per patch column: which of the 7 block rows are lit
};

}  // namespace kaleido
