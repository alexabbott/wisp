// Desktop preview for the kaleidoscope renderer.
//
// Renders frames with the exact same code that runs on the ESP32 (kaleido.h),
// mirrors the quadrant to a full 480x480 frame exactly like the display driver
// does, applies the round display mask, and writes raw RGB24 frames to stdout.
//
// Build:  clang++ -O2 -std=c++17 -I.. preview.cpp -o preview
// Usage:  ./preview <seconds> <fps> [start_time] [touch] [theme] [steps] > frames.rgb
//         theme = 0 classic (default), 1 night (black, rainbow, glitter),
//                 2 bubblegum (pink/purple/pastel, heart-shaped pattern, glitter),
//                 3 reaction-diffusion (touch paints instead of stretching)
//                 4 starfield
//                 (full frames; scripted tilt, see fakeTilt)
//         steps = reaction-diffusion steps per display refresh (default 12;
//                 the firmware adapts it to the time left in each frame)
//         touch = 1 simulates a finger rubbing / tapping (see fakeFinger) and
//         draws a translucent dot where it is.
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <chrono>
#include "../kaleido.h"
#include "../kaleido.cpp"
#include "../stir.h"
#include "../spin.h"
#include "../stretch.h"
#include "../stretch.cpp"
#include "../reaction.h"
#include "../reaction.cpp"
#include "../starfield.h"
#include "../starfield.cpp"
#include "../tap.h"
#include <math.h>

static kaleido::Renderer R;
static kaleido::Stir     S;
static kaleido::Spin     W;
static kaleido::Stretch  T;
static kaleido::StretchWarp X;
static kaleido::Reaction R2;  // reaction-diffusion mode (theme 3)
static kaleido::Tap      P;  // off-centre taps: starfield shockwaves
static kaleido::Starfield SF; // starfield (theme 4)

// Scripted tilt for the starfield (gravity along screen x / y, in g):
// flat 0-4 s, tilted right 4-9 s, down-left 9-13 s, slowly circling 13-20 s, flat after.
static void fakeTilt(double t, float& gx, float& gy) {
  gx = gy = 0.f;
  if (t >= 4 && t < 9) { gx = 0.5f; }
  else if (t >= 9 && t < 13) { gx = -0.35f; gy = 0.35f; }
  else if (t >= 13 && t < 20) { gx = 0.45f * cos((t - 13) * 1.2); gy = 0.45f * sin((t - 13) * 1.2); }
}

// Scripted finger: idle 0-3 s, rub back and forth 3-8 s, rest still 10-12 s,
// quick taps at 14, 14.6, 15.2 s, fast swipes 17-20 s, drag around the rim
// 21-25 s (slow, then faster the other way), a flick along the rim at 26.5 s,
// stretch drags from 28 s: a slow drag, a hold (no stretch), a fast swipe, circles.
static bool fakeFinger(double t, float& x, float& y) {
  if (t >= 3 && t < 8) {             // rubbing: ~3 strokes/s across the screen
    double a = sin((t - 3) * 2 * M_PI * 1.5);
    x = 240 + 150 * a; y = 260 + 40 * sin((t - 3) * 2 * M_PI * 0.7);
    return true;
  }
  if (t >= 10 && t < 12) { x = 300; y = 200; return true; }
  for (double tap : {14.0, 14.6, 15.2})
    if (t >= tap && t < tap + 0.12) { x = 200; y = 300; return true; }
  if (t >= 17 && t < 20) {           // fast swipes
    double ph = fmod((t - 17) * 2.5, 1.0);
    if (ph < 0.6) { x = 80 + 320 * (ph / 0.6); y = 240 + 100 * sin(t); return true; }
  }
  if (t >= 21 && t < 25) {           // drag around the rim
    double a = t < 23 ? -0.6 + (t - 21) * 1.4 : -0.6 + 2.8 - (t - 23) * 2.6;
    x = 240 + 205 * cos(a); y = 240 + 205 * sin(a);
    return true;
  }
  if (t >= 28 && t < 30) {           // slow drag up-right from near the centre, then hold still
    double k = t < 29 ? (t - 28) : 1.0;
    k = k * k * (3 - 2 * k);
    x = 250 + 110 * k; y = 260 - 90 * k;
    return true;
  }
  if (t >= 31 && t < 31.35) {        // quick swipe right to left
    double k = (t - 31) / 0.35;
    x = 330 - 200 * k; y = 300 - 20 * k;
    return true;
  }
  if (t >= 32.5 && t < 35.5) {       // slow circles
    double a = (t - 32.5) * 3.0;
    x = 240 + 70 * cos(a); y = 240 + 70 * sin(a);
    return true;
  }
  if (t >= 26.5 && t < 26.8) {       // flick along the rim, then let go
    double a = 2.0 + (t - 26.5) * 5.0;
    x = 240 + 205 * cos(a); y = 240 + 205 * sin(a);
    return true;
  }
  return false;
}

int main(int argc, char** argv) {
  float seconds = argc > 1 ? atof(argv[1]) : 10.f;
  float fps     = argc > 2 ? atof(argv[2]) : 30.f;
  float t0      = argc > 3 ? atof(argv[3]) : 0.f;
  bool  touch   = argc > 4 && atoi(argv[4]) != 0;
  int   theme   = argc > 5 ? atoi(argv[5]) : 0;  // 0 classic, 1 night, 2 bubblegum, 3 reaction
  int   steps   = argc > 6 ? atoi(argv[6]) : 12;
  if (!R.begin(malloc)) return 1;
  if (theme == 4) {  // starfield: full frames, rendered directly (no mirroring)
    if (!SF.begin(malloc)) return 1;
    SF.reset(7);
    std::vector<uint16_t> full(480 * 480, 0);
    std::vector<uint8_t> frame(480 * 480 * 3);
    int n = (int)(seconds * fps);
    double renderMs = 0;
    float fx = 0, fy = 0;
    bool down = false;
    for (int f = 0; f < n; f++) {
      const double tt = t0 + (f + 1.0) / fps;
      if (touch) {
        const int sub = 4;
        for (int k = 0; k < sub; k++) {
          down = fakeFinger(t0 + (f + (k + 1.0) / sub) / fps, fx, fy);
          S.touch((float)(1.0 / fps / sub), down, fx, fy, false);
          P.touch((float)(1.0 / fps / sub), down, fx, fy);
        }
        S.advance(1.0 / fps);
        float tx, ty;
        if (P.takeOther(tx, ty)) SF.burst(tx, ty);
      }
      float gx, gy;
      fakeTilt(tt, gx, gy);
      auto a = std::chrono::high_resolution_clock::now();
      SF.prepare((float)(1.0 / fps), (float)tt, gx, gy, down, fx, fy, touch ? S.energy() : 0.f);
      for (int c = 0; c < kaleido::Starfield::CHUNKS; c++) SF.renderChunk(full.data() + c * kaleido::Starfield::LINES * 480, c, c & 1);
      auto b = std::chrono::high_resolution_clock::now();
      renderMs += std::chrono::duration<double, std::milli>(b - a).count();
      for (int i = 0; i < 480 * 480; i++) {
        const uint16_t c = full[i];
        uint8_t* p = &frame[i * 3];
        p[0] = ((c >> 11) & 31) * 255 / 31;
        p[1] = ((c >> 5) & 63) * 255 / 63;
        p[2] = (c & 31) * 255 / 31;
      }
      if (touch && down) {  // finger ring
        for (int y = (int)fy - 30; y <= (int)fy + 30; y++)
          for (int x = (int)fx - 30; x <= (int)fx + 30; x++) {
            if (x < 0 || y < 0 || x >= 480 || y >= 480) continue;
            const float d2 = (x - fx) * (x - fx) + (y - fy) * (y - fy);
            if (d2 > 30 * 30 || d2 < 27 * 27) continue;
            uint8_t* p = &frame[(y * 480 + x) * 3];
            p[0] = 255; p[1] = 120; p[2] = 120;
          }
      }
      fwrite(frame.data(), 1, frame.size(), stdout);
    }
    fprintf(stderr, "frames=%d avg host render=%.3f ms\n", n, renderMs / n);
    return 0;
  }
  const bool rd = theme == 3;
  if (rd) {
    if (!R2.begin(malloc)) return 1;
  }
  const double refresh = 58.5;  // LCD panel refresh (Hz)
  double stepDebt = 0;
  float lastFx = -1, lastFy = -1;

  std::vector<uint16_t> quad(240 * 240, 0);
  std::vector<uint8_t> frame(480 * 480 * 3);
  std::vector<uint16_t> patch(kaleido::StretchWarp::PATCH * kaleido::StretchWarp::PATCH, 0);
  std::vector<int16_t> spans(kaleido::StretchWarp::PATCH * 2, 0);
  int n = (int)(seconds * fps);
  double renderMs = 0;
  for (int f = 0; f < n; f++) {
    auto a = std::chrono::high_resolution_clock::now();
    float fx = 0, fy = 0;
    bool down = false;
    if (touch) {
      // touch sampled several times per frame (the firmware polls at 100 Hz)
      const int sub = 4;
      for (int k = 0; k < sub; k++) {
        double tt = t0 + (f + (k + 1.0) / sub) / fps;
        down = fakeFinger(tt, fx, fy);
        W.touch((float)(1.0 / fps / sub), down, fx, fy);
        T.touch((float)(1.0 / fps / sub), down, fx, fy);
        S.touch((float)(1.0 / fps / sub), down, fx, fy, W.grabbing());
      }
      S.advance(1.0 / fps);
      W.advance((float)(1.0 / fps));
      R.setRotation(W.inner(), W.outer());
      T.advance((float)(1.0 / fps));
      R.prepareShape(S.shapeTime());
      R.preparePalette(S.paletteTime(), theme);
    } else {
      R.prepareShape(t0 + f / fps);
      R.preparePalette(t0 + f / fps, theme);
    }
    if (rd) {
      const double tt = touch ? S.shapeTime() : t0 + f / fps;
      R2.prepare(tt, 1.f / fps);
      if (touch && down) {
        if (lastFx < 0) { lastFx = fx; lastFy = fy; }
        R2.paint(lastFx, lastFy, fx, fy);
        lastFx = fx; lastFy = fy;
      } else {
        lastFx = lastFy = -1;
      }
      stepDebt += steps * refresh / fps;
      for (; stepDebt >= 1.0; stepDebt -= 1.0) {
        R2.beginStep();
        for (int b = 0; b < kaleido::Reaction::NBANDS; b++) R2.stepBand(b, 0);
      }
      R2.preparePalette();
      for (int y = 0; y < 240; y++) R2.renderRowRange(quad.data(), y, 0, R.rowLength(y));
    } else {
      for (int y = 0; y < 240; y++) R.renderRow(quad.data(), y, theme);
    }
    bool stretching = false;
    if (touch && !rd) {
      float px, py;
      T.pull(px, py);
      float along, across;
      T.areaFor(px, py, along, across);
      stretching = X.prepare(T.centreX(), T.centreY(), px, py, along, across);
      if (stretching)
        for (int y = 0; y < X.height(); y++) X.renderRow(quad.data(), patch.data(), spans.data() + 2 * y, y);
    }
    auto b = std::chrono::high_resolution_clock::now();
    renderMs += std::chrono::duration<double, std::milli>(b - a).count();

    for (int y = 0; y < 480; y++) {
      int qy = y < 240 ? 239 - y : y - 240;
      for (int x = 0; x < 480; x++) {
        int qx = x < 240 ? 239 - x : x - 240;
        uint16_t c = quad[qy * 240 + qx];
        if (stretching && y >= X.y0() && y < X.y0() + X.height() &&
            x - X.x0() >= spans[2 * (y - X.y0())] && x - X.x0() < spans[2 * (y - X.y0()) + 1])
          c = patch[(y - X.y0()) * kaleido::StretchWarp::PATCH + (x - X.x0())];  // unmirrored patch
        uint8_t* p = &frame[(y * 480 + x) * 3];
        p[0] = ((c >> 11) & 31) * 255 / 31;
        p[1] = ((c >> 5) & 63) * 255 / 63;
        p[2] = (c & 31) * 255 / 31;
      }
    }
    if (touch && down) {  // translucent "finger" dot
      for (int y = (int)fy - 28; y <= (int)fy + 28; y++)
        for (int x = (int)fx - 28; x <= (int)fx + 28; x++) {
          if (x < 0 || y < 0 || x >= 480 || y >= 480) continue;
          if ((x - fx) * (x - fx) + (y - fy) * (y - fy) > 28 * 28) continue;
          uint8_t* p = &frame[(y * 480 + x) * 3];
          p[0] = (p[0] + 230) / 2; p[1] = (p[1] + 170) / 2; p[2] = (p[2] + 150) / 2;
        }
    }
    fwrite(frame.data(), 1, frame.size(), stdout);
  }
  fprintf(stderr, "frames=%d avg host render=%.3f ms\n", n, renderMs / n);
  return 0;
}
