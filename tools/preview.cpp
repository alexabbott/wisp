// Desktop preview for the kaleidoscope renderer.
//
// Renders frames with the exact same code that runs on the ESP32 (kaleido.h),
// mirrors the quadrant to a full 480x480 frame exactly like the display driver
// does, applies the round display mask, and writes raw RGB24 frames to stdout.
//
// Build:  clang++ -O2 -std=c++17 -I.. preview.cpp -o preview
// Usage:  ./preview <seconds> <fps> [start_time] [touch] [mode] > frames.rgb
//         mode = 0 kaleidoscope (default), 1 neon tunnel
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
#include "../tunnel.h"
#include "../tunnel.cpp"
#include <math.h>

static kaleido::Renderer R;
static kaleido::Tunnel   U;
static kaleido::Stir     S;
static kaleido::Spin     W;
static kaleido::Stretch  T;
static kaleido::StretchWarp X;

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
  int   mode    = argc > 5 ? atoi(argv[5]) : 0;  // 0 kaleidoscope, 1 tunnel
  if (!R.begin(malloc) || !U.begin(R, malloc)) return 1;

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
      U.setRotation(W.inner(), W.outer());
      T.advance((float)(1.0 / fps));
      if (mode) { U.prepareShape(S.shapeTime()); U.preparePalette(S.paletteTime()); }
      else R.prepareFrame(S.shapeTime(), S.paletteTime());
    } else {
      if (mode) { U.prepareShape(t0 + f / fps); U.preparePalette(t0 + f / fps); }
      else R.prepareFrame(t0 + f / fps);
    }
    for (int y = 0; y < 240; y++) { if (mode) U.renderRow(quad.data(), y); else R.renderRow(quad.data(), y); }
    bool stretching = false;
    if (touch) {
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
