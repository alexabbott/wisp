// stir.h - touch "stirring" interaction (portable, no Arduino dependencies)
//
// Recreates the interaction in the reference video: the kaleidoscope always
// animates by itself, but touching the screen - and especially rubbing or
// swiping across it - whips it up: shapes morph faster, the symmetry changes
// sooner and the colour scheme flips every fraction of a second. Let go and it
// eases back to its calm idle pace.
//
// Touch input feeds an "energy" level (0..1). Energy speeds up two animation
// clocks: one for the shapes and one for the palette. Both clocks are integrated,
// so changes in speed never cause jumps in the image.
#pragma once
#include <math.h>
#include "board_select.h"

namespace kaleido {

class Stir {
 public:
  // ---- tuning ----
  float holdEnergy    = 0.35f;   // energy while a finger simply rests on the screen
  float turnEnergy    = 0.10f;   // energy while the finger is turning the rim
  float fullSpeedPx   = WISP_PX(900.f);   // finger speed (px/s) that gives full energy
  float attackSeconds = 0.08f;   // how fast energy rises
  float releaseSeconds= 0.9f;    // how fast it settles after letting go
  float shapeBoost    = 2.6f;    // shape clock runs up to (1 + shapeBoost)x
  float paletteBoost  = 9.0f;    // palette clock runs up to (1 + paletteBoost)x

  // Feed a touch sample. dt = seconds since the previous sample.
  // turning = the finger is turning the rim (see spin.h): it then only adds a
  // little energy, so the pattern stays readable while it rotates.
  void touch(float dt, bool pressed, float x, float y, bool turning = false) {
    if (dt <= 0.f) return;
    float target = 0.f;
    if (pressed) {
      float speed = 0.f;
      if (wasPressed_ && !turning) speed = sqrtf((x - lx_) * (x - lx_) + (y - ly_) * (y - ly_)) / dt;
      float s = speed / fullSpeedPx;
      if (s > 1.f) s = 1.f;
      target = turning ? turnEnergy : holdEnergy + (1.f - holdEnergy) * s;
      if (!wasPressed_ && !turning && energy_ < 0.5f) energy_ = 0.5f;  // instant response to a new touch
      lx_ = x; ly_ = y;
    }
    wasPressed_ = pressed;
    const float tau = target > energy_ ? attackSeconds : releaseSeconds;
    energy_ += (target - energy_) * (1.f - expf(-dt / tau));
  }

  // Advance the animation clocks by dt seconds of real time.
  void advance(double dt) {
    const float e = energy_;
    shapeT_   += dt * (1.0 + shapeBoost * e);
    paletteT_ += dt * (1.0 + paletteBoost * e * e + 2.0 * e);
  }

  float  energy() const { return energy_; }
  double shapeTime() const { return shapeT_; }
  double paletteTime() const { return paletteT_; }

 private:
  volatile float energy_ = 0.f;
  bool   wasPressed_ = false;
  float  lx_ = 0.f, ly_ = 0.f;
  double shapeT_ = 0.0, paletteT_ = 0.0;
};

}  // namespace kaleido
