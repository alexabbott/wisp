// spin.h - "turn the rim" touch interaction (portable, no Arduino dependencies)
//
// Recreates the edge drag from the reference video: put a finger near the rim
// of the round screen and slide it around the edge, and the pattern turns with
// it like a dial. The outer rings follow the finger directly, while the middle
// lags behind, so the mandala twists into a swirl and then untwists as the
// centre catches up. Flick and let go, and it keeps spinning and coasts to a stop.
//
// About the direction: only one quadrant is rendered and the display mirrors it
// into the other three, so a rotation turns one way in two quadrants and the
// other way in the other two. To make the pattern under the finger always move
// with the finger, the direction follows the quadrant the finger is in.
//
// Threading: touch() and advance() may run on different tasks/cores. touch()
// only writes grab state, advance() only writes the rotation it outputs.
#pragma once
#include <math.h>
#include "board_select.h"

namespace kaleido {

class Spin {
 public:
  // ---- tuning ----
  float centerX = WISP_SCREEN * 0.5f, centerY = WISP_SCREEN * 0.5f;  // screen centre (touch coordinates)
  float rimRadius      = WISP_PX(130.f);  // touches starting farther out than this grab the rim (130 of 240 px)
  float followSeconds  = 0.035f; // smoothing of the rim following the finger
  float coastSeconds   = 1.6f;   // how long a flick keeps spinning after release
  float maxCoastSpeed  = 14.f;   // rad/s cap for flicks
  float catchUpSeconds = 0.55f;  // how fast the centre catches up with the rim (untwist)
  float maxTwist       = 2.4f;   // rad: largest rim-vs-centre twist

  // Feed a touch sample. dt = seconds since the previous sample.
  void touch(float dt, bool pressed, float x, float y) {
    if (dt <= 0.f) return;
    const float dx = x - centerX, dy = y - centerY;
    const bool farOut = dx * dx + dy * dy > rimRadius * rimRadius;
    if (pressed && !wasPressed_) startedOnRim_ = farOut;  // touches starting inside stretch instead (stretch.h)
    wasPressed_ = pressed;
    const bool onRim = pressed && startedOnRim_ && farOut;
    if (onRim) {
      const float a = atan2f(dy, dx);
      if (grabbing_) {
        float da = a - lastAngle_;
        if (da > 3.14159265f)  da -= 6.28318531f;
        if (da < -3.14159265f) da += 6.28318531f;
        // rendered angle = +-screen angle depending on the mirrored quadrant
        const float s = ((dx >= 0.f) == (dy >= 0.f)) ? 1.f : -1.f;
        const float d = -s * da;
        grabTotal_ = grabTotal_ + d;
        velocity_ += (d / dt - velocity_) * (1.f - expf(-dt / 0.06f));
      } else {
        velocity_ = 0.f;
      }
      lastAngle_ = a;
    }
    grabbing_ = onRim;
  }

  // Advance by dt seconds of real time (once per rendered frame).
  void advance(float dt) {
    if (dt <= 0.f) return;
    const bool grab = grabbing_;
    if (grab) {
      coastSpeed_ = 0.f;
    } else if (wasGrabbing_) {  // just released: carry the finger's speed
      coastSpeed_ = velocity_;
      if (coastSpeed_ >  maxCoastSpeed) coastSpeed_ =  maxCoastSpeed;
      if (coastSpeed_ < -maxCoastSpeed) coastSpeed_ = -maxCoastSpeed;
    }
    wasGrabbing_ = grab;
    coast_      += coastSpeed_ * dt;
    coastSpeed_ *= expf(-dt / coastSeconds);

    const float target = grabTotal_ + coast_;
    outer_ += (target - outer_) * (1.f - expf(-dt / followSeconds));
    inner_ += (outer_ - inner_) * (1.f - expf(-dt / catchUpSeconds));
    if (outer_ - inner_ >  maxTwist) inner_ = outer_ - maxTwist;
    if (outer_ - inner_ < -maxTwist) inner_ = outer_ + maxTwist;
  }

  float inner() const { return inner_; }   // rotation at the centre (rad)
  float outer() const { return outer_; }   // rotation at the rim (rad)
  bool  grabbing() const { return grabbing_; }

 private:
  // written by touch()
  volatile bool  grabbing_ = false;
  volatile float grabTotal_ = 0.f, velocity_ = 0.f;
  float lastAngle_ = 0.f;
  bool  wasPressed_ = false, startedOnRim_ = false;
  // written by advance()
  bool  wasGrabbing_ = false;
  float coast_ = 0.f, coastSpeed_ = 0.f, outer_ = 0.f, inner_ = 0.f;
};

}  // namespace kaleido
