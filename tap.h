// tap.h - "tap the centre" touch gesture (portable, no Arduino dependencies)
//
// A short, still tap near the middle of the screen switches to the next
// animation mode. Taps elsewhere, long presses and drags are ignored, so it
// never gets in the way of rubbing (stir.h), turning the rim (spin.h) or
// stretching (stretch.h).
//
// Threading: touch() runs on the touch task, take() on the render task; the
// only shared state is a counter of pending taps.
#pragma once
#include <stdint.h>

namespace kaleido {

class Tap {
 public:
  // ---- tuning ----
  float centerX = 240.f, centerY = 240.f;  // screen centre (touch coordinates)
  float radius     = 72.f;   // tap must start this close to the centre (screen radius 240)
  float maxSeconds = 0.30f;  // longer presses are not taps
  float maxMove    = 18.f;   // px: moving farther than this turns it into a drag

  // Feed a touch sample. dt = seconds since the previous sample.
  void touch(float dt, bool pressed, float x, float y) {
    if (pressed && !down_) {  // finger down
      const float dx = x - centerX, dy = y - centerY;
      candidate_ = dx * dx + dy * dy <= radius * radius;
      x0_ = x; y0_ = y; held_ = 0.f;
    } else if (pressed) {
      held_ += dt;
      const float mx = x - x0_, my = y - y0_;
      if (held_ > maxSeconds || mx * mx + my * my > maxMove * maxMove) candidate_ = false;
    } else if (down_ && candidate_) {  // finger up after a short still touch
      pending_ = pending_ + 1;
      candidate_ = false;
    }
    down_ = pressed;
  }

  // True once for every completed centre tap.
  bool take() {
    if (pending_ == taken_) return false;
    taken_ = taken_ + 1;
    return true;
  }

 private:
  bool  down_ = false, candidate_ = false;
  float x0_ = 0.f, y0_ = 0.f, held_ = 0.f;
  volatile uint32_t pending_ = 0;  // written by touch()
  volatile uint32_t taken_ = 0;    // written by take()
};

}  // namespace kaleido
