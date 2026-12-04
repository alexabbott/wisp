// board.h - Waveshare ESP32-S3-Touch-LCD-2.1 display driver (480x480 ST7701, RGB565)
//
// The panel runs in "no frame buffer" mode: the RGB peripheral streams out of two
// small bounce buffers in internal SRAM, and an interrupt refills them by mirroring
// a 240x240 quadrant image into full 480-pixel lines. Two quadrant buffers give
// tear-free double buffering, with buffer swaps happening exactly at frame start.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace board {

static constexpr int W  = 480;
static constexpr int H  = 480;
static constexpr int QW = 240;

// Pixel clock. 16 MHz with the porches below gives about 58.5 Hz refresh.
static constexpr uint32_t PCLK_HZ = 16 * 1000 * 1000;

// Brings up the IO expander, the ST7701 controller, the RGB interface and the
// backlight. Returns false if a memory allocation or driver call failed.
bool begin(uint8_t backlightPercent = 100);

// Quadrant buffer that is free to draw into (240x240 RGB565, row-major).
// Upper-left of the quadrant is the screen centre; +x goes right, +y goes down.
uint16_t* backBuffer();

// Optional patch drawn on top of the mirrored quadrant at its real screen
// position (not mirrored), for effects that only happen in one place. Belongs
// to the back buffer: fill it, call setBackPatch(), then present(). Stride is
// PATCH_MAX pixels. Call setBackPatch(0, 0, 0, 0) for frames without a patch.
static constexpr int PATCH_MAX = 256;
uint16_t* backPatch();
// Per patch row, the part of the row that is shown: spans[2*row] .. spans[2*row+1]
// (patch x, end exclusive). Fill alongside the patch rows.
int16_t* backPatchSpans();
void setBackPatch(int x0, int y0, int w, int h);

// Hands the back buffer to the display. It's shown from the next refresh, then
// this function returns once the previous front buffer is free to draw into again.
// Blocks for at most one refresh period.
void present();

// Display refresh counter (incremented at the start of every scanned-out frame).
uint32_t refreshCount();

// Refresh period in seconds, derived from the timing configuration.
float refreshPeriod();

void setBacklight(uint8_t percent);

// ---- touch (CST820 capacitive controller, single point) ----
// Call after begin(). Returns false if the controller doesn't answer.
bool touchBegin();
// Polls the controller. Returns true while a finger is down; x/y are screen
// pixels (0..479). Takes ~0.2 ms (I2C), so call it from a low-priority task.
bool touchRead(int& x, int& y);

}  // namespace board
