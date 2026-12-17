// board.h - display and touch driver interface (one implementation per board)
//
//   board.cpp            Waveshare ESP32-S3-Touch-LCD-2.1     (480x480 ST7701 RGB LCD)
//   board_amoled175.cpp  Waveshare ESP32-S3-Touch-AMOLED-1.75 (466x466 CO5300 QSPI AMOLED)
//
// Both drivers show a mirrored quadrant image: the app renders one QWxQW
// quadrant and the driver mirrors it into full screen lines on the way out.
// Two quadrant buffers give tear-free double buffering.
//
// 2.1" LCD: the RGB panel runs in "no frame buffer" mode; it streams out of two
// small bounce buffers in internal SRAM that an interrupt refills, and buffer
// swaps happen exactly at frame start.
// 1.75" AMOLED: the panel has its own frame memory; a task assembles mirrored
// lines into DMA buffers and streams each finished frame over QSPI, timed
// against the panel's tearing-effect signal so the update never shows a seam.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "board_select.h"

namespace board {

static constexpr int W  = WISP_SCREEN;
static constexpr int H  = WISP_SCREEN;
static constexpr int QW = WISP_QW;
static constexpr int QSTRIDE = WISP_QSTRIDE;  // quadrant buffer row stride (pixels)

#if defined(WISP_BOARD_LCD21)
// Pixel clock. 16 MHz with the porches below gives about 58.5 Hz refresh.
static constexpr uint32_t PCLK_HZ = 16 * 1000 * 1000;
#endif

// Brings up the display (and on the LCD board the IO expander and backlight).
// Returns false if a memory allocation or driver call failed.
bool begin(uint8_t backlightPercent = 100);

// Quadrant buffer that is free to draw into (QWxQW RGB565, row stride QSTRIDE).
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
// Blocks for at most a couple of refresh periods.
void present();

// Display refresh counter (incremented at the start of every panel refresh).
uint32_t refreshCount();

// Refresh period in seconds.
float refreshPeriod();

void setBacklight(uint8_t percent);

// Average time to send one frame to the panel, in ms (0 on boards that scan
// out continuously).
float transferMs();

// ---- streaming: full screen, unmirrored (racing the display) ----
// Instead of a mirrored quadrant, the app renders full screen lines in chunks
// of STREAM_LINES, just ahead of the display. The chunks live in a ring that
// reuses the quadrant buffers' memory (no full frame buffer: PSRAM is too slow
// to write and read a whole frame 60 times a second), so in this mode the
// quadrant buffers, patches and present() are not used.
// Chunk sequence numbers run on from 0 after streamStart(): frame f, chunk n
// (lines n*STREAM_LINES ...) is seq = f * STREAM_CHUNKS + n. Every frame must
// be rendered completely, in order (several renderers may work on a frame's
// chunks at once).
static constexpr int STREAM_LINES  = 16;
static constexpr int STREAM_CHUNKS = (H + STREAM_LINES - 1) / STREAM_LINES;
// Switches to streaming. Call instead of a present(), after the last one.
// (The first frames may show black while the ring fills.)
bool streamStart();
// Back to the quadrant buffers: returns once the display has stopped reading
// the ring and the quadrant buffers are cleared to black. Call after the last
// chunk of a frame has been released; then render and present() as usual.
void streamStop();
// Waits until chunk seq may be written; returns its pixels (stride W, RGB565
// in the board's pixel order), or nullptr if streaming isn't running.
uint16_t* streamAcquire(uint32_t seq);
// Marks chunk seq as finished.
void streamRelease(uint32_t seq);
// Internal RAM the ring doesn't use (the quadrant buffers' leftover), free for
// the app while streaming. Sets bytes (0 if there's none).
void* streamScratch(size_t& bytes);

// ---- tilt (QMI8658 accelerometer) ----
// Call after touchBegin() (same I2C bus). Returns false if there's no IMU.
bool imuBegin();
// Latest acceleration in g, in the IMU's own axes. ~0.3 ms (I2C), so call it
// from the touch task.
bool imuRead(float& ax, float& ay, float& az);

// ---- touch (single point; CST820 on the LCD, CST9217 on the AMOLED) ----
// Call after begin(). Returns false if the controller doesn't answer.
bool touchBegin();
// Polls the controller. Returns true while a finger is down; x/y are screen
// pixels (0..W-1). Takes ~0.2 ms (I2C), so call it from a low-priority task.
bool touchRead(int& x, int& y);

// ---- battery (AXP2101 fuel gauge on the AMOLED, voltage divider on GPIO4 on the LCD) ----
// Call after touchBegin() (the AMOLED's PMIC shares the touch I2C bus).
// Returns false if the battery can't be read on this board.
bool batteryBegin();
// Charge in percent (0..100), or -1 if there's no battery or it can't be read.
// Call from the touch task (it uses the same I2C bus as touchRead()).
int batteryPercent();

}  // namespace board
