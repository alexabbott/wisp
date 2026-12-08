// board_select.h - which Waveshare board to build for
//
//   * ESP32-S3-Touch-LCD-2.1     480x480 RGB LCD (default)
//   * ESP32-S3-Touch-AMOLED-1.75 466x466 QSPI AMOLED
//
// To build for the AMOLED, uncomment the line below (Arduino IDE), or pass
// -DWISP_BOARD_AMOLED175 to the compiler (arduino-cli:
//   --build-property "compiler.cpp.extra_flags=-DWISP_BOARD_AMOLED175").
#pragma once
#include <stdint.h>

// #define WISP_BOARD_AMOLED175

#if defined(WISP_BOARD_AMOLED175)
#define WISP_SCREEN  466   // screen width = height (px)
#define WISP_QSTRIDE 234   // quadrant buffer row stride (px); even so rows stay 4-byte aligned
#define WISP_PIXEL_BE 1    // pixels stored byte-swapped (big-endian), as the panel takes them
#define WISP_PACKED_QUAD 1 // quadrant rows packed to the round screen (see quadRow())
#define WISP_TOUCH_UNEVEN 1 // touch reports arrive every 17 or 33 ms (smoothed in stretch.h)
#else
#define WISP_BOARD_LCD21
#define WISP_SCREEN  480
#define WISP_QSTRIDE 240
#define WISP_PIXEL_BE 0
#define WISP_PACKED_QUAD 0
#define WISP_TOUCH_UNEVEN 0
#endif

#define WISP_QW (WISP_SCREEN / 2)  // rendered quadrant width = height

// Scales a length tuned on the 480 px screen to this screen (exact on 480).
#define WISP_PX(v) ((v) * ((float)WISP_SCREEN / 480.f))

// Pixel byte order. On boards whose display link wants big-endian pixels
// (WISP_PIXEL_BE) every colour is stored byte-swapped, so frames go out without
// a per-pixel swap; code that does arithmetic on pixels converts with pixelToRgb() and
// rgbToPixel().
static inline uint32_t pixelSwap(uint32_t c) { return ((c >> 8) & 0xFF) | ((c & 0xFF) << 8); }
static inline uint32_t pixelToRgb(uint32_t c) { return WISP_PIXEL_BE ? pixelSwap(c) : c; }
static inline uint16_t rgbToPixel(uint32_t c) { return (uint16_t)(WISP_PIXEL_BE ? pixelSwap(c) : c); }

// Quadrant buffer layout. Pixel x of quadrant row y is at buf[quadRow(y) + x].
// Normally rows have a fixed stride (WISP_QSTRIDE). On round panels
// (WISP_PACKED_QUAD) each row only holds the pixels inside the circle, which
// saves a quarter of the memory and lets both buffers fit in internal RAM:
// row y is [pad][quadLen(y) pixels][pad (1-2 px)], every row starting 4-byte
// aligned, and the pads stay black. Anything that samples the buffer must keep
// x <= quadLen(y) (x == quadLen(y) reads the black pad).
#if WISP_PACKED_QUAD
namespace quadlayout {
extern uint32_t g_row[WISP_QW];  // quadRow(y) | quadLen(y) << 24
extern uint32_t g_pixels;        // buffer size in pixels (pads included)
void init();                     // fills the table (same circle test as the renderer)
}
static inline int quadRow(int y) { return (int)(quadlayout::g_row[y] & 0xFFFFFF); }
static inline int quadLen(int y) { return (int)(quadlayout::g_row[y] >> 24); }
#else
static inline int quadRow(int y) { return y * WISP_QSTRIDE; }
#endif
