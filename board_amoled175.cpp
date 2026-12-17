// board_amoled175.cpp - Waveshare ESP32-S3-Touch-AMOLED-1.75 display and touch driver
//
// Panel: CO5300 AMOLED controller, 466x466, RGB565 over QSPI. Unlike the RGB LCD
// on the 2.1" board, the panel keeps its own frame memory and refreshes itself,
// so every frame is sent to it in full (434 KB). A transfer task does that while
// the app renders the next frame into the other quadrant buffer: it mirrors the
// quadrant into full lines (byte-swapped, as the panel wants big-endian pixels),
// pastes the stretch patch on top, and streams the lines out over DMA.
//
// Tear-free: the panel raises its TE (tearing effect) pin at the start of each
// refresh. Sending is faster than the panel's scan, so a frame is sent either
// right at TE (the write stays ahead of the scan) or late enough in the refresh
// that the scan finishes before the write catches up with it (the frame then
// shows from the next refresh, written ahead of that scan). Only the window in
// between would show a seam, and the transfer task never starts in it.
//
// Pin map and init sequence come from Waveshare's demo code and BSP for this board.
#include "board.h"
#if defined(WISP_BOARD_AMOLED175)

#include <Arduino.h>
#include <Wire.h>
#include <string.h>
#include "battery.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace quadlayout {
uint32_t g_row[WISP_QW];
uint32_t g_pixels = 0;
void init() {
  int raw = 0;  // start of row y in the buffer (its leading pad); kept even
  for (int y = 0; y < WISP_QW; y++) {
    const float dy = y + 0.5f;
    int len = 0;
    for (int x = 0; x < WISP_QW; x++) {  // same test as kaleido::Renderer::begin()
      const float dx = x + 0.5f;
      if (dx * dx + dy * dy < (float)(WISP_QW * WISP_QW)) len = x + 1;
    }
    // app pointer = buffer + 1, so pixel x sits at buffer[raw + 1 + x] = app[raw + x]
    g_row[y] = (uint32_t)raw | ((uint32_t)len << 24);
    raw += (len + 2 + 1) & ~1;  // leading pad + pixels + at least one trailing pad
  }
  g_pixels = raw + 2;
}
}  // namespace quadlayout

namespace board {

static_assert(QW & 1, "the line assembly below assumes an odd quadrant width (466 / 2)");
static_assert(WISP_PACKED_QUAD, "this driver uses the packed quadrant layout");

// ---------------------------------------------------------------- packed quadrant layout

// ---------------------------------------------------------------- pins
static constexpr int PIN_LCD_SCLK = 38;
static constexpr int PIN_LCD_D0 = 4, PIN_LCD_D1 = 5, PIN_LCD_D2 = 6, PIN_LCD_D3 = 7;
static constexpr int PIN_LCD_CS  = 12;
static constexpr int PIN_LCD_RST = 39;
static constexpr int PIN_LCD_TE  = 13;
static constexpr int PIN_I2C_SDA = 15, PIN_I2C_SCL = 14;
static constexpr int PIN_TP_INT  = 11, PIN_TP_RST = 40;

// ---------------------------------------------------------------- QSPI link
static constexpr spi_host_device_t HOST = SPI2_HOST;
static constexpr uint32_t QSPI_HZ  = 80 * 1000 * 1000;  // 40 MB/s: a full frame in ~11 ms
static constexpr int CHUNK_LINES   = 16;                  // lines per DMA transfer
static constexpr int NBUF          = 2;                   // line buffers in flight
static constexpr int CHUNK_BYTES   = W * CHUNK_LINES * 2;

static spi_device_handle_t s_dev = nullptr;
static uint32_t* s_line[NBUF] = {};
static spi_transaction_ext_t s_trans[NBUF];

static inline void csLow()  { gpio_set_level((gpio_num_t)PIN_LCD_CS, 0); }
static inline void csHigh() { gpio_set_level((gpio_num_t)PIN_LCD_CS, 1); }

// Register write: opcode 0x02, then the command in the middle byte of a 24-bit
// address, then up to 4 parameter bytes, all on a single data line.
static void writeCmd(uint8_t cmd, const uint8_t* data = nullptr, int n = 0) {
  spi_transaction_t t;
  memset(&t, 0, sizeof(t));
  t.flags = n > 0 ? SPI_TRANS_USE_TXDATA : 0;
  t.cmd = 0x02;
  t.addr = (uint32_t)cmd << 8;
  if (n > 4) n = 4;
  for (int i = 0; i < n; i++) t.tx_data[i] = data[i];
  t.length = n * 8;
  csLow();
  spi_device_polling_transmit(s_dev, &t);
  csHigh();
}
static void writeCmd8(uint8_t cmd, uint8_t v) { writeCmd(cmd, &v, 1); }

// {cmd, n, data..., delay_ms}; terminated by n = 0xFF
static const uint8_t CO5300_INIT[] = {
  0xFE, 1, 0x20, 0,
  0x19, 1, 0x10, 0,
  0x1C, 1, 0xA0, 0,
  0xFE, 1, 0x00, 0,
  0xC4, 1, 0x80, 0,                            // SPI mode control (QSPI)
  0x3A, 1, 0x55, 0,                            // 16 bits per pixel
  0x35, 1, 0x00, 0,                            // TE on (v-blank only)
  0x53, 1, 0x20, 0,
  0x51, 1, 0x00, 0,                            // brightness 0 until the first frame is in
  0x63, 1, 0xFF, 0,
  0x2A, 4, 0x00, 0x06, 0x01, 0xD7, 0,          // columns 6..471 (the glass starts at column 6)
  0x2B, 4, 0x00, 0x00, 0x01, 0xD1, 0,          // rows 0..465
  0x11, 0, 120,                                // sleep out
  0x00, 0xFF,
};

// ---------------------------------------------------------------- frame buffers
// Quadrant rows are stored with a 1 pixel pad in front (quadrant x at row[1 + x])
// so the mirrored halves of a 466 px line can both be built from aligned 32-bit reads.
static uint16_t* s_quad[2] = {nullptr, nullptr};  // buffer bases (pad included)
static int s_back = 1;                            // buffer the app draws into
static volatile int s_sending = 0;                // buffer being sent
struct PatchRect { int16_t x0, y0, w, h; };
static uint16_t* s_patch[2] = {nullptr, nullptr};  // in PSRAM
static PatchRect s_patchRect[2] = {};              // h == 0: no patch
static int16_t s_patchSpan[2][PATCH_MAX * 2];

static SemaphoreHandle_t s_frameReady = nullptr;  // present() -> transfer task
static SemaphoreHandle_t s_idle = nullptr;        // transfer task -> present()
static TaskHandle_t s_xferTask = nullptr;

// ---------------------------------------------------------------- refresh timing (TE)
static volatile uint32_t s_refresh = 0;
static volatile int64_t  s_teUs = 0;       // time of the latest refresh start
static volatile bool     s_waitTE = false;  // transfer task wants a notification at TE
static int64_t s_periodUs = 16667;          // measured refresh period
static int64_t s_xferUs = 12000;            // recent frame transfer time (with margin)
static esp_timer_handle_t s_fallbackTimer = nullptr;
static SemaphoreHandle_t s_refreshSem = nullptr;   // given at every refresh start (paces present())
static uint32_t s_lastPresentRefresh = 0;

static inline void IRAM_ATTR onRefresh(BaseType_t* woken) {
  s_refresh = s_refresh + 1;
  s_teUs = esp_timer_get_time();
  if (s_refreshSem) xSemaphoreGiveFromISR(s_refreshSem, woken);
  if (s_waitTE && s_xferTask) {
    s_waitTE = false;
    vTaskNotifyGiveFromISR(s_xferTask, woken);
  }
}
static void IRAM_ATTR onTE() {
  BaseType_t woken = pdFALSE;
  onRefresh(&woken);
  if (woken == pdTRUE) portYIELD_FROM_ISR();
}
// Used only if the TE pin never toggles: a 60 Hz software tick instead.
static void onFallbackTick(void*) {
  s_refresh = s_refresh + 1;
  s_teUs = esp_timer_get_time();
  if (s_refreshSem) xSemaphoreGive(s_refreshSem);
  if (s_waitTE && s_xferTask) {
    s_waitTE = false;
    xTaskNotifyGive(s_xferTask);
  }
}

// ---------------------------------------------------------------- line assembly
static_assert(WISP_PIXEL_BE, "the app must store pixels big-endian for this driver");

// Builds screen lines y .. y+lines-1 into dst. Pixels are already big-endian
// (WISP_PIXEL_BE), so this is just copying: mirrored on the left, straight on the right.
// Hand-written copy loops (zero-overhead loops; GCC's -Os code is ~2x slower).
// Each is a separate function so the caller's loops never share LBEG/LEND/LCOUNT.
// d[i] = s[i], i < n
static void __attribute__((noinline)) IRAM_ATTR copyWords(uint32_t* d, const uint32_t* s, int n) {
  uint32_t a, b, c;
  __asm__ volatile(
      "srli   %[c], %[n], 1        \n"
      "loopnez %[c], 1f            \n"
      "l32i   %[a], %[s], 0        \n"
      "l32i   %[b], %[s], 4        \n"
      "addi   %[s], %[s], 8        \n"
      "s32i   %[a], %[d], 0        \n"
      "s32i   %[b], %[d], 4        \n"
      "addi   %[d], %[d], 8        \n"
      "1:                          \n"
      "bbci   %[n], 0, 2f          \n"
      "l32i   %[a], %[s], 0        \n"
      "s32i   %[a], %[d], 0        \n"
      "2:                          \n"
      : [a] "=&r"(a), [b] "=&r"(b), [c] "=&r"(c), [s] "+r"(s), [d] "+r"(d)
      : [n] "r"(n)
      : "memory");
}
// d[i] = s[-i] with its two pixels swapped, i < n
static void __attribute__((noinline)) IRAM_ATTR copyWordsMirrored(uint32_t* d, const uint32_t* s, int n) {
  uint32_t a, b, c;
  __asm__ volatile(
      "ssai   16                   \n"
      "srli   %[c], %[n], 1        \n"
      "loopnez %[c], 1f            \n"
      "l32i   %[a], %[s], 0        \n"
      "l32i   %[b], %[s], -4       \n"
      "addi   %[s], %[s], -8       \n"
      "src    %[a], %[a], %[a]     \n"
      "src    %[b], %[b], %[b]     \n"
      "s32i   %[a], %[d], 0        \n"
      "s32i   %[b], %[d], 4        \n"
      "addi   %[d], %[d], 8        \n"
      "1:                          \n"
      "bbci   %[n], 0, 2f          \n"
      "l32i   %[a], %[s], 0        \n"
      "src    %[a], %[a], %[a]     \n"
      "s32i   %[a], %[d], 0        \n"
      "2:                          \n"
      : [a] "=&r"(a), [b] "=&r"(b), [c] "=&r"(c), [s] "+r"(s), [d] "+r"(d)
      : [n] "r"(n)
      : "memory");
}
// d[i] = 0, i < n
static void __attribute__((noinline)) IRAM_ATTR zeroWords(uint32_t* d, int n) {
  uint32_t c;
  const uint32_t z = 0;
  __asm__ volatile(
      "srli   %[c], %[n], 1        \n"
      "loopnez %[c], 1f            \n"
      "s32i   %[z], %[d], 0        \n"
      "s32i   %[z], %[d], 4        \n"
      "addi   %[d], %[d], 8        \n"
      "1:                          \n"
      "bbci   %[n], 0, 2f          \n"
      "s32i   %[z], %[d], 0        \n"
      "2:                          \n"
      : [c] "=&r"(c), [d] "+r"(d)
      : [n] "r"(n), [z] "r"(z)
      : "memory");
}

// Per line-buffer line: how many words at each end are known to be black
// already, so the black corners outside the circle aren't rewritten every frame.
static uint8_t s_blackWords[NBUF][CHUNK_LINES];

// Builds screen lines y .. y+lines-1 into line buffer b. Pixels are already big-endian
// (WISP_PIXEL_BE), so this is just copying: mirrored on the left, straight on the right.
static void __attribute__((noinline)) IRAM_ATTR assemble(int b, const uint16_t* quad, int y, int lines,
                               const PatchRect& pr, const uint16_t* patch, const int16_t* spans) {
  constexpr int MID = (QW - 1) / 2;  // output pair that holds the two centre pixels
  uint32_t* dst = s_line[b];
  for (int l = 0; l < lines; l++, y++, dst += W / 2) {
    const int qy = (y < QW) ? (QW - 1 - y) : (y - QW);
    const uint32_t rw = quadlayout::g_row[qy];
    const uint16_t* row16 = quad + (rw & 0xFFFFFF);  // row16[1 + x] = quadrant pixel x
    const uint32_t* row = (const uint32_t*)row16;
    // word j (1..jmax) holds pixels 2j-1, 2j (or the black pad); beyond it is black
    const int jmax = (int)(rw >> 24) >> 1;
    const int k0 = MID - jmax;  // black words at each end of the line
    const int known = s_blackWords[b][l];
    if (k0 > known) {
      zeroWords(dst + known, k0 - known);
      zeroWords(dst + W / 2 - k0, k0 - known);
    }
    int black = k0;
    // left half, mirrored: pair k holds quadrant pixels (2*(MID-k)+1, 2*(MID-k)) reversed
    copyWordsMirrored(dst + k0, row + jmax, jmax);
    // centre pair: quadrant pixel 0 on both sides of the centre line
    const uint32_t c = row16[1];
    dst[MID] = c | (c << 16);
    // right half, straight
    copyWords(dst + MID + 1, row + 1, jmax);
    // unmirrored patch on top
    const int py = y - pr.y0;
    if ((unsigned)py < (unsigned)pr.h) {
      const int16_t* sp = spans + 2 * py;
      if (sp[1] > sp[0]) {
        const uint16_t* src = patch + py * PATCH_MAX;
        uint16_t* d = (uint16_t*)dst + pr.x0;
        memcpy(d + sp[0], src + sp[0], (sp[1] - sp[0]) * sizeof(uint16_t));
        const int p0 = pr.x0 + sp[0], p1 = pr.x0 + sp[1];  // screen pixels written [p0, p1)
        const int lw = p0 >> 1, rw2 = (W / 2 - 1) - ((p1 - 1) >> 1);
        if (lw < black) black = lw;
        if (rw2 < black) black = rw2;
      }
    }
    s_blackWords[b][l] = (uint8_t)black;
  }
}

// Sends quadrant buffer idx to the panel as one full frame.
static void sendFrame(int idx) {
  const uint16_t* quad = s_quad[idx];
  const PatchRect pr = s_patchRect[idx];
  const uint16_t* patch = s_patch[idx];
  const int16_t* spans = s_patchSpan[idx];
  int inflight = 0, n = 0;
  csLow();
  for (int y = 0; y < H; y += CHUNK_LINES, n++) {
    const int lines = (H - y < CHUNK_LINES) ? (H - y) : CHUNK_LINES;
    const int b = n % NBUF;
    if (inflight == NBUF) {
      spi_transaction_t* done;
      spi_device_get_trans_result(s_dev, &done, portMAX_DELAY);
      inflight--;
    }
    assemble(b, quad, y, lines, pr, patch, spans);
    spi_transaction_ext_t& t = s_trans[b];
    memset(&t, 0, sizeof(t));
    if (n == 0) {  // memory write (0x2C) from the window start, pixels on all four lines
      t.base.flags = SPI_TRANS_MODE_QIO;
      t.base.cmd = 0x32;
      t.base.addr = 0x002C00;
    } else {       // continuation: CS stays low, data only
      t.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
    }
    t.base.tx_buffer = s_line[b];
    t.base.length = lines * W * 16;
    spi_device_queue_trans(s_dev, &t.base, portMAX_DELAY);
    inflight++;
  }
  while (inflight) {
    spi_transaction_t* done;
    spi_device_get_trans_result(s_dev, &done, portMAX_DELAY);
    inflight--;
  }
  csHigh();
}

// Waits until starting a transfer now can't show a seam (see the top of the file).
static void waitForSafeStart() {
  static constexpr int64_t AT_TE_US = 300;    // "right at TE"
  static constexpr int64_t MARGIN_US = 1000;
  for (;;) {
    const int64_t P = s_periodUs, X = s_xferUs;
    int64_t a = (esp_timer_get_time() - s_teUs) % P;
    // late start: the write must not catch up with the current scan
    const int64_t late = P - X + MARGIN_US;
    if (late < P && (a <= AT_TE_US || a >= late)) return;
    s_waitTE = true;
    if (late < P) {
      const int64_t waitUs = late - a;  // until the late window opens (or TE, whichever first)
      ulTaskNotifyTake(pdTRUE, (TickType_t)(waitUs / (1000 * portTICK_PERIOD_MS)) + 1);
    } else {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));  // writes slower than the scan: TE only
      s_waitTE = false;
      return;
    }
    s_waitTE = false;
  }
}

static volatile uint32_t s_xferAccumUs = 0, s_xferFrames = 0;

static inline void updateXferStats(int64_t dt) {
  // keep a slowly decaying maximum of the transfer time
  s_xferUs = dt + 300 > s_xferUs ? dt + 300 : s_xferUs - (s_xferUs - dt - 300) / 32;
  s_xferAccumUs = s_xferAccumUs + (uint32_t)dt;
  s_xferFrames = s_xferFrames + 1;
}

// ---------------------------------------------------------------- streaming (see board.h)
// The ring's slots are carved out of the two quadrant buffers (internal, DMA
// capable). The transfer task sends each slot straight from where the app
// rendered it: no line assembly, so streaming costs core 0 almost nothing.
static constexpr int SLOTS_MAX = 16;
static uint16_t* s_slot[SLOTS_MAX] = {};
static int s_nslots = 0;
static size_t s_qbytes = 0;
static volatile bool s_stream = false, s_streamStop = false;
static volatile uint32_t s_sent = 0;                // chunks sent: seq < s_sent may be reused
static volatile uint32_t s_ready[SLOTS_MAX] = {};    // seq + 1 of the finished chunk in each slot
static volatile uint32_t s_waitSeq = 0xFFFFFFFFu;    // chunk the transfer task waits for
static SemaphoreHandle_t s_chunkSem = nullptr;       // app -> transfer task: s_waitSeq is ready
static SemaphoreHandle_t s_slotSem[2] = {};          // transfer task -> app (per core): slot free
static volatile bool s_slotWait[2] = {};

static inline void wakeProducers() {
  for (int c = 0; c < 2; c++)
    if (s_slotWait[c]) { s_slotWait[c] = false; xSemaphoreGive(s_slotSem[c]); }
}
// Waits until chunk seq is ready; false if streaming should stop.
static bool waitChunk(uint32_t seq) {
  volatile uint32_t* r = &s_ready[seq % s_nslots];
  while (*r != seq + 1) {
    if (s_streamStop) return false;
    s_waitSeq = seq;
    __sync_synchronize();
    if (*r == seq + 1) break;
    xSemaphoreTake(s_chunkSem, pdMS_TO_TICKS(20));
  }
  s_waitSeq = 0xFFFFFFFFu;
  return true;
}

static void runStream() {
  uint32_t seq = 0;  // first chunk of the next frame
  for (;;) {
    if (!waitChunk(seq)) return;
    // one frame per refresh, started where it can't show a seam
    while (s_refresh == s_lastPresentRefresh) {
      if (xSemaphoreTake(s_refreshSem, pdMS_TO_TICKS(50)) != pdTRUE) break;
    }
    s_lastPresentRefresh = s_refresh;
    waitForSafeStart();
    const int64_t t0 = esp_timer_get_time();
    int inflight = 0;
    bool stop = false;
    auto retire = [&](TickType_t wait) {
      spi_transaction_t* done;
      if (spi_device_get_trans_result(s_dev, &done, wait) != ESP_OK) return false;
      inflight--;
      s_sent = s_sent + 1;
      wakeProducers();
      return true;
    };
    csLow();
    for (int n = 0; n < STREAM_CHUNKS; n++) {
      const uint32_t q = seq + n;
      // while the chunk isn't ready, hand finished slots back to the app
      while (s_ready[q % s_nslots] != q + 1 && inflight && retire(0)) {}
      if (inflight == NBUF) retire(portMAX_DELAY);
      if (!waitChunk(q)) { stop = true; break; }
      const int y = n * STREAM_LINES;
      const int lines = (H - y < STREAM_LINES) ? (H - y) : STREAM_LINES;
      spi_transaction_ext_t& t = s_trans[n % NBUF];
      memset(&t, 0, sizeof(t));
      if (n == 0) {
        t.base.flags = SPI_TRANS_MODE_QIO;
        t.base.cmd = 0x32;
        t.base.addr = 0x002C00;
      } else {
        t.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
      }
      t.base.tx_buffer = s_slot[q % s_nslots];
      t.base.length = lines * W * 16;
      spi_device_queue_trans(s_dev, &t.base, portMAX_DELAY);
      inflight++;
    }
    while (inflight) retire(portMAX_DELAY);
    csHigh();
    if (stop) return;
    updateXferStats(esp_timer_get_time() - t0);
    seq += STREAM_CHUNKS;
  }
}

bool streamStart() {
  if (s_nslots < 3 || s_stream) return false;
  if (xSemaphoreTake(s_idle, pdMS_TO_TICKS(200)) != pdTRUE) return false;  // last frame sent
  for (int i = 0; i < SLOTS_MAX; i++) s_ready[i] = 0;
  s_sent = 0;
  s_waitSeq = 0xFFFFFFFFu;
  s_streamStop = false;
  s_stream = true;
  xSemaphoreGive(s_frameReady);
  return true;
}

void streamStop() {
  if (!s_stream) return;
  s_streamStop = true;
  xSemaphoreGive(s_chunkSem);
  xSemaphoreTake(s_idle, portMAX_DELAY);
  s_stream = false;
  for (int i = 0; i < 2; i++) memset(s_quad[i], 0, s_qbytes);  // the pads must be black again
  xSemaphoreGive(s_idle);
}

uint16_t* streamAcquire(uint32_t seq) {
  if (!s_stream) return nullptr;
  const int c = xPortGetCoreID() & 1;
  while ((uint32_t)(seq - s_sent) >= (uint32_t)s_nslots) {
    if (s_streamStop) return nullptr;
    s_slotWait[c] = true;
    __sync_synchronize();
    if ((uint32_t)(seq - s_sent) < (uint32_t)s_nslots) { s_slotWait[c] = false; break; }
    xSemaphoreTake(s_slotSem[c], pdMS_TO_TICKS(20));
  }
  return s_slot[seq % s_nslots];
}

void* streamScratch(size_t& bytes) {
  const size_t used = (size_t)(s_nslots / 2) * CHUNK_BYTES;  // slots in the second buffer
  bytes = 0;
  if (!s_stream || s_nslots < 2 || used >= s_qbytes) return nullptr;
  bytes = s_qbytes - used;
  return (uint8_t*)s_quad[1] + used;
}

void streamRelease(uint32_t seq) {
  __sync_synchronize();  // pixels before the flag
  s_ready[seq % s_nslots] = seq + 1;
  __sync_synchronize();
  if (s_waitSeq == seq) xSemaphoreGive(s_chunkSem);
}

static void xferTask(void*) {
  for (;;) {
    xSemaphoreTake(s_frameReady, portMAX_DELAY);
    if (s_stream) {  // streamStart(): stream until streamStop()
      runStream();
      xSemaphoreGive(s_idle);
      continue;
    }
    waitForSafeStart();
    const int64_t t0 = esp_timer_get_time();
    sendFrame(s_sending);
    const int64_t dt = esp_timer_get_time() - t0;
    xSemaphoreGive(s_idle);
    updateXferStats(dt);
  }
}

// ---------------------------------------------------------------- public API
uint16_t* backBuffer() { return s_quad[s_back] + 1; }
uint16_t* backPatch() { return s_patch[s_back]; }
int16_t* backPatchSpans() { return s_patchSpan[s_back]; }

void setBackPatch(int x0, int y0, int w, int h) {
  if (!s_patch[s_back] || w <= 0 || h <= 0) { s_patchRect[s_back] = {0, 0, 0, 0}; return; }
  if (x0 < 0) { w += x0; x0 = 0; }
  if (y0 < 0) { h += y0; y0 = 0; }
  if (w > PATCH_MAX) w = PATCH_MAX;
  if (h > PATCH_MAX) h = PATCH_MAX;
  if (x0 + w > W) w = W - x0;
  if (y0 + h > H) h = H - y0;
  if (w <= 0 || h <= 0) { s_patchRect[s_back] = {0, 0, 0, 0}; return; }
  s_patchRect[s_back] = {(int16_t)x0, (int16_t)y0, (int16_t)w, (int16_t)h};
}

uint32_t refreshCount() { return s_refresh; }
float refreshPeriod() { return (float)s_periodUs * 1e-6f; }

// Average frame transfer time (ms) since the last call; for the stats line.
float transferMs() {
  static uint32_t lastUs = 0, lastN = 0;
  const uint32_t us = s_xferAccumUs, n = s_xferFrames;
  const float r = n != lastN ? (us - lastUs) / 1000.f / (n - lastN) : 0.f;
  lastUs = us; lastN = n;
  return r;
}

void present() {
  __sync_synchronize();  // pixel writes must land before the hand-off
  if (xSemaphoreTake(s_idle, pdMS_TO_TICKS(200)) != pdTRUE) return;  // display stuck: don't deadlock
  // At most one frame per panel refresh: the app's animation clock assumes it,
  // and it leaves core 1 idle time for the rest of the sketch.
  while (s_refresh == s_lastPresentRefresh) {
    if (xSemaphoreTake(s_refreshSem, pdMS_TO_TICKS(50)) != pdTRUE) break;
  }
  s_lastPresentRefresh = s_refresh;
  s_sending = s_back;
  xSemaphoreGive(s_frameReady);
  s_back ^= 1;  // the other buffer has been sent and is free again
}

// Only safe before the first present() (shares the bus with the transfer task).
void setBacklight(uint8_t percent) {
  if (percent > 100) percent = 100;
  if (s_dev) writeCmd8(0x51, (uint8_t)((uint32_t)percent * 255 / 100));
}

bool begin(uint8_t backlightPercent) {
  // Quadrant buffers first, while internal SRAM is unfragmented.
  quadlayout::init();
  const size_t qbytes = quadlayout::g_pixels * sizeof(uint16_t);
  for (int i = 0; i < 2; i++) {
    s_quad[i] = (uint16_t*)heap_caps_aligned_alloc(4, qbytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_quad[i]) {
      Serial.println("[board] internal RAM low, quadrant buffer in PSRAM");
      s_quad[i] = (uint16_t*)heap_caps_aligned_alloc(32, qbytes, MALLOC_CAP_SPIRAM);
    }
    if (!s_quad[i]) return false;
    memset(s_quad[i], 0, qbytes);
  }
  // streaming ring: whole chunks out of each quadrant buffer (if DMA can read it)
  s_qbytes = qbytes;
  s_nslots = 0;
  for (int i = 0; i < 2; i++) {
    if (!esp_ptr_dma_capable(s_quad[i])) continue;
    for (size_t off = 0; off + CHUNK_BYTES <= qbytes && s_nslots < SLOTS_MAX; off += CHUNK_BYTES)
      s_slot[s_nslots++] = (uint16_t*)((uint8_t*)s_quad[i] + off);
  }
  static_assert(STREAM_LINES == CHUNK_LINES, "stream chunks are DMA transfers");
  s_chunkSem = xSemaphoreCreateBinary();
  for (int c = 0; c < 2; c++) s_slotSem[c] = xSemaphoreCreateBinary();
  Serial.printf("[board] stream ring: %d chunks\n", s_nslots);
  for (int i = 0; i < NBUF; i++) {
    s_line[i] = (uint32_t*)heap_caps_aligned_alloc(4, CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_line[i]) return false;
  }
  for (int i = 0; i < 2; i++) {
    s_patch[i] = (uint16_t*)heap_caps_aligned_alloc(32, PATCH_MAX * PATCH_MAX * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (!s_patch[i]) Serial.println("[board] no PSRAM for overlay patch (stretch disabled)");
  }
  Serial.println("[board] buffers ok");

  // QSPI bus (CS is driven by hand so it can stay low across a whole frame)
  gpio_config_t io;
  memset(&io, 0, sizeof(io));
  io.pin_bit_mask = (1ULL << PIN_LCD_CS) | (1ULL << PIN_LCD_RST);
  io.mode = GPIO_MODE_OUTPUT;
  gpio_config(&io);
  csHigh();

  spi_bus_config_t bus;
  memset(&bus, 0, sizeof(bus));
  bus.sclk_io_num = PIN_LCD_SCLK;
  bus.data0_io_num = PIN_LCD_D0;
  bus.data1_io_num = PIN_LCD_D1;
  bus.data2_io_num = PIN_LCD_D2;
  bus.data3_io_num = PIN_LCD_D3;
  bus.data4_io_num = bus.data5_io_num = bus.data6_io_num = bus.data7_io_num = -1;
  bus.max_transfer_sz = CHUNK_BYTES;
  bus.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_QUAD;
  bus.isr_cpu_id = ESP_INTR_CPU_AFFINITY_0;  // keep SPI ISRs off the render core
  esp_err_t err = spi_bus_initialize(HOST, &bus, SPI_DMA_CH_AUTO);
  if (err != ESP_OK) {
    Serial.printf("[board] spi_bus_initialize failed: %s\n", esp_err_to_name(err));
    return false;
  }
  spi_device_interface_config_t dev;
  memset(&dev, 0, sizeof(dev));
  dev.command_bits = 8;
  dev.address_bits = 24;
  dev.mode = 0;
  dev.clock_speed_hz = QSPI_HZ;
  dev.spics_io_num = -1;
  dev.flags = SPI_DEVICE_HALFDUPLEX;
  dev.queue_size = NBUF;
  err = spi_bus_add_device(HOST, &dev, &s_dev);
  if (err != ESP_OK) {
    Serial.printf("[board] spi_bus_add_device failed: %s\n", esp_err_to_name(err));
    return false;
  }

  // reset and init the controller
  gpio_set_level((gpio_num_t)PIN_LCD_RST, 1);
  delay(10);
  gpio_set_level((gpio_num_t)PIN_LCD_RST, 0);
  delay(20);
  gpio_set_level((gpio_num_t)PIN_LCD_RST, 1);
  delay(150);
  const uint8_t* p = CO5300_INIT;
  while (true) {
    const uint8_t cmd = *p++, n = *p++;
    if (n == 0xFF) break;
    writeCmd(cmd, p, n);
    p += n;
    const uint8_t d = *p++;
    if (d) delay(d);
  }
  Serial.println("[board] CO5300 init ok");

  // black frame into the panel memory, then display on
  sendFrame(0);
  writeCmd(0x29);
  delay(20);

  // refresh timing from the TE pin
  s_refreshSem = xSemaphoreCreateBinary();
  pinMode(PIN_LCD_TE, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_LCD_TE), onTE, RISING);
  delay(60);
  const uint32_t r0 = s_refresh;
  const int64_t t0 = esp_timer_get_time();
  delay(500);
  const uint32_t dn = s_refresh - r0;
  if (dn >= 10) {
    s_periodUs = (s_teUs - t0) / dn;  // close enough; refined below
    const uint32_t r1 = s_refresh;
    const int64_t te1 = s_teUs;
    delay(1000);
    if (s_refresh - r1 >= 10) s_periodUs = (s_teUs - te1) / (int64_t)(s_refresh - r1);
    Serial.printf("[board] TE ok: panel refresh %.2f Hz\n", 1e6 / (double)s_periodUs);
  } else {
    detachInterrupt(digitalPinToInterrupt(PIN_LCD_TE));
    Serial.println("[board] no TE signal: using a 60 Hz timer (may tear)");
    esp_timer_create_args_t ta;
    memset(&ta, 0, sizeof(ta));
    ta.callback = onFallbackTick;
    ta.name = "refresh";
    esp_timer_create(&ta, &s_fallbackTimer);
    s_periodUs = 16667;
    esp_timer_start_periodic(s_fallbackTimer, s_periodUs);
  }
  s_xferUs = (int64_t)W * H * 2 * 2 * 1000000LL / QSPI_HZ + 1500;  // estimate until measured

  s_frameReady = xSemaphoreCreateBinary();
  s_idle = xSemaphoreCreateBinary();
  xSemaphoreGive(s_idle);
  // Core 0 alongside the render worker, above it in priority: it needs little
  // CPU (line assembly) but must keep the DMA queue fed.
  xTaskCreatePinnedToCore(xferTask, "kxfer", 4096, nullptr, 15, &s_xferTask, 0);

  setBacklight(backlightPercent);
  return true;
}

// ---------------------------------------------------------------- touch (CST9217)
static constexpr uint8_t CST_ADDR = 0x5A;

static bool cstWriteRead(const uint8_t* w, size_t wn, uint8_t* r, size_t rn) {
  Wire.beginTransmission(CST_ADDR);
  Wire.write(w, wn);
  if (Wire.endTransmission(true) != 0) return false;
  if (!rn) return true;
  if (Wire.requestFrom(CST_ADDR, (uint8_t)rn) != rn) return false;
  for (size_t i = 0; i < rn; i++) r[i] = Wire.read();
  return true;
}

static void cstReset() {
  digitalWrite(PIN_TP_RST, LOW);
  delay(30);
  digitalWrite(PIN_TP_RST, HIGH);
  delay(100);
}

static volatile bool s_touchIrq = false;
static void IRAM_ATTR onTouchIrq() { s_touchIrq = true; }

bool touchBegin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  pinMode(PIN_TP_INT, INPUT);
  pinMode(PIN_TP_RST, OUTPUT);
  cstReset();
  // command mode: read the chip type, then reset back into normal reporting
  const uint8_t enter[2] = {0xD1, 0x01};
  if (!cstWriteRead(enter, 2, nullptr, 0)) return false;
  delay(10);
  const uint8_t qtype[2] = {0xD2, 0x04};
  uint8_t b[4] = {};
  if (!cstWriteRead(qtype, 2, b, 4)) return false;
  Serial.printf("[board] touch: chip 0x%04X project 0x%04X\n", (b[3] << 8) | b[2], (b[1] << 8) | b[0]);
  // back to normal reporting mode
  const uint8_t normal[2] = {0xD1, 0x09};
  cstWriteRead(normal, 2, nullptr, 0);
  delay(10);
  attachInterrupt(digitalPinToInterrupt(PIN_TP_INT), onTouchIrq, FALLING);
  return true;
}

bool touchRead(int& x, int& y) {
  static bool down = false;
  static int lx = 0, ly = 0;
  static uint32_t lastValidMs = 0;
  const uint8_t cmd[2] = {0xD0, 0x00};
  uint8_t b[15];
  const uint32_t now = millis();
  const bool pending = s_touchIrq || digitalRead(PIN_TP_INT) == LOW;
  s_touchIrq = false;
  if (pending && cstWriteRead(cmd, 2, b, sizeof(b))) {
    const uint8_t ack[3] = {0xD0, 0x00, 0xAB};
    cstWriteRead(ack, 3, nullptr, 0);
    if (b[6] == 0xAB && b[0] != 0xAB) {  // fresh, aligned report
      lastValidMs = now;
      const int n = b[5] & 0x7F;
      down = n > 0 && n <= 2 && (b[0] & 0x0F) == 0x06;
      if (down) {
        lx = (b[1] << 4) | (b[3] >> 4);
        ly = (b[2] << 4) | (b[3] & 0x0F);
        if (lx > W - 1) lx = W - 1;
        if (ly > H - 1) ly = H - 1;
        // the touch panel is mounted rotated 180 degrees relative to the display
        lx = W - 1 - lx;
        ly = H - 1 - ly;
      }
    }
  }
  // no fresh report: keep the last state for a moment (reports can be slower than the polling)
  if (down && now - lastValidMs > 120) down = false;
  x = lx; y = ly;
  return down;
}

// ---------------------------------------------------------------- battery (AXP2101 PMIC)
static constexpr uint8_t AXP_ADDR = 0x34;
static bool s_axpOk = false;

static bool axpRead(uint8_t reg, uint8_t& v) {
  Wire.beginTransmission(AXP_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom(AXP_ADDR, (uint8_t)1) != 1) return false;
  v = Wire.read();
  return true;
}

static bool axpSetBits(uint8_t reg, uint8_t bits) {
  uint8_t v;
  if (!axpRead(reg, v)) return false;
  if ((v & bits) == bits) return true;
  Wire.beginTransmission(AXP_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(v | bits));
  return Wire.endTransmission(true) == 0;
}

bool batteryBegin() {
  uint8_t id = 0;
  if (!axpRead(0x03, id)) { Serial.println("[board] AXP2101 not found (no battery level)"); return false; }
  // battery detection, battery voltage ADC and the fuel gauge on (usually already are)
  axpSetBits(0x68, 0x01);
  axpSetBits(0x30, 0x01);
  axpSetBits(0x18, 0x08);
  s_axpOk = true;
  Serial.printf("[board] PMIC: chip id 0x%02X, battery %d%%\n", id, batteryPercent());
  return true;
}

int batteryPercent() {
  if (!s_axpOk) return -1;
  uint8_t st = 0, pct = 0;
  if (!axpRead(0x00, st) || !(st & 0x08)) return -1;  // no battery
  if (axpRead(0xA4, pct) && pct <= 100) return pct;   // fuel gauge
  uint8_t h = 0, l = 0;                               // gauge not ready: estimate from voltage
  if (!axpRead(0x34, h) || !axpRead(0x35, l)) return -1;
  const int mv = ((h & 0x1F) << 8) | l;
  return mv > 2500 ? kaleido::batteryPercentFromVolts(mv * 0.001f) : -1;
}

}  // namespace board

#endif  // WISP_BOARD_AMOLED175
