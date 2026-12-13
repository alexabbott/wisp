// wisp - animated kaleidoscope for Waveshare ESP32-S3 round touch displays
//
// Supported boards (pick one in board_select.h; the 2.1" LCD is the default):
//   ESP32-S3-Touch-LCD-2.1      480x480 RGB LCD
//   ESP32-S3-Touch-AMOLED-1.75  466x466 QSPI AMOLED  (#define WISP_BOARD_AMOLED175)
//
// Arduino IDE settings (Tools menu):
//   Board:            ESP32S3 Dev Module
//   PSRAM:            OPI PSRAM
//   Flash Size:       16MB (128Mb)
//   CPU Frequency:    240MHz
//   Partition Scheme: any 16MB scheme (e.g. 3MB APP/9.9MB FATFS)
//   LCD-2.1:
//     USB CDC On Boot:  Disabled  (Serial log goes via the CH343 USB-UART port)
//   AMOLED-1.75 (the only USB port is the ESP32-S3's own):
//     USB Mode:         USB-OTG (TinyUSB)
//     USB CDC On Boot:  Enabled
//     Upload Mode:      USB-OTG CDC (TinyUSB)
//     The default "Hardware CDC and JTAG" USB mode floods core 0 with interrupts
//     while the display transfers run, so frames drop and serial stalls.
//
// Files:
//   kaleido.h   the renderer, with three colour themes (portable; also used by tools/preview.cpp)
//   tap.h       touch: tap the centre to switch themes
//   stir.h      touch: rub / swipe to speed the animation up
//   spin.h      touch: drag around the rim to turn (and twist) the pattern
//   stretch.h   touch: drag inside the screen to stretch the pattern under the finger
//   battery.h   touch: hold still for 3 s to show the battery level
//   board_select.h      which board to build for
//   board.h             display and touch interface
//   board.cpp           LCD-2.1 driver (tear-free RGB scan-out)
//   board_amoled175.cpp AMOLED-1.75 driver (QSPI transfer timed to the tearing signal)
//
// Rendering is split across both CPU cores. Each frame is rendered at full
// screen size (one quadrant computed, mirrored on the way to the panel) and
// shown in sync with the panel refresh.
#include <Arduino.h>
#include <atomic>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "board.h"
#include "kaleido.h"
#include "stir.h"
#include "spin.h"
#include "stretch.h"
#include "tap.h"
#include "battery.h"

static kaleido::Renderer R;
static kaleido::Tap      P;     // touch interaction (tap the centre to switch themes)
static kaleido::Stir     S;     // touch interaction (rub / swipe to whip it up)
static kaleido::Spin     W;     // touch interaction (drag around the rim to turn it)
static kaleido::Stretch  T;     // touch interaction (drag inside to stretch it)
static kaleido::StretchWarp X;  // resamples the stretched patch
static kaleido::Hold     H;     // touch interaction (hold still for 3 s to show the battery)
static kaleido::BatteryBadge B;  // draws the battery level into the patch
static volatile int      s_battPct = -1;     // last reading (touch task)
static volatile uint32_t s_battShows = 0;    // completed holds (touch task)
static_assert(board::PATCH_MAX >= kaleido::BatteryBadge::MAXW, "patch too small for the battery badge");
static volatile bool     s_touchOk = false;
static bool              s_battOk = false;

static TaskHandle_t      s_workerTask = nullptr;
static SemaphoreHandle_t s_workerDone = nullptr;
static uint16_t* volatile s_target = nullptr;
static volatile double    s_paletteT = 0;
static uint16_t* volatile s_patch = nullptr;
static int16_t* volatile s_patchSpans = nullptr;
static volatile bool     s_badge = false;  // the patch holds the battery badge (else the stretch)
enum : uint32_t { JOB_PALETTE = 1, JOB_RENDER = 2, JOB_PATCH = 3 };
static std::atomic<int>  s_nextRow{0};

// Colour themes (0 classic, 1 night, 2 bubblegum). A centre tap switches to the next one with
// a ring wipe: the new theme grows out from the centre over the old one.
static constexpr int   kModes       = kaleido::Renderer::NTHEMES;
static constexpr float kWipeSeconds = 0.6f;
static volatile int    s_mode = 0, s_prevMode = 0;
static const char* const kThemeNames[] = {"classic", "night", "bubblegum"};
static volatile int    s_wipeRi = -1;  // wipe radius (1/RSUB px), -1 = no wipe

// stats (written by render task, read by loop)
static volatile uint32_t s_frames = 0;
static volatile uint32_t s_renderUsAccum = 0;
static volatile uint32_t s_prepUsAccum = 0;

static inline void renderRange(int mode, uint16_t* buf, int y, int xa, int xb) {
  if (xa >= xb) return;
  R.renderRowRange(buf, y, xa, xb, mode);
}

static void renderRows(uint16_t* buf) {
  const int mode = s_mode, prev = s_prevMode, wipe = s_wipeRi;
  int y;
  while ((y = s_nextRow.fetch_add(1, std::memory_order_relaxed)) < kaleido::QW) {
    const int n = R.rowLength(y);
    if (wipe < 0) { renderRange(mode, buf, y, 0, n); continue; }
    // [new mode | dark ring | old mode]; radius increases along the row
    const uint32_t* g = R.geometry() + R.rowOffset(y);
    const int band = 3 * kaleido::RSUB;
    const int x1 = kaleido::Renderer::firstAtLeast(g, n, wipe - band + 1);
    const int x2 = kaleido::Renderer::firstAtLeast(g, n, wipe + band);
    renderRange(mode, buf, y, 0, x1);
    for (int x = x1; x < x2; x++) buf[quadRow(y) + x] = 0;
    renderRange(prev, buf, y, x2, n);
  }
}

// The palette LUT(s) are built in slices shared by both cores: core 0 starts
// at once, core 1 joins when it has prepared the shape.
static constexpr int kPalSlice = 64, kPalSlices = kaleido::LUTN / kPalSlice;
static std::atomic<int> s_nextPal{0};
static volatile int     s_palJobs = 1;  // 1 = current theme, 2 = also the old one (wipe)

static void preparePalettes(double t) {
  const int mode = s_mode, prev = s_prevMode, jobs = s_palJobs;
  int k;
  while ((k = s_nextPal.fetch_add(1, std::memory_order_relaxed)) < jobs * kPalSlices) {
    const int i0 = (k % kPalSlices) * kPalSlice;
    R.preparePalette(t, k < kPalSlices ? mode : prev, i0, i0 + kPalSlice);
  }
}

// Fills the unmirrored patch out of the finished quadrant: the battery badge
// while it shows, otherwise the stretch.
static void patchRows() {
  const uint16_t* quad = s_target;
  uint16_t* patch = s_patch;
  int16_t* const s_spans = s_patchSpans;
  int y;
  if (s_badge) {
    const int h = B.height();
    while ((y = s_nextRow.fetch_add(1, std::memory_order_relaxed)) < h)
      B.renderRow(quad, patch, board::PATCH_MAX, s_spans + 2 * y, y);
    return;
  }
  const int h = X.height();
  while ((y = s_nextRow.fetch_add(1, std::memory_order_relaxed)) < h) X.renderRow(quad, patch, s_spans + 2 * y, y);
}

// Core 0: builds the palette and helps render each frame.
static void workerTask(void*) {
  for (;;) {
    uint32_t job = 0;
    xTaskNotifyWait(0, 0xFFFFFFFF, &job, portMAX_DELAY);
    if (job == JOB_PALETTE) preparePalettes(s_paletteT);
    else if (job == JOB_PATCH) patchRows();
    else                    renderRows(s_target);
    xSemaphoreGive(s_workerDone);
  }
}

// Core 1: prepares, renders (with the worker) and presents frames.
static void renderTask(void*) {
  const double period = board::refreshPeriod();
  uint32_t lastTarget = board::refreshCount();
  float wipeT = 0.f;
  for (;;) {
    uint32_t t0 = micros();
    // Advance the animation clocks to the refresh this frame will appear on, so
    // motion stays perfectly even (touch energy changes the clock speed).
    uint32_t target = board::refreshCount() + 1;
    const double dt = (double)(int32_t)(target - lastTarget) * period;
    S.advance(dt);
    W.advance((float)dt);
    R.setRotation(W.inner(), W.outer());
    T.advance((float)dt);
    // centre tap: start a wipe to the next mode (ignored while one is running)
    if (P.take() && s_wipeRi < 0) {
      s_prevMode = s_mode;
      s_mode = (s_mode + 1) % kModes;
      wipeT = 0.f;
      s_wipeRi = 0;
    } else if (s_wipeRi >= 0) {
      wipeT += (float)dt;
      const float wp = kaleido::smooth01(wipeT / kWipeSeconds);
      s_wipeRi = wp >= 1.f ? -1 : (int)(wp * (kaleido::NR + 16 * kaleido::RSUB));
    }
    float px, py;
    T.pull(px, py);
    float along, across;
    T.areaFor(px, py, along, across);
    // held still for 3 s: show the battery level (it takes the patch while it shows)
    static uint32_t battSeen = 0;
    if (s_battShows != battSeen) { battSeen = s_battShows; B.show(s_battPct); }
    const bool badge = board::backPatch() && B.advance((float)dt);
    const bool stretching = !badge && board::backPatch() && X.prepare(T.centreX(), T.centreY(), px, py, along, across);
    lastTarget = target;
    s_paletteT = S.paletteTime();
    s_palJobs = (s_wipeRi >= 0 && s_prevMode != s_mode) ? 2 : 1;
    s_nextPal.store(0, std::memory_order_release);
    xTaskNotify(s_workerTask, JOB_PALETTE, eSetValueWithOverwrite);
    R.prepareShape(S.shapeTime());
    preparePalettes(s_paletteT);
    xSemaphoreTake(s_workerDone, portMAX_DELAY);
    s_prepUsAccum = s_prepUsAccum + (micros() - t0);

    uint16_t* back = board::backBuffer();
    s_target = back;
    s_nextRow.store(0, std::memory_order_release);
    xTaskNotify(s_workerTask, JOB_RENDER, eSetValueWithOverwrite);
    renderRows(back);
    xSemaphoreTake(s_workerDone, portMAX_DELAY);

    if (badge || stretching) {  // resample the patch out of the finished quadrant
      s_badge = badge;
      s_patch = board::backPatch();
      s_patchSpans = board::backPatchSpans();
      s_nextRow.store(0, std::memory_order_release);
      xTaskNotify(s_workerTask, JOB_PATCH, eSetValueWithOverwrite);
      patchRows();
      xSemaphoreTake(s_workerDone, portMAX_DELAY);
      if (badge) board::setBackPatch(B.x0(), B.y0(), B.width(), B.height());
      else       board::setBackPatch(X.x0(), X.y0(), X.width(), X.height());
    } else {
      board::setBackPatch(0, 0, 0, 0);
    }

    s_renderUsAccum = s_renderUsAccum + (micros() - t0);
    board::present();
    s_frames = s_frames + 1;
  }
}

// Polls the touch controller at 100 Hz and feeds the stir, spin, stretch, tap and hold models.
static void touchTask(void*) {
  TickType_t last = xTaskGetTickCount();
  uint32_t prevUs = micros();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    int x = 0, y = 0;
    bool down = board::touchRead(x, y);
    uint32_t now = micros();
    const float dt = (now - prevUs) * 1e-6f;
    W.touch(dt, down, (float)x, (float)y);
    T.touch(dt, down, (float)x, (float)y);
    S.touch(dt, down, (float)x, (float)y, W.grabbing());
    P.touch(dt, down, (float)x, (float)y);
    if (H.touch(dt, down, (float)x, (float)y)) {  // held still for 3 s
      s_battPct = s_battOk ? board::batteryPercent() : -1;
      s_battShows = s_battShows + 1;
    }
    prevUs = now;
  }
}

static void* geometryAlloc(size_t bytes) {
  // Prefer fast internal SRAM if there's plenty left, otherwise PSRAM (read sequentially, so still quick).
  if (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > bytes + 48 * 1024) {
    void* p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (p) return p;
  }
  return heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
}

void setup() {
  Serial.begin(115200);
  for (uint32_t t0 = millis(); !Serial && millis() - t0 < 3000;) delay(10);
  delay(1500);  // give the host time to (re)open the port
  Serial.println("\nwisp: starting (tap the centre to switch themes)");

  if (!board::begin(100)) {
    Serial.println("Display init failed");
    for (;;) delay(1000);
  }
  if (!R.begin(geometryAlloc)) {
    Serial.println("Out of memory for geometry table");
    for (;;) delay(1000);
  }
#if WISP_PACKED_QUAD
  for (int y = 0; y < kaleido::QW; y++)
    if (R.rowLength(y) > quadLen(y)) { Serial.printf("quadrant layout mismatch at row %d\n", y); break; }
#endif
  Serial.printf("geometry table: %u bytes, free internal: %u, free PSRAM: %u\n",
                (unsigned)R.geometryBytes(),
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
  Serial.printf("panel refresh: %.2f Hz\n", 1.0f / board::refreshPeriod());

  s_touchOk = board::touchBegin();
  if (!s_touchOk) Serial.println("Touch controller not found (animation still runs)");
  else s_battOk = board::batteryBegin();

  s_workerDone = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(workerTask, "kworker", 4096, nullptr, 10, &s_workerTask, 0);
  xTaskCreatePinnedToCore(renderTask, "krender", 6144, nullptr, 10, nullptr, 1);
  if (s_touchOk) xTaskCreatePinnedToCore(touchTask, "ktouch", 4096, nullptr, 5, nullptr, 0);
  Serial.printf("running; free internal: %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

static void printStats() {
  static uint32_t lastMs = 0, lastFrames = 0, lastUs = 0, lastPrep = 0;
  uint32_t now = millis();
  uint32_t f = s_frames, us = s_renderUsAccum, pu = s_prepUsAccum;
  uint32_t df = f - lastFrames;
  if (df) {
    Serial.printf("fps: %.1f  render: %.2f ms/frame (prepare %.2f)  theme: %s  folds: %d",
                  df * 1000.0f / (now - lastMs), (us - lastUs) / 1000.0f / df,
                  (pu - lastPrep) / 1000.0f / df, kThemeNames[s_mode], R.foldCount());
    const float xfer = board::transferMs();
    if (xfer > 0.f) Serial.printf("  transfer: %.2f ms", xfer);
    Serial.println();
    Serial.printf("  touch energy: %.2f  rim: %.2f rad (twist %.2f)%s%s\n", S.energy(), W.outer(),
                  W.outer() - W.inner(), W.grabbing() ? "  [turning]" : "", T.dragging() ? "  [stretching]" : "");
  } else {
    Serial.printf("no frames yet (refresh count %u)\n", (unsigned)board::refreshCount());
  }
  lastMs = now; lastFrames = f; lastUs = us; lastPrep = pu;
}

void loop() {
  delay(2000);
  printStats();
}
