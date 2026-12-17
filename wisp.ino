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
//   reaction.h  the reaction-diffusion mode (portable; reaction.cpp holds its hot loops)
//   starfield.h the hyperspace starfield mode: tilt and touch (portable; starfield.cpp holds its line renderer)
//   tap.h       touch: tap the centre to switch to the next theme / mode
//   stir.h      touch: rub / swipe to speed the animation up
//   spin.h      touch: drag around the rim to turn (and twist) the pattern
//   stretch.h   touch: drag inside the screen to stretch the pattern under the finger
//   battery.h   touch: hold still for 3 s to show the battery level
//   board_select.h      which board to build for
//   board.h             display and touch interface
//   board.cpp           LCD-2.1 driver (tear-free RGB scan-out)
//   board_amoled175.cpp AMOLED-1.75 driver (QSPI transfer timed to the tearing signal)
//   imu.cpp             QMI8658 accelerometer (tilt), both boards
//
// Rendering is split across both CPU cores. Each frame is rendered at full
// screen size (one quadrant computed, mirrored on the way to the panel) and
// shown in sync with the panel refresh. The starfield isn't mirrored: it
// streams full screen chunks just ahead of the display (board.h).
#include <Arduino.h>
#include <atomic>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "board.h"
#include "kaleido.h"
#include "reaction.h"
#include "starfield.h"
#include "stir.h"
#include "spin.h"
#include "stretch.h"
#include "tap.h"
#include "battery.h"

static kaleido::Renderer R;
static kaleido::Reaction RD;   // the reaction-diffusion mode
static kaleido::Starfield SF;  // the starfield mode
static kaleido::Tap      P;     // touch interaction (tap the centre to switch themes / modes)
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
static volatile bool     s_sfBadge = false;  // starfield: draw the battery badge over the chunks
static volatile bool     s_badge = false;  // the patch holds the battery badge (else the stretch)
enum : uint32_t { JOB_PALETTE = 1, JOB_RENDER = 2, JOB_PATCH = 3, JOB_SIM = 4, JOB_STREAM = 5, JOB_SF_MOVE = 6, JOB_SF_SEGS = 7 };
static std::atomic<int>  s_nextRow{0};

// Modes: the kaleidoscope's colour themes (0 classic, 1 night, 2 bubblegum),
// then reaction-diffusion (3), then the starfield (4). A centre tap switches
// to the next one with a ring wipe: the new mode grows out from the centre
// over the old one. (The starfield wipes in and out as black, then streams.)
static constexpr int   kReaction    = kaleido::Renderer::NTHEMES;
static constexpr int   kStarfield   = kReaction + 1;
static constexpr int   kModes       = kStarfield + 1;
static constexpr float kWipeSeconds = 0.6f;
static volatile int    s_mode = 0, s_prevMode = 0;
static const char* const kThemeNames[] = {"classic", "night", "bubblegum", "reaction", "starfield"};
static_assert(sizeof(kThemeNames) / sizeof(kThemeNames[0]) == kModes, "one name per mode");
static_assert(kaleido::Reaction::LUTN == kaleido::LUTN, "palette slices assume equal LUT sizes");
static volatile int    s_wipeRi = -1;  // wipe radius (1/RSUB px), -1 = no wipe

// Reaction-diffusion: simulation steps per frame, adapted to the time left
// in the frame; the finger position (from the touch task) paints into it.
static constexpr int   kSimStepsMin = 2, kSimStepsMax = 24;
static volatile int    s_simSteps = 8;
static volatile uint32_t s_finger = 0;  // bit 31 down, bits 16..30 y, bits 0..15 x (screen px)

// Starfield: tilt (gravity along the screen axes, in g; from the touch task)
// and the streaming state.
static bool              s_imuOk = false;
static volatile float    s_tiltX = 0.f, s_tiltY = 0.f;
static volatile float    s_accel[3] = {0.f, 0.f, 0.f};  // raw IMU reading (stats / calibration)
static volatile bool     s_streaming = false;
static volatile uint32_t s_streamBase = 0;  // seq of chunk 0 of the frame being rendered
static volatile uint32_t s_chunkUsAccum = 0;  // CPU time in SF.renderChunk (both cores)
// IMU axes -> screen axes (gravity, so the opposite of the measured acceleration)
static inline void tiltFromAccel(float ax, float ay, float az, float& gx, float& gy) {
  (void)az;
  gx = -ax;
  gy = -ay;
}

// stats (written by render task, read by loop)
static volatile uint32_t s_frames = 0;
static volatile uint32_t s_renderUsAccum = 0;
static volatile uint32_t s_prepUsAccum = 0;

static inline void renderRange(int mode, uint16_t* buf, int y, int xa, int xb) {
  if (xa >= xb) return;
  if (mode == kReaction)       RD.renderRowRange(buf, y, xa, xb);
  else if (mode == kStarfield) memset(buf + quadRow(y) + xa, 0, (xb - xa) * sizeof(uint16_t));  // streams later
  else                         R.renderRowRange(buf, y, xa, xb, mode);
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
    const int m = k < kPalSlices ? mode : prev;
    if (m == kReaction)     RD.preparePalette(i0, i0 + kPalSlice);
    else if (m < kReaction) R.preparePalette(t, m, i0, i0 + kPalSlice);
  }
}

// One reaction-diffusion step's bands, shared by both cores (worker = 0 on
// core 1, 1 on core 0).
static void simBands(int worker) {
  int b;
  while ((b = s_nextRow.fetch_add(1, std::memory_order_relaxed)) < kaleido::Reaction::NBANDS) RD.stepBand(b, worker);
}

// The starfield's chunks for one frame, shared by both cores (worker = 0 on
// core 1, 1 on core 0), each written into the display's ring as it frees up.
static void streamChunks(int worker) {
  const uint32_t base = s_streamBase;
  uint32_t busy = 0;
  int n;
  while ((n = s_nextRow.fetch_add(1, std::memory_order_relaxed)) < board::STREAM_CHUNKS) {
    uint16_t* buf = board::streamAcquire(base + n);
    if (!buf) continue;
    const uint32_t t = micros();
    SF.renderChunk(buf, n, worker);
    if (s_sfBadge) {  // the battery badge, drawn over the lines it covers
      const int y0 = n * board::STREAM_LINES;
      for (int i = 0; i < board::STREAM_LINES && y0 + i < WISP_SCREEN; i++) B.overlayLine(buf + i * WISP_SCREEN, y0 + i);
    }
    busy += micros() - t;
    board::streamRelease(base + n);
  }
  __atomic_fetch_add((uint32_t*)&s_chunkUsAccum, busy, __ATOMIC_RELAXED);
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
    else if (job == JOB_SIM)   simBands(1);
    else if (job == JOB_STREAM) streamChunks(1);
    else if (job == JOB_SF_MOVE) SF.moveStars(1);
    else if (job == JOB_SF_SEGS) SF.buildSegments(1);
    else                    renderRows(s_target);
    xSemaphoreGive(s_workerDone);
  }
}

// Core 1: prepares, renders (with the worker) and presents frames.
static void renderTask(void*) {
  const double period = board::refreshPeriod();
  uint32_t lastTarget = board::refreshCount();
  float wipeT = 0.f;
  float lastFx = -1.f, lastFy = -1.f;  // finger at the last frame (reaction mode)
  uint32_t lastFrameUs = micros();
  uint32_t streamFrame = 0;
  double starTime = 0;
  for (;;) {
    // the wipe into the starfield is done: stream from now on
    if (s_mode == kStarfield && s_wipeRi < 0 && !s_streaming) {
      SF.reset(micros());
      streamFrame = 0;
      s_streaming = board::streamStart();
      if (!s_streaming) Serial.println("streaming unavailable: starfield stays dark");
      size_t scratch = 0;
      void* mem = s_streaming ? board::streamScratch(scratch) : nullptr;
      SF.useAccumulators(scratch >= kaleido::Starfield::accumulatorBytes() ? mem : nullptr);
      lastFrameUs = micros() - (uint32_t)(period * 1e6);
    }
    uint32_t t0 = micros();
    // Advance the animation clocks to the refresh this frame will appear on, so
    // motion stays perfectly even (touch energy changes the clock speed).
    uint32_t target = board::refreshCount() + 1;
    int32_t gap = (int32_t)(target - lastTarget);  // > 1: the last frame missed its refresh
    if (s_streaming) {  // paced by the ring rather than present(): whole refreshes since the last frame
      gap = (int32_t)((t0 - lastFrameUs) / (period * 1e6) + 0.5);
      gap = gap < 1 ? 1 : (gap > 4 ? 4 : gap);
    }
    lastFrameUs = t0;
    const double dt = gap * period;
    S.advance(dt);
    W.advance((float)dt);
    R.setRotation(W.inner(), W.outer());
    T.advance((float)dt);
    // centre tap: start a wipe to the next mode (ignored while one is running)
    if (P.take() && s_wipeRi < 0) {
      if (s_streaming) {  // back to the quadrant buffers (black), the next mode wipes in over it
        SF.useAccumulators(nullptr);
        board::streamStop();
        s_streaming = false;
        s_sfBadge = false;
      }
      s_prevMode = s_mode;
      s_mode = (s_mode + 1) % kModes;
      if (s_mode == kReaction) RD.reset(micros());
      wipeT = 0.f;
      s_wipeRi = 0;
    } else if (s_wipeRi >= 0) {
      wipeT += (float)dt;
      const float wp = kaleido::smooth01(wipeT / kWipeSeconds);
      s_wipeRi = wp >= 1.f ? -1 : (int)(wp * (kaleido::NR + 16 * kaleido::RSUB));
    }
    lastTarget = target;

    static uint32_t battSeen = 0;  // held still for 3 s: show the battery level
    if (s_battShows != battSeen) { battSeen = s_battShows; B.show(s_battPct); }

    float tapX, tapY;
    const bool otherTap = P.takeOther(tapX, tapY);  // a tap away from the centre (only the starfield uses it)

    if (s_streaming) {  // ---- starfield: prepare, then render the chunks into the display's ring
      const uint32_t f = s_finger;
      starTime += dt;
      if (otherTap) SF.burst(tapX, tapY);
      // prepare: the stars and their segments split over both cores
      SF.prepareBegin((float)dt, (float)starTime, s_tiltX, s_tiltY, (f >> 31) != 0,
                      (float)(f & 0xFFFF), (float)((f >> 16) & 0x7FFF), S.energy());
      xTaskNotify(s_workerTask, JOB_SF_MOVE, eSetValueWithOverwrite);
      SF.moveStars(0);
      xSemaphoreTake(s_workerDone, portMAX_DELAY);
      SF.prepareMid();
      xTaskNotify(s_workerTask, JOB_SF_SEGS, eSetValueWithOverwrite);
      SF.buildSegments(0);
      xSemaphoreTake(s_workerDone, portMAX_DELAY);
      SF.sortSegments();
      s_prepUsAccum = s_prepUsAccum + (micros() - t0);
      s_streamBase = streamFrame * board::STREAM_CHUNKS;
      s_sfBadge = B.advance((float)dt);  // drawn over the streamed lines it covers
      s_nextRow.store(0, std::memory_order_release);
      xTaskNotify(s_workerTask, JOB_STREAM, eSetValueWithOverwrite);
      streamChunks(0);
      xSemaphoreTake(s_workerDone, portMAX_DELAY);
      streamFrame++;
      s_renderUsAccum = s_renderUsAccum + (micros() - t0);
      s_frames = s_frames + 1;
      continue;
    }

    float px, py;
    T.pull(px, py);
    float along, across;
    T.areaFor(px, py, along, across);
    // held still for 3 s: show the battery level (it takes the patch while it shows)
    const bool badge = board::backPatch() && B.advance((float)dt);
    const bool rdNow = s_mode == kReaction;  // simulate (the old mode keeps its last state while wiping)
    const bool stretching = s_mode < kReaction && !badge && board::backPatch() && X.prepare(T.centreX(), T.centreY(), px, py, along, across);
    if (rdNow) {
      RD.prepare(S.shapeTime(), (float)dt);
      const uint32_t f = s_finger;
      if (f >> 31) {  // the finger drops V along its path
        const float fx = (float)(f & 0xFFFF), fy = (float)((f >> 16) & 0x7FFF);
        if (lastFx < 0.f) { lastFx = fx; lastFy = fy; }
        RD.paint(lastFx, lastFy, fx, fy);
        lastFx = fx; lastFy = fy;
      } else {
        lastFx = lastFy = -1.f;
      }
    }
    s_paletteT = S.paletteTime();
    s_palJobs = (s_wipeRi >= 0 && s_prevMode != s_mode) ? 2 : 1;
    s_nextPal.store(0, std::memory_order_release);
    xTaskNotify(s_workerTask, JOB_PALETTE, eSetValueWithOverwrite);
    const bool kaleidoNow = s_mode < kReaction || (s_wipeRi >= 0 && s_prevMode < kReaction);
    if (kaleidoNow) R.prepareShape(S.shapeTime());
    preparePalettes(s_paletteT);
    xSemaphoreTake(s_workerDone, portMAX_DELAY);
    if (rdNow) {  // the simulation steps, each split between the cores
      const int steps = s_simSteps;
      for (int i = 0; i < steps; i++) {
        RD.beginStep();
        s_nextRow.store(0, std::memory_order_release);
        xTaskNotify(s_workerTask, JOB_SIM, eSetValueWithOverwrite);
        simBands(0);
        xSemaphoreTake(s_workerDone, portMAX_DELAY);
      }
    }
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

    const uint32_t workUs = micros() - t0;
    s_renderUsAccum = s_renderUsAccum + workUs;
    if (rdNow) {  // fit the step count to the frame: back off quickly, creep up slowly
      const float use = workUs * 1e-6f / (float)period;
      int n = s_simSteps;
      if (gap > 1)          n -= 2;
      else if (use > 0.86f) n -= 1;
      else if (use < 0.74f) n += 1;
      s_simSteps = n < kSimStepsMin ? kSimStepsMin : (n > kSimStepsMax ? kSimStepsMax : n);
    }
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
    s_finger = down ? (1u << 31) | ((uint32_t)(y & 0x7FFF) << 16) | (uint32_t)(x & 0xFFFF) : 0u;
    if (s_imuOk) {  // tilt, smoothed over ~0.12 s
      float ax, ay, az, gx, gy;
      if (board::imuRead(ax, ay, az)) {
        s_accel[0] = ax; s_accel[1] = ay; s_accel[2] = az;
        tiltFromAccel(ax, ay, az, gx, gy);
        const float k = dt / (0.12f + dt);
        s_tiltX = s_tiltX + (gx - s_tiltX) * k;
        s_tiltY = s_tiltY + (gy - s_tiltY) * k;
      }
    }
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
  Serial.println("\nwisp: starting (tap the centre to switch modes)");

  if (!board::begin(100)) {
    Serial.println("Display init failed");
    for (;;) delay(1000);
  }
  if (!R.begin(geometryAlloc)) {
    Serial.println("Out of memory for geometry table");
    for (;;) delay(1000);
  }
  if (!RD.begin(geometryAlloc)) {
    Serial.println("Out of memory for the reaction-diffusion grid");
    for (;;) delay(1000);
  }
  if (!SF.begin(geometryAlloc)) {
    Serial.println("Out of memory for the starfield");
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
  else {
    s_battOk = board::batteryBegin();
    s_imuOk = board::imuBegin();
  }

  s_workerDone = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(workerTask, "kworker", 4096, nullptr, 10, &s_workerTask, 0);
  if (s_touchOk && xTaskCreatePinnedToCore(touchTask, "ktouch", 4096, nullptr, 5, nullptr, 0) != pdPASS)
    Serial.println("touch task: not enough internal memory");
  Serial.printf("free internal before the render task: %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  // Last: the render task outranks setup() on this core and can keep it from
  // getting back here for a long time, so everything else must exist already.
  xTaskCreatePinnedToCore(renderTask, "krender", 6144, nullptr, 10, nullptr, 1);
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
    if (s_mode == kReaction) Serial.printf("  sim steps: %d  generation: %d", (int)s_simSteps, RD.generation());
    static uint32_t lastChunk = 0;
    const uint32_t cu = s_chunkUsAccum;
    if (s_streaming) Serial.printf("  chunks: %.2f ms cpu  stars: %d  streak scale: %.2f  tilt: %.2f %.2f  (accel %.2f %.2f %.2f)",
                                   (cu - lastChunk) / 1000.0f / df, SF.visible(), SF.streakScale(), (float)s_tiltX, (float)s_tiltY,
                                   (float)s_accel[0], (float)s_accel[1], (float)s_accel[2]);
    lastChunk = cu;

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
