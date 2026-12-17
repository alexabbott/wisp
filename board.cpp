// board.cpp - Waveshare ESP32-S3-Touch-LCD-2.1 display driver
// Pin map and ST7701 init sequence come from Waveshare's demo code for this board.
#include "board.h"
#if defined(WISP_BOARD_LCD21)

#include <Arduino.h>
#include <Wire.h>
#include <string.h>
#include "battery.h"

#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace board {

// ---------------------------------------------------------------- pins
static constexpr int PIN_I2C_SDA  = 15;
static constexpr int PIN_I2C_SCL  = 7;
static constexpr int PIN_SPI_SCK  = 2;   // ST7701 3-wire SPI (init only)
static constexpr int PIN_SPI_MOSI = 1;
static constexpr int PIN_BL       = 6;   // backlight PWM

static constexpr int PIN_HSYNC = 38, PIN_VSYNC = 39, PIN_DE = 40, PIN_PCLK = 41;
// D0..D4 = B0..B4, D5..D10 = G0..G5, D11..D15 = R0..R4
static const int PIN_DATA[16] = {5, 45, 48, 47, 21, 14, 13, 12, 11, 10, 9, 46, 3, 8, 18, 17};

// RGB timing (from the Waveshare demo)
static constexpr int HPW = 8, HBP = 10, HFP = 50;
static constexpr int VPW = 3, VBP = 8, VFP = 8;

// ---------------------------------------------------------------- TCA9554 IO expander
static constexpr uint8_t TCA_ADDR = 0x20;
static constexpr uint8_t TCA_OUT  = 0x01;
static constexpr uint8_t TCA_CFG  = 0x03;
static constexpr uint8_t EXIO_LCD_RST = 1 << 0;  // EXIO1
static constexpr uint8_t EXIO_TP_RST  = 1 << 1;  // EXIO2
static constexpr uint8_t EXIO_LCD_CS  = 1 << 2;  // EXIO3
static constexpr uint8_t EXIO_BUZZER  = 1 << 7;  // EXIO8
static uint8_t s_exio = 0xFF;

static void tcaWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(reg);
  Wire.write(v);
  if (Wire.endTransmission() != 0) Serial.println("[board] TCA9554 write failed");
}
static void exio(uint8_t mask, bool high) {
  s_exio = high ? (s_exio | mask) : (s_exio & ~mask);
  tcaWrite(TCA_OUT, s_exio);
}

// ---------------------------------------------------------------- ST7701 init over 9-bit SPI
static spi_device_handle_t s_spi = nullptr;

static void st7701Send(bool isData, uint8_t v) {
  spi_transaction_t t;
  memset(&t, 0, sizeof(t));
  t.cmd  = isData ? 1 : 0;  // 1st bit: D/C
  t.addr = v;               // next 8 bits: payload
  spi_device_polling_transmit(s_spi, &t);
}

// {cmd, n, data..., delay_ms} ; terminated by cmd 0x00 with n 0xFF
static const uint8_t ST7701_INIT[] = {
  0xFF, 5, 0x77, 0x01, 0x00, 0x00, 0x10, 0,
  0xC0, 2, 0x3B, 0x00, 0,
  0xC1, 2, 0x0B, 0x02, 0,
  0xC2, 2, 0x07, 0x02, 0,
  0xCC, 1, 0x10, 0,
  0xCD, 1, 0x08, 0,
  0xB0, 16, 0x00, 0x11, 0x16, 0x0E, 0x11, 0x06, 0x05, 0x09, 0x08, 0x21, 0x06, 0x13, 0x10, 0x29, 0x31, 0x18, 0,
  0xB1, 16, 0x00, 0x11, 0x16, 0x0E, 0x11, 0x07, 0x05, 0x09, 0x09, 0x21, 0x05, 0x13, 0x11, 0x2A, 0x31, 0x18, 0,
  0xFF, 5, 0x77, 0x01, 0x00, 0x00, 0x11, 0,
  0xB0, 1, 0x6D, 0,
  0xB1, 1, 0x37, 0,
  0xB2, 1, 0x81, 0,
  0xB3, 1, 0x80, 0,
  0xB5, 1, 0x43, 0,
  0xB7, 1, 0x85, 0,
  0xB8, 1, 0x20, 0,
  0xC1, 1, 0x78, 0,
  0xC2, 1, 0x78, 0,
  0xD0, 1, 0x88, 0,
  0xE0, 3, 0x00, 0x00, 0x02, 0,
  0xE1, 11, 0x03, 0xA0, 0x00, 0x00, 0x04, 0xA0, 0x00, 0x00, 0x00, 0x20, 0x20, 0,
  0xE2, 13, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0,
  0xE3, 4, 0x00, 0x00, 0x11, 0x00, 0,
  0xE4, 2, 0x22, 0x00, 0,
  0xE5, 16, 0x05, 0xEC, 0xA0, 0xA0, 0x07, 0xEE, 0xA0, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0,
  0xE6, 4, 0x00, 0x00, 0x11, 0x00, 0,
  0xE7, 2, 0x22, 0x00, 0,
  0xE8, 16, 0x06, 0xED, 0xA0, 0xA0, 0x08, 0xEF, 0xA0, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0,
  0xEB, 7, 0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x00, 0,
  0xED, 16, 0xFF, 0xFF, 0xFF, 0xBA, 0x0A, 0xBF, 0x45, 0xFF, 0xFF, 0x54, 0xFB, 0xA0, 0xAB, 0xFF, 0xFF, 0xFF, 0,
  0xEF, 6, 0x10, 0x0D, 0x04, 0x08, 0x3F, 0x1F, 0,
  0xFF, 5, 0x77, 0x01, 0x00, 0x00, 0x13, 0,
  0xEF, 1, 0x08, 0,
  0xFF, 5, 0x77, 0x01, 0x00, 0x00, 0x00, 0,
  0x36, 1, 0x00, 0,
  0x3A, 1, 0x66, 0,
  0x11, 0, 250,   // sleep out (480 ms total)
  0x00, 0xFE, 230,  // (delay only)
  0x20, 0, 120,   // inversion off
  0x29, 0, 20,    // display on
  0x00, 0xFF,
};

static bool st7701Init() {
  spi_bus_config_t bus;
  memset(&bus, 0, sizeof(bus));
  bus.mosi_io_num = PIN_SPI_MOSI;
  bus.miso_io_num = -1;
  bus.sclk_io_num = PIN_SPI_SCK;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = 64;
  if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED) != ESP_OK) return false;

  spi_device_interface_config_t dev;
  memset(&dev, 0, sizeof(dev));
  dev.command_bits = 1;
  dev.address_bits = 8;
  dev.mode = 0;
  dev.clock_speed_hz = 10 * 1000 * 1000;
  dev.spics_io_num = -1;  // CS is on the IO expander
  dev.queue_size = 1;
  if (spi_bus_add_device(SPI2_HOST, &dev, &s_spi) != ESP_OK) return false;

  exio(EXIO_LCD_CS, false);
  delay(10);
  const uint8_t* p = ST7701_INIT;
  while (true) {
    uint8_t cmd = *p++, n = *p++;
    if (n == 0xFF) break;
    if (n == 0xFE) { delay(*p++); continue; }
    st7701Send(false, cmd);
    for (int i = 0; i < n; i++) st7701Send(true, *p++);
    uint8_t d = *p++;
    if (d) delay(d);
  }
  exio(EXIO_LCD_CS, true);

  spi_bus_remove_device(s_spi);
  spi_bus_free(SPI2_HOST);
  s_spi = nullptr;
  return true;
}

// ---------------------------------------------------------------- RGB scan-out with mirroring
static esp_lcd_panel_handle_t s_panel = nullptr;
static uint16_t* s_quad[2] = {nullptr, nullptr};
static volatile int s_front = 0;      // buffer currently being scanned out
static volatile int s_pending = -1;   // buffer waiting to be shown at next frame start
static int s_back = 1;                // buffer the app draws into
static volatile uint32_t s_refresh = 0;
static TaskHandle_t s_presentTask = nullptr;
struct PatchRect { int16_t x0, y0, w, h; };
static uint16_t* s_patch[2] = {nullptr, nullptr};  // in PSRAM
static PatchRect s_patchRect[2] = {};              // h == 0: no patch
static int16_t s_patchSpan[2][PATCH_MAX * 2];      // shown part of each patch row (internal RAM)

// ---- streaming (see board.h): the ring's slots are carved out of the quadrant buffers
static constexpr int SLOTS_MAX = 16;
static constexpr int SLOT_PX = W * STREAM_LINES;
static uint16_t* s_slot[SLOTS_MAX] = {};
static int s_nslots = 0;
// 0 off, 1 start requested, 2 streaming, 3 stop requested, 4 black until the next present()
static volatile int s_streamState = 0;
static volatile bool s_streamShow = false;           // this frame comes from the ring
static volatile uint32_t s_frameSeq = 0, s_nextSeq = 0;
static volatile uint32_t s_sent = 0;                 // chunks scanned out: seq < s_sent may be reused
static volatile uint32_t s_ready[SLOTS_MAX] = {};    // seq + 1 of the finished chunk in each slot
static SemaphoreHandle_t s_streamAck = nullptr;      // ISR -> streamStart() / streamStop()
static SemaphoreHandle_t s_slotSem[2] = {};          // ISR -> app (per core): a slot is free
static volatile bool s_slotWait[2] = {};

// Fills bounce lines from the ring (state 2) or black. Returns true if it handled them.
static inline bool IRAM_ATTR streamLines(uint16_t* dst, int y, int lines, BaseType_t* woken) {
  const int st = s_streamState;
  if (st == 0) return false;
  if (st != 2 || !s_streamShow) { memset(dst, 0, (size_t)lines * W * 2); return true; }
  for (int l = 0; l < lines; l++, y++, dst += W) {
    const uint32_t seq = s_frameSeq + (uint32_t)(y / STREAM_LINES);
    const int slot = seq % s_nslots;
    if (s_ready[slot] == seq + 1) memcpy(dst, s_slot[slot] + (y % STREAM_LINES) * W, W * 2);
    else                          memset(dst, 0, W * 2);  // late: black line
    if (y % STREAM_LINES == STREAM_LINES - 1 || y == H - 1) {  // done with this chunk
      s_sent = seq + 1;
      for (int c = 0; c < 2; c++)
        if (s_slotWait[c]) { s_slotWait[c] = false; xSemaphoreGiveFromISR(s_slotSem[c], woken); }
    }
  }
  return true;
}

static bool IRAM_ATTR onBounceEmpty(esp_lcd_panel_handle_t, void* bounceBuf, int posPx, int lenBytes, void*) {
  BaseType_t woken = pdFALSE;
  if (posPx == 0) {  // start of a new frame: latch the newest finished buffer
    s_refresh = s_refresh + 1;
    const int st = s_streamState;
    if (st == 1) {
      s_nextSeq = 0;
      s_streamState = 2;
      xSemaphoreGiveFromISR(s_streamAck, &woken);
    } else if (st == 3) {
      s_streamState = 4;
      xSemaphoreGiveFromISR(s_streamAck, &woken);
    }
    if (s_streamState == 2) {  // show the next frame if it has begun to arrive, else black
      const uint32_t seq = s_nextSeq;
      s_streamShow = s_ready[seq % s_nslots] == seq + 1;
      if (s_streamShow) { s_frameSeq = seq; s_nextSeq = seq + STREAM_CHUNKS; }
    }
    int p = s_pending;
    if (p >= 0 && (s_streamState == 0 || s_streamState == 4)) {
      s_streamState = 0;
      s_front = p;
      s_pending = -1;
      if (s_presentTask) vTaskNotifyGiveFromISR(s_presentTask, &woken);
    }
  }
  if (streamLines((uint16_t*)bounceBuf, posPx / W, lenBytes / (W * 2), &woken)) return woken == pdTRUE;
  const uint16_t* q = s_quad[s_front];
  const PatchRect pr = s_patchRect[s_front];
  const uint16_t* patch = s_patch[s_front];
  uint32_t* dst = (uint32_t*)bounceBuf;
  int y = posPx / W;
  int lines = lenBytes / (W * 2);
  for (int l = 0; l < lines; l++, y++) {
    int qy = (y < QW) ? (QW - 1 - y) : (y - QW);
    const uint32_t* row = (const uint32_t*)(q + qy * QW);
    // left half: mirrored (swap pixel pairs and reverse)
    for (int k = 0; k < QW / 2; k++) {
      uint32_t v = row[QW / 2 - 1 - k];
      dst[k] = (v >> 16) | (v << 16);
    }
    // right half: straight copy
    uint32_t* d2 = dst + QW / 2;
    for (int k = 0; k < QW / 2; k += 4) {
      d2[k] = row[k]; d2[k + 1] = row[k + 1]; d2[k + 2] = row[k + 2]; d2[k + 3] = row[k + 3];
    }
    // unmirrored patch on top
    const int py = y - pr.y0;
    if ((unsigned)py < (unsigned)pr.h) {
      const int16_t* sp = s_patchSpan[s_front] + 2 * py;
      const uint16_t* src = patch + py * PATCH_MAX;
      uint16_t* d = (uint16_t*)dst + pr.x0;
      if (sp[1] > sp[0]) memcpy(d + sp[0], src + sp[0], (sp[1] - sp[0]) * sizeof(uint16_t));
    }
    dst += W / 2;
  }
  return woken == pdTRUE;
}

uint16_t* backBuffer() { return s_quad[s_back]; }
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

float refreshPeriod() {
  return (float)((W + HPW + HBP + HFP) * (H + VPW + VBP + VFP)) / (float)PCLK_HZ;
}

void present() {
  s_presentTask = xTaskGetCurrentTaskHandle();
  ulTaskNotifyTake(pdTRUE, 0);  // clear any stale notification
  __sync_synchronize();          // pixel writes must land before the hand-off
  s_pending = s_back;
  if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200)) == 0) {
    // Display not running? Don't deadlock; just carry on.
    s_pending = -1;
    return;
  }
  s_back ^= 1;  // the previous front buffer is no longer being read
}

float transferMs() { return 0.f; }  // RGB panel scans out continuously

bool streamStart() {
  if (s_nslots < 3 || s_streamState != 0) return false;
  for (int i = 0; i < SLOTS_MAX; i++) s_ready[i] = 0;
  s_sent = 0;
  s_streamShow = false;
  xSemaphoreTake(s_streamAck, 0);
  s_streamState = 1;
  if (xSemaphoreTake(s_streamAck, pdMS_TO_TICKS(200)) != pdTRUE) { s_streamState = 0; return false; }
  return true;
}

void streamStop() {
  const int st = s_streamState;
  if (st != 1 && st != 2) return;
  xSemaphoreTake(s_streamAck, 0);
  s_streamState = 3;
  xSemaphoreTake(s_streamAck, pdMS_TO_TICKS(200));  // now black until the next present()
  const size_t qbytes = QW * QW * sizeof(uint16_t);
  for (int i = 0; i < 2; i++) memset(s_quad[i], 0, qbytes);
}

uint16_t* streamAcquire(uint32_t seq) {
  if (s_streamState != 2) return nullptr;
  const int c = xPortGetCoreID() & 1;
  while ((uint32_t)(seq - s_sent) >= (uint32_t)s_nslots) {
    if (s_streamState != 2) return nullptr;
    s_slotWait[c] = true;
    __sync_synchronize();
    if ((uint32_t)(seq - s_sent) < (uint32_t)s_nslots) { s_slotWait[c] = false; break; }
    xSemaphoreTake(s_slotSem[c], pdMS_TO_TICKS(20));
  }
  return s_slot[seq % s_nslots];
}

void* streamScratch(size_t& bytes) {
  const size_t qbytes = QW * QW * sizeof(uint16_t);
  const size_t used = (size_t)(s_nslots / 2) * SLOT_PX * 2;  // slots in the second buffer
  bytes = 0;
  if (s_streamState != 2 || s_nslots < 2 || used >= qbytes) return nullptr;
  bytes = qbytes - used;
  return (uint8_t*)s_quad[1] + used;
}

void streamRelease(uint32_t seq) {
  __sync_synchronize();  // pixels before the flag
  s_ready[seq % s_nslots] = seq + 1;
}

void setBacklight(uint8_t percent) {
  if (percent > 100) percent = 100;
  ledcWrite(PIN_BL, (uint32_t)percent * 1023 / 100);
}

bool begin(uint8_t backlightPercent) {
  // Quadrant buffers first, while internal SRAM is unfragmented.
  const size_t qbytes = QW * QW * sizeof(uint16_t);
  for (int i = 0; i < 2; i++) {
    s_quad[i] = (uint16_t*)heap_caps_aligned_alloc(4, qbytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_quad[i]) {
      Serial.println("[board] internal RAM low, quadrant buffer in PSRAM");
      s_quad[i] = (uint16_t*)heap_caps_aligned_alloc(32, qbytes, MALLOC_CAP_SPIRAM);
    }
    if (!s_quad[i]) return false;
    memset(s_quad[i], 0, qbytes);
  }
  for (int i = 0; i < 2; i++)  // streaming ring slots
    for (size_t off = 0; off + SLOT_PX * 2 <= qbytes && s_nslots < SLOTS_MAX; off += SLOT_PX * 2)
      s_slot[s_nslots++] = (uint16_t*)((uint8_t*)s_quad[i] + off);
  s_streamAck = xSemaphoreCreateBinary();
  for (int c = 0; c < 2; c++) s_slotSem[c] = xSemaphoreCreateBinary();

  // Overlay patches (only read for a small part of each frame, so PSRAM is fine)
  for (int i = 0; i < 2; i++) {
    s_patch[i] = (uint16_t*)heap_caps_aligned_alloc(32, PATCH_MAX * PATCH_MAX * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (!s_patch[i]) Serial.println("[board] no PSRAM for overlay patch (stretch disabled)");
  }

  Serial.println("[board] buffers ok");
  // Backlight off during init
  ledcAttach(PIN_BL, 20000, 10);
  ledcWrite(PIN_BL, 0);

  // IO expander: all outputs, buzzer off, then pulse LCD reset
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  s_exio = 0xFF & ~EXIO_BUZZER;
  tcaWrite(TCA_OUT, s_exio);
  tcaWrite(TCA_CFG, 0x00);
  exio(EXIO_LCD_RST, false);
  delay(10);
  exio(EXIO_LCD_RST, true);
  delay(50);

  Serial.println("[board] expander ok, ST7701 init...");
  if (!st7701Init()) {
    Serial.println("[board] ST7701 init failed");
    return false;
  }

  Serial.println("[board] ST7701 ok, starting RGB panel");
  esp_lcd_rgb_panel_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.clk_src = LCD_CLK_SRC_DEFAULT;
  cfg.timings.pclk_hz = PCLK_HZ;
  cfg.timings.h_res = W;
  cfg.timings.v_res = H;
  cfg.timings.hsync_pulse_width = HPW;
  cfg.timings.hsync_back_porch = HBP;
  cfg.timings.hsync_front_porch = HFP;
  cfg.timings.vsync_pulse_width = VPW;
  cfg.timings.vsync_back_porch = VBP;
  cfg.timings.vsync_front_porch = VFP;
  cfg.data_width = 16;
  cfg.in_color_format = LCD_COLOR_FMT_RGB565;
  cfg.out_color_format = LCD_COLOR_FMT_RGB565;
  cfg.num_fbs = 0;
  cfg.bounce_buffer_size_px = W * 10;  // 48 bounce fills per frame
  cfg.dma_burst_size = 64;
  cfg.hsync_gpio_num = (gpio_num_t)PIN_HSYNC;
  cfg.vsync_gpio_num = (gpio_num_t)PIN_VSYNC;
  cfg.de_gpio_num = (gpio_num_t)PIN_DE;
  cfg.pclk_gpio_num = (gpio_num_t)PIN_PCLK;
  cfg.disp_gpio_num = GPIO_NUM_NC;
  for (int i = 0; i < 16; i++) cfg.data_gpio_nums[i] = (gpio_num_t)PIN_DATA[i];
  cfg.flags.no_fb = 1;

  esp_err_t err = esp_lcd_new_rgb_panel(&cfg, &s_panel);
  if (err != ESP_OK) {
    Serial.printf("[board] esp_lcd_new_rgb_panel failed: %s\n", esp_err_to_name(err));
    return false;
  }
  esp_lcd_rgb_panel_event_callbacks_t cbs;
  memset(&cbs, 0, sizeof(cbs));
  cbs.on_bounce_empty = onBounceEmpty;
  esp_lcd_rgb_panel_register_event_callbacks(s_panel, &cbs, nullptr);
  esp_lcd_panel_reset(s_panel);
  err = esp_lcd_panel_init(s_panel);
  if (err != ESP_OK) {
    Serial.printf("[board] esp_lcd_panel_init failed: %s\n", esp_err_to_name(err));
    return false;
  }

  Serial.println("[board] RGB panel running");
  delay(30);  // a couple of black frames before the backlight comes on
  setBacklight(backlightPercent);
  return true;
}

// ---------------------------------------------------------------- touch (CST820)
static constexpr uint8_t CST820_ADDR = 0x15;
static constexpr int     PIN_TP_INT  = 16;

static bool cstRead(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(CST820_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom(CST820_ADDR, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool touchBegin() {
  pinMode(PIN_TP_INT, INPUT_PULLUP);
  exio(EXIO_TP_RST, false);
  delay(10);
  exio(EXIO_TP_RST, true);
  delay(50);
  // disable auto-sleep so the first touch is never missed
  Wire.beginTransmission(CST820_ADDR);
  Wire.write(0xFE);
  Wire.write(0xFF);
  if (Wire.endTransmission(true) != 0) return false;
  uint8_t id[3];
  if (!cstRead(0xA7, id, 3)) return false;
  Serial.printf("[board] touch: chip 0x%02X proj 0x%02X fw 0x%02X\n", id[0], id[1], id[2]);
  return true;
}

bool touchRead(int& x, int& y) {
  uint8_t b[6];
  if (!cstRead(0x01, b, 6)) return false;
  if (b[1] == 0) return false;  // no finger
  x = ((b[2] & 0x0F) << 8) | b[3];
  y = ((b[4] & 0x0F) << 8) | b[5];
  return true;
}

// ---------------------------------------------------------------- battery (ADC)
// The battery connector feeds GPIO4 through a 3:1 divider (Waveshare's demo:
// volts = mV * 3 / 1000 / 0.990476).
static constexpr int PIN_BAT_ADC = 4;

bool batteryBegin() {
  pinMode(PIN_BAT_ADC, INPUT);
  analogSetPinAttenuation(PIN_BAT_ADC, ADC_11db);
  Serial.printf("[board] battery %d%%\n", batteryPercent());
  return true;
}

int batteryPercent() {
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BAT_ADC);
  const float v = mv / 16.f * 3.f / 1000.f / 0.990476f;
  return v > 2.5f ? kaleido::batteryPercentFromVolts(v) : -1;  // below 2.5 V: no battery
}

}  // namespace board

#endif  // WISP_BOARD_LCD21
