// imu.cpp - QMI8658 accelerometer (tilt), on the touch I2C bus of both boards
#include "board.h"
#include <Arduino.h>
#include <Wire.h>

namespace board {

static uint8_t s_imuAddr = 0;

static bool imuReg(uint8_t reg, uint8_t* b, int n) {
  Wire.beginTransmission(s_imuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom(s_imuAddr, (uint8_t)n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
static bool imuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(s_imuAddr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission(true) == 0;
}

bool imuBegin() {
  for (uint8_t a : {(uint8_t)0x6B, (uint8_t)0x6A}) {
    s_imuAddr = a;
    uint8_t id = 0;
    if (imuReg(0x00, &id, 1) && id == 0x05) break;  // WHO_AM_I
    s_imuAddr = 0;
  }
  if (!s_imuAddr) { Serial.println("[board] no QMI8658 IMU (tilt disabled)"); return false; }
  imuWrite(0x60, 0xB0);  // soft reset
  delay(20);
  imuWrite(0x02, 0x60);  // CTRL1: register auto-increment
  imuWrite(0x03, 0x16);  // CTRL2: accelerometer +-4 g, 125 Hz
  imuWrite(0x08, 0x01);  // CTRL7: accelerometer on
  delay(20);
  Serial.printf("[board] IMU: QMI8658 at 0x%02X\n", s_imuAddr);
  return true;
}

bool imuRead(float& ax, float& ay, float& az) {
  if (!s_imuAddr) return false;
  uint8_t b[6];
  if (!imuReg(0x35, b, 6)) return false;
  constexpr float k = 1.f / 8192.f;  // +-4 g full scale
  ax = (int16_t)(b[0] | b[1] << 8) * k;
  ay = (int16_t)(b[2] | b[3] << 8) * k;
  az = (int16_t)(b[4] | b[5] << 8) * k;
  return true;
}

}  // namespace board
