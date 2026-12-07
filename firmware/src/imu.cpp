#include "imu.h"
#include <Wire.h>
#include <esp_task_wdt.h>
#include "config.h"

Imu g_imu;

namespace {
constexpr uint8_t REG_SMPLRT_DIV = 0x19, REG_CONFIG = 0x1A, REG_GYRO_CONFIG = 0x1B,
                  REG_ACCEL_CONFIG = 0x1C, REG_INT_PIN_CFG = 0x37, REG_INT_ENABLE = 0x38,
                  REG_INT_STATUS = 0x3A, REG_ACCEL_XOUT_H = 0x3B, REG_PWR_MGMT_1 = 0x6B,
                  REG_WHO_AM_I = 0x75;
constexpr float kAccelLsbPerG = 8192.0f;   // +-4 g
constexpr float kGyroLsbPerDps = 65.5f;    // +-500 dps
TaskHandle_t s_waiter = nullptr;

// Map sensor axes into the robot frame using IMU_AXIS_MAP.
inline float pick(const float v[3], int m) {
  int idx = (m < 0 ? -m : m) - 1;
  return m < 0 ? -v[idx] : v[idx];
}
}  // namespace

void IRAM_ATTR Imu::isr() {
  BaseType_t woken = pdFALSE;
  if (s_waiter) vTaskNotifyGiveFromISR(s_waiter, &woken);
  if (woken) portYIELD_FROM_ISR();
}

bool Imu::writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool Imu::readRegs(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) { errors_++; return false; }
  size_t got = Wire.requestFrom((uint16_t)IMU_ADDR, (uint8_t)n);
  if (got != n) { while (Wire.available()) Wire.read(); errors_++; return false; }
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool Imu::begin() {
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(5);
  if (!readRegs(REG_WHO_AM_I, &who_, 1)) return false;
  // 0x68 = MPU6050; 0x70/0x71/0x73 = MPU6500/9250 family; 0x98 = some clones.
  if (who_ != 0x68 && who_ != 0x70 && who_ != 0x71 && who_ != 0x73 && who_ != 0x98 && who_ != 0x72) {
    Serial.printf("[imu] unexpected WHO_AM_I 0x%02X, trying anyway\n", who_);
  }
  bool ok = writeReg(REG_PWR_MGMT_1, 0x80);   // reset
  delay(100);
  ok &= writeReg(REG_PWR_MGMT_1, 0x01);       // wake, clock = gyro X PLL
  delay(10);
  ok &= writeReg(REG_CONFIG, 0x02);           // DLPF ~94 Hz (3 ms delay)
  ok &= writeReg(REG_SMPLRT_DIV, (uint8_t)(1000 / BALANCE_HZ - 1));   // 1 kHz / 2 = 500 Hz
  ok &= writeReg(REG_GYRO_CONFIG, 0x08);      // +-500 dps
  ok &= writeReg(REG_ACCEL_CONFIG, 0x08);     // +-4 g
  ok &= writeReg(REG_INT_PIN_CFG, 0x30);      // active high, latched, cleared by any read
  ok &= writeReg(REG_INT_ENABLE, 0x01);       // data ready
  if (!ok) return false;
  pinMode(PIN_IMU_INT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT), isr, RISING);
  return true;
}

bool Imu::waitForData(uint32_t timeoutMs) {
  s_waiter = xTaskGetCurrentTaskHandle();
  return ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeoutMs)) > 0;
}

bool Imu::readRaw(int16_t acc[3], int16_t gyr[3]) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
  for (int i = 0; i < 3; i++) {
    acc[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    gyr[i] = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
  }
  // All-zero or all-0xFF frames mean the bus or sensor glitched.
  bool allZero = true, allFF = true;
  for (int i = 0; i < 14; i++) { if (b[i]) allZero = false; if (b[i] != 0xFF) allFF = false; }
  if (allZero || allFF) { errors_++; return false; }
  for (int i = 0; i < 3; i++) { lastAcc_[i] = acc[i]; lastGyr_[i] = gyr[i]; }
  return true;
}

bool Imu::read(zav::ImuSample& out) {
  int16_t a[3], g[3];
  if (!readRaw(a, g)) return false;
  float af[3], gf[3];
  constexpr float dps2rad = zav::kDeg / kGyroLsbPerDps;
  for (int i = 0; i < 3; i++) {
    af[i] = a[i] / kAccelLsbPerG;
    gf[i] = g[i] * dps2rad - bias_[i];
  }
  out.accel = {pick(af, IMU_AXIS_MAP[0]), pick(af, IMU_AXIS_MAP[1]), pick(af, IMU_AXIS_MAP[2])};
  out.gyro  = {pick(gf, IMU_AXIS_MAP[0]), pick(gf, IMU_AXIS_MAP[1]), pick(gf, IMU_AXIS_MAP[2])};
  return true;
}

bool Imu::calibrateGyro(int samples, float maxStdDps) {
  double sum[3] = {0, 0, 0}, sum2[3] = {0, 0, 0};
  int n = 0;
  for (int k = 0; k < samples * 2 && n < samples; k++) {
    if (k % 100 == 0) esp_task_wdt_reset();
    waitForData(5);
    int16_t a[3], g[3];
    if (!readRaw(a, g)) continue;
    for (int i = 0; i < 3; i++) { sum[i] += g[i]; sum2[i] += (double)g[i] * g[i]; }
    n++;
  }
  if (n < samples / 2) return false;
  float newBias[3];
  for (int i = 0; i < 3; i++) {
    double mean = sum[i] / n;
    double var = sum2[i] / n - mean * mean;
    double stdDps = sqrt(var > 0 ? var : 0) / kGyroLsbPerDps;
    if (stdDps > maxStdDps) return false;   // robot was moving
    newBias[i] = (float)(mean / kGyroLsbPerDps) * zav::kDeg;
  }
  for (int i = 0; i < 3; i++) bias_[i] = newBias[i];
  return true;
}
