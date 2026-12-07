#pragma once
// MPU6050 driver (also accepts MPU6500-family clones that many GY-521 boards use).
// Register-level so we control the sample rate, filter and interrupt exactly.
#include <Arduino.h>
#include "attitude.h"

class Imu {
 public:
  bool begin();                       // configure: 500 Hz, +-500 dps, +-4 g, data-ready INT
  bool read(zav::ImuSample& out);     // one sample, robot frame, gyro bias removed
  bool readRaw(int16_t acc[3], int16_t gyr[3]);   // sensor frame, raw counts
  // Average the gyro while the robot is still. Returns false if it moved.
  bool calibrateGyro(int samples, float maxStdDps);
  // Block until the data-ready pin fires (or timeout). Returns false on timeout.
  bool waitForData(uint32_t timeoutMs);
  uint8_t whoAmI() const { return who_; }
  const float* gyroBias() const { return bias_; }
  uint32_t errors() const { return errors_; }
  // Last raw sample read by the balance task (safe to call from any core).
  void lastRaw(int16_t acc[3], int16_t gyr[3]) const {
    for (int i = 0; i < 3; i++) { acc[i] = lastAcc_[i]; gyr[i] = lastGyr_[i]; }
  }

 private:
  bool writeReg(uint8_t reg, uint8_t val);
  bool readRegs(uint8_t reg, uint8_t* buf, size_t n);
  static void IRAM_ATTR isr();
  float bias_[3] = {0, 0, 0};   // rad/s, sensor frame
  uint8_t who_ = 0;
  uint32_t errors_ = 0;
  volatile int16_t lastAcc_[3] = {0, 0, 0}, lastGyr_[3] = {0, 0, 0};
};

extern Imu g_imu;
