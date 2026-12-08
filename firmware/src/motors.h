#pragma once
// Wheel motors: 2x NEMA17 on TMC2209 drivers.
//  - STEP/DIR pulses come from FastAccelStepper (hardware timers, no jitter).
//  - The UART link sets current, 1/16 microstepping and SpreadCycle, and
//    reads driver health (over-temperature, short circuit).
#include <Arduino.h>

struct DriverHealth {
  bool configured = false;   // UART config written and read back OK
  bool commOk = false;
  bool overTemp = false, preWarn = false, shorted = false;
  uint32_t rawStatus = 0;
  uint8_t version = 0;
};

class Motors {
 public:
  bool begin();                         // STEP/DIR engine. EN stays LOW (off).
  bool configureDrivers(float rmsMa);   // UART setup. Needs battery power on VM.
  void pollHealth();                    // call ~2 Hz from core 0
  void enable(bool on);                 // drive the EN gate (kill switch still wins)
  bool enabled() const { return enabled_; }
  // Wheel rim speeds in m/s, + = forward. Called from the balance loop.
  void setSpeeds(float left, float right, float maxAccel, float wheelRadius);
  void stopNow();                       // instant stop, positions reset
  const DriverHealth& health(int i) const { return h_[i]; }
  bool driversReady() const { return h_[0].configured && h_[1].configured; }
  void invalidateConfig() { h_[0].configured = h_[1].configured = false; }

 private:
  void setOne(int i, float speed, float accelSteps, float stepsPerMetre);
  bool enabled_ = false;
  DriverHealth h_[2];
};

extern Motors g_motors;
