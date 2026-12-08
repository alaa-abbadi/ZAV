#pragma once
// Turns raw IMU numbers into the robot's tilt (pitch).
// Robot frame: +X forward, +Y left, +Z up. Pitch > 0 means leaning forward.
//
//   accel only : noisy and fooled by acceleration, but never drifts
//   gyro only  : smooth and fast, but slowly drifts
//   fused      : best of both (complementary or Kalman, picked at runtime)
#include "filters.h"

namespace zav {

struct ImuSample {
  Vec3 gyro;    // rad/s, robot frame, static bias already removed
  Vec3 accel;   // g (1.0 = gravity), robot frame
};

struct AttitudeConfig {
  int   mode = 0;              // 0 = complementary, 1 = Kalman
  float cfAlpha = 0.98f;       // complementary alpha at 500 Hz
  float accelGate = 0.15f;     // trust accel less when |a| is >15% away from 1 g
  float imuHeight = 0.075f;    // m, IMU above the wheel axle (tangential accel fix)
  bool  compensateAccel = true;
  float pitchOffset = 0.0f;    // rad, from "level" calibration
};

struct AttitudeState {
  float pitch = 0;        // rad
  float pitchRate = 0;    // rad/s
  float roll = 0;         // rad (accel only, for warnings)
  float yawRate = 0;      // rad/s
  float accelPitch = 0;   // rad, raw accelerometer estimate (for plots)
  float accelTrust = 1;   // 0..1
  float gyroBias = 0;     // rad/s, Kalman's learned residual bias
};

class AttitudeEstimator {
 public:
  AttitudeConfig cfg;

  // Start from the accelerometer so the filter does not "swing in" at boot.
  void reset(const ImuSample& s);

  // forwardAccel: robot's forward acceleration in m/s^2 (from the wheels).
  const AttitudeState& update(const ImuSample& s, float dt, float forwardAccel);

  const AttitudeState& state() const { return st_; }

 private:
  float accelPitch(const ImuSample& s, float forwardAccel, float pitchAccel);
  Complementary cf_;
  KalmanAngle kf_;
  LowPass1 rateLp_{20.0f};
  float prevRate_ = 0;
  bool init_ = false;
  AttitudeState st_;
};

}  // namespace zav
