#pragma once
// Signal filters used across ZAV.
//   LowPass1    : simple smoothing (like a shock absorber)
//   Biquad      : sharper 2nd-order Butterworth low-pass
//   Complementary / KalmanAngle : fuse gyro + accelerometer into one tilt angle
#include "zav_math.h"

namespace zav {

// First-order low-pass. alpha is recomputed from cutoff and dt each call,
// so it stays correct even if the loop timing jitters.
class LowPass1 {
 public:
  explicit LowPass1(float cutoffHz = 10.0f) : fc_(cutoffHz) {}
  void setCutoff(float hz) { fc_ = hz; }
  void reset(float v) { y_ = v; init_ = true; }
  float update(float x, float dt) {
    if (!init_) { reset(x); return y_; }
    if (fc_ <= 0.0f) { y_ = x; return y_; }
    float rc = 1.0f / (kTwoPi * fc_);
    float a = dt / (rc + dt);
    y_ += a * (x - y_);
    return y_;
  }
  float value() const { return y_; }
 private:
  float fc_;
  float y_ = 0.0f;
  bool init_ = false;
};

// 2nd-order Butterworth low-pass (bilinear transform, fixed sample rate).
class Biquad {
 public:
  void design(float cutoffHz, float sampleHz) {
    float k = std::tan(kPi * clamp(cutoffHz, 0.1f, 0.45f * sampleHz) / sampleHz);
    float q = 0.70710678f;
    float norm = 1.0f / (1.0f + k / q + k * k);
    b0_ = k * k * norm; b1_ = 2.0f * b0_; b2_ = b0_;
    a1_ = 2.0f * (k * k - 1.0f) * norm;
    a2_ = (1.0f - k / q + k * k) * norm;
  }
  void reset(float v) { x1_ = x2_ = v; y1_ = y2_ = v; }
  float update(float x) {
    float y = b0_ * x + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
    x2_ = x1_; x1_ = x; y2_ = y1_; y1_ = y;
    return y;
  }
 private:
  float b0_ = 1, b1_ = 0, b2_ = 0, a1_ = 0, a2_ = 0;
  float x1_ = 0, x2_ = 0, y1_ = 0, y2_ = 0;
};

// Complementary filter: trust the gyro short-term, the accelerometer long-term.
//   angle = alpha * (angle + gyro*dt) + (1 - alpha) * accelAngle
// alpha is given for a 500 Hz loop and rescaled for other dt values so the
// time constant (how fast it trusts the accelerometer) stays the same.
class Complementary {
 public:
  void reset(float angle) { angle_ = angle; }
  float update(float gyroRate, float accelAngle, float dt, float alpha500, float accelTrust = 1.0f) {
    float tau = alpha500 * 0.002f / (1.0f - alpha500);   // seconds
    float a = tau / (tau + dt);
    float w = (1.0f - a) * clamp(accelTrust, 0.0f, 1.0f);
    angle_ = (1.0f - w) * (angle_ + gyroRate * dt) + w * accelAngle;
    return angle_;
  }
  float angle() const { return angle_; }
 private:
  float angle_ = 0.0f;
};

// 2-state Kalman filter: state = [angle, gyro bias].
// Learns the gyro drift online, which the complementary filter cannot do.
class KalmanAngle {
 public:
  float qAngle = 0.001f;   // process noise: angle
  float qBias  = 0.003f;   // process noise: bias random walk
  float rMeas  = 0.03f;    // measurement noise: accelerometer angle (rad^2)

  void reset(float angle, float bias = 0.0f) {
    angle_ = angle; bias_ = bias;
    P_[0][0] = 0.01f; P_[0][1] = 0; P_[1][0] = 0; P_[1][1] = 0.01f;
  }
  float update(float gyroRate, float accelAngle, float dt, float accelTrust = 1.0f) {
    // Predict
    float rate = gyroRate - bias_;
    angle_ += dt * rate;
    P_[0][0] += dt * (dt * P_[1][1] - P_[0][1] - P_[1][0] + qAngle);
    P_[0][1] -= dt * P_[1][1];
    P_[1][0] -= dt * P_[1][1];
    P_[1][1] += qBias * dt;
    // Update (a low accelTrust inflates R, so shaky readings count less)
    float trust = clamp(accelTrust, 0.02f, 1.0f);
    float R = rMeas / trust;
    float S = P_[0][0] + R;
    float K0 = P_[0][0] / S;
    float K1 = P_[1][0] / S;
    float y = accelAngle - angle_;
    angle_ += K0 * y;
    bias_  += K1 * y;
    float p00 = P_[0][0], p01 = P_[0][1];
    P_[0][0] -= K0 * p00;
    P_[0][1] -= K0 * p01;
    P_[1][0] -= K1 * p00;
    P_[1][1] -= K1 * p01;
    return angle_;
  }
  float angle() const { return angle_; }
  float bias() const { return bias_; }
 private:
  float angle_ = 0.0f, bias_ = 0.0f;
  float P_[2][2] = {{0.01f, 0}, {0, 0.01f}};
};

}  // namespace zav
