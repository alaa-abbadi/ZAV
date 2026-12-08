#include "attitude.h"

namespace zav {

float AttitudeEstimator::accelPitch(const ImuSample& s, float forwardAccel, float pitchAccel) {
  // At rest, leaning forward by theta: ax = -sin(theta), az = cos(theta) (in g).
  // Driving forward with acceleration a adds +a/g to ax, and the IMU sitting
  // imuHeight above the axle adds the tangential term imuHeight * pitchAccel.
  float ax = s.accel.x;
  if (cfg.compensateAccel) {
    float c = std::cos(st_.pitch);
    ax -= (forwardAccel * c + cfg.imuHeight * pitchAccel) / kGravity;
  }
  float yz = std::sqrt(sqr(s.accel.y) + sqr(s.accel.z));
  return std::atan2(-ax, yz) - cfg.pitchOffset;
}

void AttitudeEstimator::reset(const ImuSample& s) {
  st_ = AttitudeState{};
  st_.pitch = 0;
  float a = accelPitch(s, 0, 0);
  st_.pitch = a;
  st_.accelPitch = a;
  cf_.reset(a);
  kf_.reset(a, 0);
  rateLp_.reset(0);
  prevRate_ = s.gyro.y;
  init_ = true;
}

const AttitudeState& AttitudeEstimator::update(const ImuSample& s, float dt, float forwardAccel) {
  if (!init_) { reset(s); return st_; }
  if (dt <= 0 || dt > 0.05f) dt = 0.002f;   // guard against a stalled loop

  // Pitch rate = rotation about +Y (left). Pitch angular acceleration for the
  // tangential correction is a filtered derivative of the gyro.
  float rate = s.gyro.y;
  float pitchAccel = rateLp_.update((rate - prevRate_) / dt, dt);
  prevRate_ = rate;

  float aPitch = accelPitch(s, forwardAccel, pitchAccel);
  float norm = s.accel.norm();
  float trust = 1.0f - std::fabs(norm - 1.0f) / cfg.accelGate;
  trust = clamp(trust, 0.0f, 1.0f);

  if (cfg.mode == 1) {
    st_.pitch = kf_.update(rate, aPitch, dt, trust);
    st_.gyroBias = kf_.bias();
    st_.pitchRate = rate - kf_.bias();
    cf_.reset(st_.pitch);                  // keep the other filter warm
  } else {
    st_.pitch = cf_.update(rate, aPitch, dt, cfg.cfAlpha, trust);
    st_.pitchRate = rate;
    kf_.reset(st_.pitch, kf_.bias());
  }
  st_.accelPitch = aPitch;
  st_.accelTrust = trust;
  st_.roll = std::atan2(s.accel.y, s.accel.z);
  st_.yawRate = s.gyro.z;
  return st_;
}

}  // namespace zav
