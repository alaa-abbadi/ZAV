#pragma once
// PID controller with the features a real robot needs:
//  - derivative on measurement (or on a supplied rate) so setpoint jumps don't kick
//  - filtered derivative
//  - conditional-integration anti-windup and output clamping
#include "zav_math.h"

namespace zav {

struct PidGains {
  float kp = 0, ki = 0, kd = 0;
  float outMin = -1e9f, outMax = 1e9f;
  float iMin = -1e9f, iMax = 1e9f;   // limits on the integral contribution
  float dCutoffHz = 0;               // 0 = no derivative filter
};

class Pid {
 public:
  PidGains g;

  void reset(float integral = 0.0f) {
    integ_ = integral; prevMeas_ = 0; dFilt_ = 0; first_ = true;
  }

  // Classic form. Derivative is taken from the measurement.
  float update(float setpoint, float measured, float dt) {
    float dMeas = 0.0f;
    if (!first_ && dt > 0) dMeas = (measured - prevMeas_) / dt;
    prevMeas_ = measured; first_ = false;
    return updateWithRate(setpoint, measured, dMeas, dt);
  }

  // Use when a clean rate is measured directly (gyro for the tilt loop).
  float updateWithRate(float setpoint, float measured, float measuredRate, float dt) {
    float err = setpoint - measured;
    // Derivative on measurement, optionally low-passed.
    float d = -measuredRate;
    if (g.dCutoffHz > 0 && dt > 0) {
      float rc = 1.0f / (kTwoPi * g.dCutoffHz);
      dFilt_ += (dt / (rc + dt)) * (d - dFilt_);
      d = dFilt_;
    }
    float p = g.kp * err;
    float dTerm = g.kd * d;
    float unsat = p + integ_ + dTerm;
    // Anti-windup: only integrate if it does not push further into saturation.
    float candidate = integ_ + g.ki * err * dt;
    candidate = clamp(candidate, g.iMin, g.iMax);
    bool satHigh = unsat >= g.outMax && err > 0;
    bool satLow  = unsat <= g.outMin && err < 0;
    if (!satHigh && !satLow) integ_ = candidate;
    lastP_ = p; lastD_ = dTerm;
    return clamp(p + integ_ + dTerm, g.outMin, g.outMax);
  }

  float integral() const { return integ_; }
  float lastP() const { return lastP_; }
  float lastD() const { return lastD_; }

 private:
  float integ_ = 0, prevMeas_ = 0, dFilt_ = 0, lastP_ = 0, lastD_ = 0;
  bool first_ = true;
};

}  // namespace zav
