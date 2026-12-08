#pragma once
// ZAV balance controller (hardware free, unit tested on a PC).
//
//   joystick speed ──► [speed PI] ──► lean target ──┐
//   arm CoM model  ──► [feedforward lean] ──────────┴─► [tilt PID] ──► wheel accel ──► ∫ ──► wheel speed
//   joystick turn  ──► [yaw PI on gyro Z] ─────────────────────────────────────────────► left/right split
//
// Like balancing a broom on your hand: the tilt loop moves your hand under the
// broom; the speed loop decides where the broom should lean so you walk where
// you want; the feedforward leans the broom early when you know a weight is
// about to move.
#include "attitude.h"
#include "pid.h"

namespace zav {

struct BalanceParams {
  // Inner tilt loop: output = wheel acceleration (m/s^2) per radian of error.
  // Model: theta'' = (g*theta - a)/L with L ~ 0.1 m. Stable if kp > g.
  // kp 32, kd 2.1 give about 15 rad/s natural frequency, damping 0.7.
  float angKp = 32.0f, angKi = 0.0f, angKd = 2.1f;
  // Outer speed loop: output = lean target (rad) per m/s of speed error.
  float spdKp = 0.12f, spdKi = 0.04f;
  // Position hold (when the stick is centred): m/s per metre of drift.
  float posKp = 0.8f;
  bool  posHold = true;
  // Yaw: differential speed from yaw-rate error.
  float yawKp = 0.4f, yawKi = 0.8f;
  // Limits
  float maxLean = 0.17f;        // rad (~10 deg) the speed loop may request
  float maxAccel = 9.0f;        // m/s^2 wheel acceleration
  float maxSpeed = 0.9f;        // m/s wheel speed
  float maxYawRate = 3.0f;      // rad/s
  float cmdAccel = 0.8f;        // m/s^2 slew on the joystick speed
  float leanRate = 1.5f;        // rad/s max change of the total lean target
  // Geometry
  float wheelRadius = 0.050f;   // m (100 mm wheels)
  float trackWidth = 0.126f;    // m between wheel centres
  int   outerDivider = 5;       // outer loops run every N inner ticks (500/5 = 100 Hz)
};

struct BalanceCommand {
  float speed = 0;        // m/s forward
  float yawRate = 0;      // rad/s, + = turn left
  float ffPitch = 0;      // rad, feedforward lean from the CoM model
};

struct BalanceOutput {
  float leftSpeed = 0, rightSpeed = 0;   // m/s at the wheel rim
  float forwardAccel = 0;                // m/s^2 (fed back to the attitude filter)
  float leanTarget = 0;                  // rad (total: feedforward + speed loop)
  float leanFromSpeed = 0;               // rad
  float groundSpeed = 0;                 // m/s estimate
  float position = 0;                    // m travelled since start
  float speedRef = 0;                    // m/s after slew / position hold
  bool  saturated = false;               // hit accel or speed limit
};

class BalanceController {
 public:
  BalanceParams p;

  void reset(float pitchNow, float ffPitch);
  const BalanceOutput& update(const AttitudeState& att, const BalanceCommand& cmd, float dt);
  const BalanceOutput& output() const { return out_; }

 private:
  void applyGains();
  Pid ang_, spd_, yaw_;
  LowPass1 vLp_{8.0f};
  float wheelV_ = 0;        // integrated forward wheel speed (m/s)
  float vRef_ = 0;
  float holdPos_ = 0;
  float idleTime_ = 0;
  float lean_ = 0;          // rate-limited total lean target
  float leanSpd_ = 0;
  int tick_ = 0;
  BalanceOutput out_;
};

}  // namespace zav
