#include "balance_controller.h"

namespace zav {

void BalanceController::applyGains() {
  ang_.g.kp = p.angKp; ang_.g.ki = p.angKi; ang_.g.kd = p.angKd;
  ang_.g.outMin = -p.maxAccel; ang_.g.outMax = p.maxAccel;
  ang_.g.iMin = -0.5f * p.maxAccel; ang_.g.iMax = 0.5f * p.maxAccel;
  ang_.g.dCutoffHz = 0;   // gyro is already clean

  spd_.g.kp = p.spdKp; spd_.g.ki = p.spdKi; spd_.g.kd = 0;
  spd_.g.outMin = -p.maxLean; spd_.g.outMax = p.maxLean;
  spd_.g.iMin = -p.maxLean; spd_.g.iMax = p.maxLean;

  float maxDiff = p.maxYawRate * p.trackWidth * 0.5f;
  yaw_.g.kp = p.yawKp; yaw_.g.ki = p.yawKi; yaw_.g.kd = 0;
  yaw_.g.outMin = -maxDiff; yaw_.g.outMax = maxDiff;
  yaw_.g.iMin = -0.5f * maxDiff; yaw_.g.iMax = 0.5f * maxDiff;
}

void BalanceController::reset(float pitchNow, float ffPitch) {
  applyGains();
  ang_.reset(); spd_.reset(); yaw_.reset();
  vLp_.reset(0);
  wheelV_ = 0; vRef_ = 0; holdPos_ = 0; idleTime_ = 0; tick_ = 0;
  leanSpd_ = 0;
  // Start the lean target where the robot already is (clamped near the
  // feedforward value) so engaging does not cause a jolt.
  lean_ = clamp(pitchNow, ffPitch - 0.05f, ffPitch + 0.05f);
  out_ = BalanceOutput{};
  out_.leanTarget = lean_;
}

const BalanceOutput& BalanceController::update(const AttitudeState& att,
                                               const BalanceCommand& cmdIn, float dt) {
  applyGains();   // cheap; lets gains change live from the web page
  BalanceCommand cmd = cmdIn;
  cmd.speed = clamp(cmd.speed, -p.maxSpeed, p.maxSpeed);
  cmd.yawRate = clamp(cmd.yawRate, -p.maxYawRate, p.maxYawRate);

  // Ground speed: wheel speed relative to the body plus the body's own
  // rotation (pitching forward rolls the wheel forward too).
  float vGround = vLp_.update(wheelV_ + p.wheelRadius * att.pitchRate, dt);
  out_.position += vGround * dt;

  // ---- Outer loop (speed / position), slower ----
  int div = p.outerDivider < 1 ? 1 : p.outerDivider;
  if (tick_++ % div == 0) {
    float dtO = dt * div;
    bool stickIdle = std::fabs(cmd.speed) < 0.01f;
    idleTime_ = stickIdle ? idleTime_ + dtO : 0;
    float target = cmd.speed;
    if (p.posHold && idleTime_ > 0.5f) {
      if (idleTime_ - dtO <= 0.5f) holdPos_ = out_.position;   // latch where we stopped
      target = clamp(p.posKp * (holdPos_ - out_.position), -0.3f, 0.3f);
    }
    vRef_ = slew(vRef_, target, p.cmdAccel * dtO);
    // Positive gain: to speed up forward, lean forward (inner loop drives under).
    leanSpd_ = spd_.update(vRef_, vGround, dtO);
  }

  // ---- Total lean target, rate limited ----
  float wanted = cmd.ffPitch + leanSpd_;
  lean_ = slew(lean_, wanted, p.leanRate * dt);

  // ---- Inner tilt loop, every tick ----
  // Pid gives kp*(target - pitch) - kd*rate; wheel accel is the negative:
  // leaning forward past the target -> accelerate forward to get under it.
  float accel = -ang_.updateWithRate(lean_, att.pitch, att.pitchRate, dt);
  bool sat = std::fabs(accel) >= p.maxAccel - 1e-3f;

  wheelV_ += accel * dt;
  if (wheelV_ > p.maxSpeed) { wheelV_ = p.maxSpeed; sat = true; }
  if (wheelV_ < -p.maxSpeed) { wheelV_ = -p.maxSpeed; sat = true; }

  // ---- Yaw split ----
  float corr = yaw_.update(cmd.yawRate, att.yawRate, dt);
  float diff = cmd.yawRate * p.trackWidth * 0.5f + corr;

  out_.leftSpeed = wheelV_ - diff;
  out_.rightSpeed = wheelV_ + diff;
  out_.forwardAccel = accel;
  out_.leanTarget = lean_;
  out_.leanFromSpeed = leanSpd_;
  out_.groundSpeed = vGround;
  out_.speedRef = vRef_;
  out_.saturated = sat;
  return out_;
}

}  // namespace zav
