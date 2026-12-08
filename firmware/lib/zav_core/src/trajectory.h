#pragma once
// Smooth joint motion. A minimum-jerk (quintic) profile starts and stops with
// zero speed AND zero acceleration, so the arm does not "kick" the balancing
// robot. Because the whole path is known in advance, the balance loop can ask
// "where will the arm be in 150 ms?" and lean early (feedforward preview).
#include "arm_kinematics.h"

namespace zav {

// s(u) = 10u^3 - 15u^4 + 6u^5, u in [0,1]. Peak speed = 1.875 * distance / T.
inline float minJerk(float u) {
  u = clamp(u, 0.0f, 1.0f);
  return u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
}

class JointTrajectory {
 public:
  // Plan from `from` to `to`, slow enough that no joint beats maxVel (rad/s).
  void plan(const float from[kArmJoints], const float to[kArmJoints], float maxVel,
            float minDuration = 0.2f) {
    float worst = 0;
    for (int i = 0; i < kArmJoints; i++) {
      a_[i] = from[i]; b_[i] = to[i];
      float d = std::fabs(to[i] - from[i]);
      if (d > worst) worst = d;
    }
    T_ = (maxVel > 0) ? 1.875f * worst / maxVel : minDuration;
    if (T_ < minDuration) T_ = minDuration;
    t_ = 0; active_ = true;
  }
  // Hold still at q.
  void hold(const float q[kArmJoints]) {
    for (int i = 0; i < kArmJoints; i++) a_[i] = b_[i] = q[i];
    T_ = 0; t_ = 0; active_ = false;
  }
  void advance(float dt) { if (active_) { t_ += dt; if (t_ >= T_) active_ = false; } }
  // Sample at (now + ahead) seconds.
  void sample(float ahead, float q[kArmJoints]) const {
    float s = (T_ <= 0) ? 1.0f : minJerk((t_ + ahead) / T_);
    for (int i = 0; i < kArmJoints; i++) q[i] = a_[i] + (b_[i] - a_[i]) * s;
  }
  // Approximate joint speed right now (rad/s), for the servo speed field.
  float speed(int i) const {
    if (!active_ || T_ <= 0) return 0;
    float u = clamp(t_ / T_, 0.0f, 1.0f);
    float ds = 30.0f * u * u * (1 - u) * (1 - u) / T_;   // d/dt of minJerk
    return std::fabs(b_[i] - a_[i]) * ds;
  }
  bool active() const { return active_; }
  float duration() const { return T_; }
  const float* goal() const { return b_; }
 private:
  float a_[kArmJoints] = {0}, b_[kArmJoints] = {0};
  float T_ = 0, t_ = 0;
  bool active_ = false;
};

}  // namespace zav
