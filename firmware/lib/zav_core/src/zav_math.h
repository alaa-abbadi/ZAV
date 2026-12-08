#pragma once
// Small math helpers shared by every module. No Arduino code here, so the
// same file compiles on the ESP32 and on a PC for unit tests.
#include <cmath>
#include <cstdint>

namespace zav {

constexpr float kPi     = 3.14159265358979f;
constexpr float kTwoPi  = 2.0f * kPi;
constexpr float kDeg    = kPi / 180.0f;   // multiply degrees by this to get radians
constexpr float kRad    = 180.0f / kPi;   // multiply radians by this to get degrees
constexpr float kGravity = 9.80665f;      // m/s^2

template <typename T>
constexpr T clamp(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline float sqr(float x) { return x * x; }

// Wrap an angle to (-pi, pi].
inline float wrapPi(float a) {
  while (a > kPi) a -= kTwoPi;
  while (a <= -kPi) a += kTwoPi;
  return a;
}

// Move `current` toward `target` by at most `maxStep`.
inline float slew(float current, float target, float maxStep) {
  float d = target - current;
  if (d > maxStep) d = maxStep;
  if (d < -maxStep) d = -maxStep;
  return current + d;
}

// Zero out small joystick noise and rescale so the output still reaches 1.
inline float deadband(float x, float band) {
  if (std::fabs(x) <= band) return 0.0f;
  float s = (std::fabs(x) - band) / (1.0f - band);
  return x > 0 ? s : -s;
}

struct Vec3 {
  float x = 0, y = 0, z = 0;
  Vec3() = default;
  Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  float norm() const { return std::sqrt(x * x + y * y + z * z); }
};

// 3x3 rotation matrix, row major.
struct Mat3 {
  float m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

  static Mat3 identity() { return Mat3{}; }

  // Right-hand rotations (same convention as KCL / Zoo CAD).
  // rotY(+a) turns +X toward -Z, so a negative shoulder angle lifts the arm.
  static Mat3 rotX(float a) {
    Mat3 r; float c = std::cos(a), s = std::sin(a);
    r.m[1][1] = c; r.m[1][2] = -s;
    r.m[2][1] = s; r.m[2][2] = c;
    return r;
  }
  static Mat3 rotY(float a) {
    Mat3 r; float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c;  r.m[0][2] = s;
    r.m[2][0] = -s; r.m[2][2] = c;
    return r;
  }
  static Mat3 rotZ(float a) {
    Mat3 r; float c = std::cos(a), s = std::sin(a);
    r.m[0][0] = c; r.m[0][1] = -s;
    r.m[1][0] = s; r.m[1][1] = c;
    return r;
  }

  Mat3 operator*(const Mat3& o) const {
    Mat3 r;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++)
        r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
    return r;
  }
  Vec3 operator*(const Vec3& v) const {
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
  }
};

// Rigid transform: rotation then translation. Used for forward kinematics.
struct Pose {
  Mat3 R;
  Vec3 p;
  Pose then(const Pose& child) const { return {R * child.R, p + R * child.p}; }
  Vec3 apply(const Vec3& v) const { return p + R * v; }
  static Pose trans(float x, float y, float z) { Pose t; t.p = {x, y, z}; return t; }
  static Pose rot(const Mat3& r) { Pose t; t.R = r; return t; }
};

}  // namespace zav
