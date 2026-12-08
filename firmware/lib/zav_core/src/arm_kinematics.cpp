#include "arm_kinematics.h"

namespace zav {

const char* ikResultName(IkResult r) {
  switch (r) {
    case IkResult::Ok: return "ok";
    case IkResult::OutOfReach: return "out of reach";
    case IkResult::TooClose: return "too close";
    case IkResult::JointLimit: return "joint limit";
  }
  return "?";
}

// Chain copied from armAssembly.kcl (each nested group is rotate-then-translate):
// base -rotZ(q1)- turret -trans(0,0,h)- rotY(q2) -trans(L1)- rotY(q3)
//   -trans(L2,0,-off)- rotX(q4) -trans(L3,0,+off)- rotY(q5) -trans(L4,0,-off)- rotX(q6)
ArmFrames ArmKinematics::forward(const float q[kArmJoints]) const {
  ArmFrames out;
  const ArmGeometry& g = geo;
  Pose p = Pose::rot(Mat3::rotZ(q[0]));
  out.f[0] = p;
  p = p.then(Pose::trans(0, 0, g.shoulderHeight)).then(Pose::rot(Mat3::rotY(q[1])));
  out.f[1] = p;
  p = p.then(Pose::trans(g.upper, 0, 0)).then(Pose::rot(Mat3::rotY(q[2])));
  out.f[2] = p;
  p = p.then(Pose::trans(g.forearm, 0, -g.rollOffset)).then(Pose::rot(Mat3::rotX(q[3])));
  out.f[3] = p;
  p = p.then(Pose::trans(g.wristRoll, 0, g.rollOffset)).then(Pose::rot(Mat3::rotY(q[4])));
  out.f[4] = p;
  p = p.then(Pose::trans(g.wristSpan, 0, -g.rollOffset)).then(Pose::rot(Mat3::rotX(q[5])));
  out.f[5] = p;
  out.tip = p.apply({g.nose, 0, 0});
  return out;
}

IkResult ArmKinematics::inverse(const IkTarget& t, float q[kArmJoints], float seedYaw,
                                const JointLimits* lim) const {
  const ArmGeometry& g = geo;
  // 1) Base yaw points the arm's vertical plane at the target.
  float r = std::sqrt(sqr(t.pos.x) + sqr(t.pos.y));
  float yaw = (r < 0.005f) ? seedYaw : std::atan2(t.pos.y, t.pos.x);

  // 2) Work in that plane: horizontal distance r, height z.
  //    Tool direction u = (cos psi, sin psi), tool "up" n = (-sin psi, cos psi).
  //    tip = wrist + (L4 + nose) * u - off * n   ->  solve for the wrist (J5) point.
  float psi = t.pitch;
  float reach = g.wristSpan + g.nose;
  float wr = r   - reach * std::cos(psi) + g.rollOffset * (-std::sin(psi));
  float wz = t.pos.z - reach * std::sin(psi) + g.rollOffset * std::cos(psi);

  // 3) Shoulder -> wrist triangle, sides A (upper) and B (forearm + wrist roll).
  float A = g.upper, B = g.forearm + g.wristRoll;
  float dr = wr, dz = wz - g.shoulderHeight;
  float D2 = dr * dr + dz * dz;
  float D = std::sqrt(D2);
  if (D > A + B - 1e-4f) return IkResult::OutOfReach;
  if (D < std::fabs(A - B) + 1e-4f) return IkResult::TooClose;
  float cb = (D2 - A * A - B * B) / (2.0f * A * B);         // law of cosines
  float beta = elbowSign * std::acos(clamp(cb, -1.0f, 1.0f));  // elbow bend
  float e2 = std::atan2(dz, dr) - std::atan2(B * std::sin(beta), A + B * std::cos(beta));
  float e3 = e2 + beta;                                     // forearm elevation

  float sol[kArmJoints];
  sol[0] = yaw;
  sol[1] = -e2;          // KCL: negative shoulder angle = arm up
  sol[2] = -beta;
  sol[3] = 0.0f;
  sol[4] = e3 - psi;
  sol[5] = t.roll;

  if (lim) {
    for (int i = 0; i < kArmJoints; i++)
      if (sol[i] < lim->lo[i] - 1e-4f || sol[i] > lim->hi[i] + 1e-4f) return IkResult::JointLimit;
  }
  for (int i = 0; i < kArmJoints; i++) q[i] = sol[i];
  return IkResult::Ok;
}

ComResult ComModel::compute(const ArmFrames& fr) const {
  ComResult res;
  float m = cfg.bodyKg;
  Vec3 acc = cfg.bodyCom * cfg.bodyKg;
  for (int i = 0; i < massCount; i++) {
    const ArmMass& am = masses[i];
    Vec3 pArm = (am.frame < 0) ? am.local : fr.f[am.frame].apply(am.local);
    acc = acc + (cfg.armBase + pArm) * am.kg;
    m += am.kg;
  }
  if (cfg.payloadKg > 0) {
    acc = acc + (cfg.armBase + fr.tip) * cfg.payloadKg;
    m += cfg.payloadKg;
  }
  res.totalKg = m;
  res.com = acc * (1.0f / m);
  // Leaning by theta moves the CoM's horizontal position to x*cos + z*sin.
  // Setting that to zero gives theta = -atan2(x, z): CoM forward -> lean back.
  res.balancePitch = -std::atan2(res.com.x, res.com.z);
  return res;
}

const ArmMass kDefaultArmMasses[] = {
  {-1, 0.055f, {0.000f, 0.000f, -0.020f}},   // J1 servo (fixed to body)
  { 0, 0.010f, {0.000f, 0.000f,  0.030f}},   // shoulder mast
  { 0, 0.055f, {0.000f, 0.000f,  0.061f}},   // J2 servo
  { 1, 0.018f, {0.032f, 0.013f,  0.000f}},   // upper link
  { 1, 0.055f, {0.064f, 0.000f,  0.000f}},   // J3 servo
  { 2, 0.016f, {0.030f,-0.013f,  0.000f}},   // forearm link
  { 2, 0.055f, {0.060f, 0.000f, -0.009f}},   // J4 servo
  { 3, 0.006f, {0.014f, 0.000f,  0.004f}},   // wrist roll carrier
  { 3, 0.055f, {0.028f, 0.000f,  0.009f}},   // J5 servo (wrist housing)
  { 4, 0.006f, {0.010f, 0.000f, -0.004f}},   // wrist pitch carrier
  { 4, 0.055f, {0.020f, 0.000f, -0.009f}},   // J6 servo
  { 5, 0.082f, {0.035f, 0.000f,  0.000f}},   // gripper body + gripper servo
};
const int kDefaultArmMassCount = sizeof(kDefaultArmMasses) / sizeof(kDefaultArmMasses[0]);

}  // namespace zav
