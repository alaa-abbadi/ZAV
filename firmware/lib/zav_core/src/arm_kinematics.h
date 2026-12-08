#pragma once
// Arm kinematics for ZAV's 6-joint arm, matching cad/zoo/armAssembly.kcl.
//
// Joint order (same as homeAngles in armDatums.kcl):
//   q[0] J1 base yaw    (about Z)
//   q[1] J2 shoulder    (about Y)   negative = lift up
//   q[2] J3 elbow       (about Y)
//   q[3] J4 forearm roll(about X)
//   q[4] J5 wrist pitch (about Y)
//   q[5] J6 wrist roll  (about X)
// The gripper (servo 7) is separate.
//
// Forward kinematics (FK): joint angles -> where the gripper is.
// Inverse kinematics (IK):  where I want the gripper -> joint angles.
// IK is solved with the law of cosines on the shoulder-elbow-wrist triangle.
#include "zav_math.h"

namespace zav {

constexpr int kArmJoints = 6;

struct ArmGeometry {               // metres, defaults from armDatums.kcl
  float shoulderHeight = 0.061f;   // J1 axis base to J2 axis
  float upper          = 0.064f;   // J2 -> J3
  float forearm        = 0.060f;   // J3 -> J4 housing
  float wristRoll      = 0.028f;   // J4 -> J5
  float wristSpan      = 0.020f;   // J5 -> J6
  float rollOffset     = 0.009f;   // the J4/J6 axes sit 9 mm off the link line
  float nose           = 0.070f;   // J6 frame -> fingertip
};

// Point mass attached to one arm frame. frame -1 = fixed to the robot body.
struct ArmMass { int frame; float kg; Vec3 local; };

struct ArmFrames {
  Pose f[kArmJoints];   // frame k = pose after joint k
  Vec3 tip;             // fingertip, arm base frame
};

struct IkTarget {
  Vec3 pos;             // fingertip position in arm base frame (m)
  float pitch = 0;      // tool elevation: 0 = horizontal, +90deg = pointing up
  float roll = 0;       // J6 roll (passed straight through)
};

enum class IkResult : uint8_t { Ok = 0, OutOfReach, TooClose, JointLimit };
const char* ikResultName(IkResult r);

struct JointLimits { float lo[kArmJoints]; float hi[kArmJoints]; };

class ArmKinematics {
 public:
  ArmGeometry geo;
  int elbowSign = -1;   // -1 = elbow up (matches CAD poses), +1 = elbow down

  ArmFrames forward(const float q[kArmJoints]) const;

  // Tool elevation angle for given joints (valid when J4 = 0).
  static float toolPitch(const float q[kArmJoints]) { return -(q[1] + q[2] + q[4]); }

  // Solve with J4 held at 0. `seedYaw` is used when the target is right above J1.
  IkResult inverse(const IkTarget& t, float qOut[kArmJoints], float seedYaw,
                   const JointLimits* lim = nullptr) const;
};

// Centre-of-mass model of the whole robot, used for balance feedforward.
struct ComConfig {
  float bodyKg = 1.43f;            // everything except the moving arm
  Vec3  bodyCom{0.0f, 0.0f, 0.070f};  // body CoM relative to axle centre (m)
  Vec3  armBase{0.0f, 0.0f, 0.1865f}; // J1 base relative to axle centre (m)
  float payloadKg = 0.0f;          // object in the gripper
};

struct ComResult {
  Vec3 com;            // whole-robot CoM in body frame, relative to axle (m)
  float totalKg = 0;
  float balancePitch = 0;  // rad: lean needed to put the CoM over the axle
};

class ComModel {
 public:
  ComConfig cfg;
  const ArmMass* masses = nullptr;
  int massCount = 0;
  ComResult compute(const ArmFrames& frames) const;
};

// Default arm mass table (planning numbers from cad/zoo/MASS.md, ST3215 ~55 g).
extern const ArmMass kDefaultArmMasses[];
extern const int kDefaultArmMassCount;

}  // namespace zav
