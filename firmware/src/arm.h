#pragma once
// The 6-joint arm + gripper: smooth motion, IK jogging, gripper force
// limiting, servo health, and the centre-of-mass feedforward for balance.
#include <Arduino.h>
#include "arm_kinematics.h"

enum class ArmCmdType : uint8_t {
  Pose,        // a = {poseIndex}
  Joints,      // a = q1..q6 in degrees
  MoveTo,      // a = {x, y, z (m, arm base frame), pitch (deg)}
  Jog,         // a = {vx, vy, vz (-1..1), vpitch (-1..1)}, refresh every <300 ms
  Gripper,     // a = {0 open, 1 close, 2 grab (stop on load)}
  Limp,        // torque off (to pose by hand)
  Hold,        // torque on at the current position
  Zero,        // store current joint positions as the CAD zero pose
  Cycle,       // a = {count}: home <-> reach, for the feedforward ON/OFF test
  Stop,        // stop any motion and hold
};

struct ArmCmd {
  ArmCmdType type;
  float a[6];
};

enum ArmPose : uint8_t { POSE_HOME = 0, POSE_READY, POSE_REACH, POSE_COUNT };
extern const char* const kPoseNames[POSE_COUNT];

enum class GripState : uint8_t { Unknown, Open, Closed, Grabbing, Holding };

struct ArmStatus {
  float qCmd[zav::kArmJoints] = {0};    // deg
  float qMeas[zav::kArmJoints] = {0};   // deg
  int16_t gripPos = 0, gripLoad = 0;
  GripState grip = GripState::Unknown;
  uint8_t online = 0;                    // bit i = servo i answered
  float tip[3] = {0, 0, 0};              // m, arm base frame
  float toolPitch = 0;                   // deg
  uint8_t maxTemp = 0;
  float servoV = 0;
  bool moving = false, limp = false, ready = false, unhealthy = false;
  const char* lastIk = "ok";
};

namespace arm {
void begin();
void startTask();
bool post(const ArmCmd& c);
bool poseByName(const char* name, int& idx);
ArmStatus status();
}
