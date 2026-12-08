#pragma once
// Live-tunable settings. Each one has a short name used by the web page and
// the serial console (`set angKp 30`), a range, and a default. `save` stores
// the whole set in flash (NVS) so it survives a reboot.
#include <Arduino.h>

struct Params {
  // Balance: tilt loop (wheel accel m/s^2 per rad)
  float angKp, angKi, angKd;
  // Balance: speed loop (lean rad per m/s) and position hold
  float spdKp, spdKi, posKp, posHold;
  // Yaw
  float yawKp, yawKi;
  // Limits
  float maxLeanDeg, maxAccel, maxSpeed, maxYawRate, cmdAccel, leanRate;
  // Driving feel (joystick full scale)
  float joySpeed, joyYaw;
  // Safety
  float fallDeg, armDeg, autoRestart;
  // Attitude filter
  float filterMode, cfAlpha, accelGate, imuHeight, accelComp, levelDeg;
  // Feedforward
  float ffEnable, ffGain, ffLookahead, bodyKg, bodyComX, bodyComZ, armBaseZ, payloadKg;
  // Motors
  float motorMa, wheelRadius, trackWidth;
  // Arm
  float armVel, armVelBal, jogSpeed;
  float jOfs[6], jDir[6], jMin[6], jMax[6];
  float gripOpen, gripClose, gripLoad;
  // Battery
  float vbatScale;
};

enum class ParamType : uint8_t { Float, Bool, Int };

struct ParamInfo {
  const char* key;     // <= 15 chars
  float* ptr;
  float lo, hi;
  ParamType type;
  const char* group;   // web page section
  const char* help;
};

extern Params P;   // the live parameter set

namespace params {
void setDefaults();
bool load();                 // false if nothing valid saved (defaults kept)
bool save();
int count();
const ParamInfo& info(int i);
const ParamInfo* find(const char* key);
bool set(const char* key, float value);   // clamps to range; bumps version
uint32_t version();                        // increments on every change
void bump();
}
