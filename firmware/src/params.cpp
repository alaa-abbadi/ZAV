#include "params.h"
#include <Preferences.h>
#include <string.h>

Params P;

namespace {
volatile uint32_t g_version = 1;
constexpr uint32_t kMagic = 0x5A415601;   // "ZAV" + layout 1

// Defaults. Reasoning for the balance numbers is in docs/FIRMWARE.md.
void fillDefaults(Params& p) {
  memset(&p, 0, sizeof(p));
  p.angKp = 32.0f; p.angKi = 0.0f; p.angKd = 2.1f;
  p.spdKp = 0.12f; p.spdKi = 0.04f; p.posKp = 0.8f; p.posHold = 1;
  p.yawKp = 0.4f; p.yawKi = 0.8f;
  p.maxLeanDeg = 10.0f; p.maxAccel = 9.0f; p.maxSpeed = 0.9f; p.maxYawRate = 3.0f;
  p.cmdAccel = 0.8f; p.leanRate = 1.5f;
  p.joySpeed = 0.5f; p.joyYaw = 2.5f;
  p.fallDeg = 40.0f; p.armDeg = 6.0f; p.autoRestart = 0;
  p.filterMode = 0; p.cfAlpha = 0.98f; p.accelGate = 0.15f; p.imuHeight = 0.076f;
  p.accelComp = 1; p.levelDeg = 0.0f;
  p.ffEnable = 1; p.ffGain = 1.0f; p.ffLookahead = 0.15f;
  p.bodyKg = 1.43f; p.bodyComX = 0.0f; p.bodyComZ = 0.070f; p.armBaseZ = 0.1865f;
  p.payloadKg = 0.0f;
  p.motorMa = 1000.0f; p.wheelRadius = 0.050f; p.trackWidth = 0.126f;
  p.armVel = 1.5f; p.armVelBal = 0.6f; p.jogSpeed = 0.06f;
  const float lo[6] = {-150, -135, -20, -150, -120, -180};
  const float hi[6] = { 150,   20, 150,  150,  120,  180};
  for (int i = 0; i < 6; i++) { p.jOfs[i] = 0; p.jDir[i] = 1; p.jMin[i] = lo[i]; p.jMax[i] = hi[i]; }
  p.gripOpen = 2048 + 600; p.gripClose = 2048 - 300; p.gripLoad = 35.0f;
  p.vbatScale = 1.0f;
}

#define PF(k, v, lo, hi, g, h) {k, &P.v, lo, hi, ParamType::Float, g, h}
#define PB(k, v, g, h)         {k, &P.v, 0, 1, ParamType::Bool, g, h}
#define PN(k, v, lo, hi, g, h) {k, &P.v, lo, hi, ParamType::Int, g, h}

const ParamInfo kTable[] = {
  PF("angKp", angKp, 0, 150, "tilt", "tilt P: wheel accel per rad"),
  PF("angKi", angKi, 0, 100, "tilt", "tilt I"),
  PF("angKd", angKd, 0, 20, "tilt", "tilt D: per rad/s (gyro)"),
  PF("spdKp", spdKp, 0, 1, "speed", "speed P: lean rad per m/s"),
  PF("spdKi", spdKi, 0, 1, "speed", "speed I: finds the balance point"),
  PF("posKp", posKp, 0, 5, "speed", "position hold P"),
  PB("posHold", posHold, "speed", "hold position when stick centred"),
  PF("yawKp", yawKp, 0, 5, "yaw", "yaw rate P"),
  PF("yawKi", yawKi, 0, 10, "yaw", "yaw rate I"),
  PF("maxLeanDeg", maxLeanDeg, 1, 20, "limits", "max lean from speed loop (deg)"),
  PF("maxAccel", maxAccel, 1, 30, "limits", "max wheel accel (m/s^2)"),
  PF("maxSpeed", maxSpeed, 0.1f, 1.5f, "limits", "max wheel speed (m/s)"),
  PF("maxYawRate", maxYawRate, 0.2f, 8, "limits", "max turn rate (rad/s)"),
  PF("cmdAccel", cmdAccel, 0.1f, 5, "limits", "joystick speed ramp (m/s^2)"),
  PF("leanRate", leanRate, 0.1f, 10, "limits", "max lean target change (rad/s)"),
  PF("joySpeed", joySpeed, 0, 1.5f, "drive", "full stick speed (m/s)"),
  PF("joyYaw", joyYaw, 0, 8, "drive", "full stick turn (rad/s)"),
  PF("fallDeg", fallDeg, 10, 60, "safety", "cut motors past this tilt"),
  PF("armDeg", armDeg, 1, 15, "safety", "must be this close to upright to start"),
  PB("autoRestart", autoRestart, "safety", "restart balancing after a fall when held upright"),
  PN("filterMode", filterMode, 0, 1, "filter", "0 complementary, 1 Kalman"),
  PF("cfAlpha", cfAlpha, 0.9f, 0.999f, "filter", "complementary alpha at 500 Hz"),
  PF("accelGate", accelGate, 0.02f, 1, "filter", "distrust accel when |a| off by this (g)"),
  PF("imuHeight", imuHeight, 0, 0.3f, "filter", "IMU height above axle (m)"),
  PB("accelComp", accelComp, "filter", "remove driving accel from tilt"),
  PF("levelDeg", levelDeg, -15, 15, "filter", "IMU mounting offset (deg); set by cal level"),
  PB("ffEnable", ffEnable, "feedforward", "CoM feedforward on/off"),
  PF("ffGain", ffGain, 0, 2, "feedforward", "feedforward scale"),
  PF("ffLookahead", ffLookahead, 0, 0.5f, "feedforward", "preview time (s)"),
  PF("bodyKg", bodyKg, 0.3f, 5, "feedforward", "mass without arm (kg)"),
  PF("bodyComX", bodyComX, -0.05f, 0.05f, "feedforward", "body CoM forward of axle (m)"),
  PF("bodyComZ", bodyComZ, 0, 0.3f, "feedforward", "body CoM above axle (m)"),
  PF("armBaseZ", armBaseZ, 0, 0.4f, "feedforward", "J1 base above axle (m)"),
  PF("payloadKg", payloadKg, 0, 0.5f, "feedforward", "object in gripper (kg)"),
  PF("motorMa", motorMa, 200, 1500, "motors", "TMC2209 RMS current (mA)"),
  PF("wheelRadius", wheelRadius, 0.02f, 0.1f, "motors", "wheel radius (m)"),
  PF("trackWidth", trackWidth, 0.05f, 0.4f, "motors", "wheel spacing (m)"),
  PF("armVel", armVel, 0.1f, 4, "arm", "max joint speed (rad/s)"),
  PF("armVelBal", armVelBal, 0.1f, 4, "arm", "max joint speed while balancing"),
  PF("jogSpeed", jogSpeed, 0.01f, 0.2f, "arm", "gripper jog speed (m/s)"),
  PF("j1Ofs", jOfs[0], -2048, 2048, "arm cal", "J1 zero (ticks)"),
  PF("j2Ofs", jOfs[1], -2048, 2048, "arm cal", "J2 zero (ticks)"),
  PF("j3Ofs", jOfs[2], -2048, 2048, "arm cal", "J3 zero (ticks)"),
  PF("j4Ofs", jOfs[3], -2048, 2048, "arm cal", "J4 zero (ticks)"),
  PF("j5Ofs", jOfs[4], -2048, 2048, "arm cal", "J5 zero (ticks)"),
  PF("j6Ofs", jOfs[5], -2048, 2048, "arm cal", "J6 zero (ticks)"),
  PN("j1Dir", jDir[0], -1, 1, "arm cal", "J1 direction (+1/-1)"),
  PN("j2Dir", jDir[1], -1, 1, "arm cal", "J2 direction"),
  PN("j3Dir", jDir[2], -1, 1, "arm cal", "J3 direction"),
  PN("j4Dir", jDir[3], -1, 1, "arm cal", "J4 direction"),
  PN("j5Dir", jDir[4], -1, 1, "arm cal", "J5 direction"),
  PN("j6Dir", jDir[5], -1, 1, "arm cal", "J6 direction"),
  PF("j1Min", jMin[0], -180, 180, "arm limits", "J1 min (deg)"),
  PF("j1Max", jMax[0], -180, 180, "arm limits", "J1 max (deg)"),
  PF("j2Min", jMin[1], -180, 180, "arm limits", "J2 min (deg)"),
  PF("j2Max", jMax[1], -180, 180, "arm limits", "J2 max (deg)"),
  PF("j3Min", jMin[2], -180, 180, "arm limits", "J3 min (deg)"),
  PF("j3Max", jMax[2], -180, 180, "arm limits", "J3 max (deg)"),
  PF("j4Min", jMin[3], -180, 180, "arm limits", "J4 min (deg)"),
  PF("j4Max", jMax[3], -180, 180, "arm limits", "J4 max (deg)"),
  PF("j5Min", jMin[4], -180, 180, "arm limits", "J5 min (deg)"),
  PF("j5Max", jMax[4], -180, 180, "arm limits", "J5 max (deg)"),
  PF("j6Min", jMin[5], -180, 180, "arm limits", "J6 min (deg)"),
  PF("j6Max", jMax[5], -180, 180, "arm limits", "J6 max (deg)"),
  PF("gripOpen", gripOpen, 0, 4095, "gripper", "open position (ticks)"),
  PF("gripClose", gripClose, 0, 4095, "gripper", "fully closed position (ticks)"),
  PF("gripLoad", gripLoad, 5, 100, "gripper", "stop closing at this load (%)"),
  PF("vbatScale", vbatScale, 0.8f, 1.2f, "battery", "battery reading correction"),
};
#undef PF
#undef PB
#undef PN
constexpr int kCount = sizeof(kTable) / sizeof(kTable[0]);

struct Blob {
  uint32_t magic;
  uint32_t size;
  Params p;
  uint32_t crc;
};

uint32_t crc32(const uint8_t* d, size_t n) {
  uint32_t c = 0xFFFFFFFF;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}
}  // namespace

namespace params {

void setDefaults() { fillDefaults(P); bump(); }

bool load() {
  fillDefaults(P);
  Preferences pref;
  if (!pref.begin("zav", true)) return false;
  Blob b;
  size_t n = pref.getBytes("params", &b, sizeof(b));
  pref.end();
  if (n != sizeof(b) || b.magic != kMagic || b.size != sizeof(Params)) return false;
  if (crc32((const uint8_t*)&b.p, sizeof(Params)) != b.crc) return false;
  P = b.p;
  // Re-clamp in case ranges changed.
  for (int i = 0; i < kCount; i++) {
    float* v = kTable[i].ptr;
    if (!(*v == *v)) *v = kTable[i].lo;   // NaN guard
    if (*v < kTable[i].lo) *v = kTable[i].lo;
    if (*v > kTable[i].hi) *v = kTable[i].hi;
  }
  bump();
  return true;
}

bool save() {
  Blob b;
  b.magic = kMagic; b.size = sizeof(Params); b.p = P;
  b.crc = crc32((const uint8_t*)&b.p, sizeof(Params));
  Preferences pref;
  if (!pref.begin("zav", false)) return false;
  size_t n = pref.putBytes("params", &b, sizeof(b));
  pref.end();
  return n == sizeof(b);
}

int count() { return kCount; }
const ParamInfo& info(int i) { return kTable[i]; }

const ParamInfo* find(const char* key) {
  for (int i = 0; i < kCount; i++)
    if (strcasecmp(kTable[i].key, key) == 0) return &kTable[i];
  return nullptr;
}

bool set(const char* key, float v) {
  const ParamInfo* p = find(key);
  if (!p || !(v == v)) return false;
  if (p->type == ParamType::Bool) v = (v != 0) ? 1.0f : 0.0f;
  if (p->type == ParamType::Int) v = roundf(v);
  if (v < p->lo) v = p->lo;
  if (v > p->hi) v = p->hi;
  if (p->ptr == &P.jDir[0] || p->ptr == &P.jDir[1] || p->ptr == &P.jDir[2] ||
      p->ptr == &P.jDir[3] || p->ptr == &P.jDir[4] || p->ptr == &P.jDir[5]) {
    v = (v < 0) ? -1.0f : 1.0f;   // direction is never 0
  }
  *p->ptr = v;
  bump();
  return true;
}

uint32_t version() { return g_version; }
void bump() { g_version = g_version + 1; }

}  // namespace params
