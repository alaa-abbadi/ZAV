#include "arm.h"
#include <freertos/queue.h>
#include "config.h"
#include "params.h"
#include "servo_bus.h"
#include "shared.h"
#include "trajectory.h"

using namespace zav;

const char* const kPoseNames[POSE_COUNT] = {"home", "ready", "reach"};

namespace {
// Pose table in degrees, same convention as cad/zoo/armDatums.kcl.
const float kPoses[POSE_COUNT][kArmJoints] = {
  {0, -125, 130, 0, -78, 0},   // home: folded (CAD homeAngles)
  {0,  -70, 110, 0, -40, 0},   // ready: gripper in front, low CoM shift
  {0,  -12,  28, 0, -16, 0},   // reach: forward (CAD reachAngles)
};

QueueHandle_t s_queue = nullptr;
Shared<ArmStatus> s_status;

ArmKinematics s_kin;
ComModel s_com;
JointTrajectory s_traj;
ServoState s_servo[SERVO_COUNT];

float s_q[kArmJoints] = {0};          // commanded joint angles now (rad)
IkTarget s_tgt;                       // Cartesian target used while jogging
float s_jog[4] = {0, 0, 0, 0};
uint32_t s_jogMs = 0;
bool s_limp = false;
bool s_frozen = false;                // kill switch
bool s_ready = false;
bool s_synced[SERVO_COUNT] = {false};   // we know where this servo is, safe to command
uint8_t s_rr = 0;                     // round-robin feedback index
uint32_t s_tick = 0;

GripState s_grip = GripState::Unknown;
float s_gripGoal = 2048;

int s_cycleLeft = 0;                  // home <-> reach test
float s_cycleWait = 0;
bool s_battHomeDone = false;

constexpr float kTicksPerRad = SERVO_TICKS_PER_REV / kTwoPi;

int16_t radToTicks(int j, float q) {
  float t = 2048.0f + P.jDir[j] * q * kTicksPerRad + P.jOfs[j];
  return (int16_t)clamp(lroundf(t), 0L, 4095L);
}
float ticksToRad(int j, int16_t t) {
  float dir = P.jDir[j] < 0 ? -1.0f : 1.0f;
  return dir * ((float)t - 2048.0f - P.jOfs[j]) / kTicksPerRad;
}

JointLimits limits() {
  JointLimits L;
  for (int i = 0; i < kArmJoints; i++) { L.lo[i] = P.jMin[i] * kDeg; L.hi[i] = P.jMax[i] * kDeg; }
  return L;
}
void clampToLimits(float q[kArmJoints]) {
  for (int i = 0; i < kArmJoints; i++) q[i] = clamp(q[i], P.jMin[i] * kDeg, P.jMax[i] * kDeg);
}

float maxVel() {
  RobotState st = g_telemetry.read().state;
  return (st == RobotState::Balancing || st == RobotState::Arming) ? P.armVelBal : P.armVel;
}

void syncTargetFromJoints() {
  ArmFrames fr = s_kin.forward(s_q);
  s_tgt.pos = fr.tip;
  s_tgt.pitch = ArmKinematics::toolPitch(s_q);
  s_tgt.roll = s_q[5];
}

void planTo(const float goalRad[kArmJoints]) {
  float g[kArmJoints];
  memcpy(g, goalRad, sizeof(g));
  clampToLimits(g);
  s_traj.plan(s_q, g, maxVel());
}

void planPose(int idx) {
  if (idx < 0 || idx >= POSE_COUNT) return;
  float g[kArmJoints];
  for (int i = 0; i < kArmJoints; i++) g[i] = kPoses[idx][i] * kDeg;
  planTo(g);
}

void handle(const ArmCmd& c, ArmStatus& st) {
  if (s_frozen && c.type != ArmCmdType::Limp && c.type != ArmCmdType::Stop) return;
  switch (c.type) {
    case ArmCmdType::Pose: planPose((int)c.a[0]); s_cycleLeft = 0; break;
    case ArmCmdType::Joints: {
      float g[kArmJoints];
      for (int i = 0; i < kArmJoints; i++) g[i] = c.a[i] * kDeg;
      planTo(g);
      break;
    }
    case ArmCmdType::MoveTo: {
      IkTarget t; t.pos = {c.a[0], c.a[1], c.a[2]}; t.pitch = c.a[3] * kDeg; t.roll = s_q[5];
      float sol[kArmJoints];
      JointLimits L = limits();
      IkResult r = s_kin.inverse(t, sol, s_q[0], &L);
      st.lastIk = ikResultName(r);
      if (r == IkResult::Ok) planTo(sol);
      break;
    }
    case ArmCmdType::Jog:
      for (int i = 0; i < 4; i++) s_jog[i] = clamp(c.a[i], -1.0f, 1.0f);
      s_jogMs = millis();
      break;
    case ArmCmdType::Gripper:
      if (c.a[0] < 0.5f) { s_gripGoal = P.gripOpen; s_grip = GripState::Open; }
      else if (c.a[0] < 1.5f) { s_gripGoal = P.gripClose; s_grip = GripState::Closed; }
      else { s_grip = GripState::Grabbing; s_gripGoal = s_servo[GRIPPER_INDEX].online ? s_servo[GRIPPER_INDEX].position : P.gripOpen; }
      break;
    case ArmCmdType::Limp:
      g_servos.torqueAll(false);
      s_limp = true; s_traj.hold(s_q); s_cycleLeft = 0;
      break;
    case ArmCmdType::Hold:
      // Take the measured pose as the new command first, so nothing jumps.
      for (int i = 0; i < kArmJoints; i++)
        if (s_servo[i].online) s_q[i] = ticksToRad(i, s_servo[i].position);
      s_traj.hold(s_q);
      syncTargetFromJoints();
      s_limp = false;
      g_servos.torqueAll(true);
      break;
    case ArmCmdType::Zero:
      // Arm must be limp and posed by hand at the CAD zero (all links straight forward).
      for (int i = 0; i < kArmJoints; i++) {
        if (!s_servo[i].online) continue;
        P.jOfs[i] = (float)s_servo[i].position - 2048.0f;
      }
      params::bump();
      Serial.println("[arm] zero stored in RAM; type `save` to keep it");
      break;
    case ArmCmdType::Cycle:
      s_cycleLeft = (int)c.a[0] * 2; s_cycleWait = 0;
      break;
    case ArmCmdType::Stop:
      s_traj.hold(s_q); s_cycleLeft = 0;
      for (float& v : s_jog) v = 0;
      break;
  }
}

void stepJog(float dt, ArmStatus& st) {
  if (millis() - s_jogMs > 300) for (float& v : s_jog) v = 0;   // dead-man
  bool any = false;
  for (float v : s_jog) if (fabsf(v) > 0.02f) any = true;
  if (!any) return;
  if (s_traj.active()) { s_traj.hold(s_q); }
  syncTargetFromJoints();
  IkTarget t = s_tgt;
  float sp = P.jogSpeed;
  // Jog in the robot frame (x forward, y left, z up).
  t.pos.x += s_jog[0] * sp * dt;
  t.pos.y += s_jog[1] * sp * dt;
  t.pos.z += s_jog[2] * sp * dt;
  t.pitch += s_jog[3] * 1.0f * dt;   // rad/s
  float sol[kArmJoints];
  JointLimits L = limits();
  IkResult r = s_kin.inverse(t, sol, s_q[0], &L);
  st.lastIk = ikResultName(r);
  if (r != IkResult::Ok) return;
  // Respect the joint speed limit even when IK jumps (e.g. near the J1 axis).
  float vmax = maxVel() * dt;
  for (int i = 0; i < kArmJoints; i++) s_q[i] = slew(s_q[i], sol[i], vmax);
  s_traj.hold(s_q);
}

void stepCycle(float dt) {
  if (s_cycleLeft <= 0 || s_traj.active()) return;
  s_cycleWait += dt;
  if (s_cycleWait < 2.0f) return;   // pause so the plot shows the settle
  s_cycleWait = 0;
  planPose((s_cycleLeft % 2 == 0) ? POSE_REACH : POSE_HOME);
  s_cycleLeft--;
}

void stepGripper(float dt) {
  ServoState& g = s_servo[GRIPPER_INDEX];
  if (s_grip == GripState::Grabbing) {
    float loadPct = fabsf(g.load) * 0.1f;
    if (g.online && loadPct > P.gripLoad) {
      // Something is in the jaws: hold just past where it touched.
      float dirToClose = (P.gripClose > P.gripOpen) ? 1.0f : -1.0f;
      s_gripGoal = g.position + dirToClose * 25.0f;
      s_grip = GripState::Holding;
    } else {
      s_gripGoal = slew(s_gripGoal, P.gripClose, 400.0f * dt);   // ticks/s, gentle
      if (fabsf(s_gripGoal - P.gripClose) < 1.0f) s_grip = GripState::Closed;
    }
  }
}

void writeServos() {
  if (s_limp) return;
  uint8_t ids[SERVO_COUNT];
  int16_t pos[SERVO_COUNT];
  uint16_t spd[SERVO_COUNT];
  uint8_t n = 0;
  float vmax = maxVel();
  for (int i = 0; i < kArmJoints; i++) {
    if (!s_synced[i]) continue;   // never send a goal to a servo we have not read yet
    ids[n] = SERVO_IDS[i];
    pos[n] = radToTicks(i, s_q[i]);
    // Speed field: a little above what the trajectory needs, so the servo
    // tracks smoothly between our 50 Hz updates without lagging.
    float w = s_traj.active() ? s_traj.speed(i) : vmax;
    spd[n] = (uint16_t)clamp(w * kTicksPerRad * 1.3f + 100.0f, 100.0f, 3000.0f);
    n++;
  }
  if (s_synced[GRIPPER_INDEX]) {
    ids[n] = SERVO_IDS[GRIPPER_INDEX];
    pos[n] = (int16_t)clamp(lroundf(s_gripGoal), 0L, 4095L);
    spd[n] = 1500;
    n++;
  }
  if (n) g_servos.syncGoal(ids, pos, spd, n, 0);
}

void readFeedback() {
  // One servo per tick (7 servos -> each refreshed every 140 ms) plus the
  // gripper every tick while grabbing.
  int i = s_rr;
  if (g_servos.readFeedback(SERVO_IDS[i], s_servo[i]) && !s_synced[i]) {
    // Servo seen for the first time (or plugged in late): start from where it is.
    if (i < kArmJoints) {
      s_q[i] = clamp(ticksToRad(i, s_servo[i].position), P.jMin[i] * kDeg, P.jMax[i] * kDeg);
      s_traj.hold(s_q);
    } else {
      s_gripGoal = s_servo[i].position;
    }
    s_synced[i] = true;
    if (!s_limp) g_servos.torque(SERVO_IDS[i], true);
  }
  s_rr = (s_rr + 1) % SERVO_COUNT;
  if (s_grip == GripState::Grabbing && s_rr != GRIPPER_INDEX)
    g_servos.readFeedback(SERVO_IDS[GRIPPER_INDEX], s_servo[GRIPPER_INDEX]);
}

void publish(ArmStatus& st) {
  // ---- Centre of mass feedforward ----
  float qAhead[kArmJoints];
  if (s_traj.active()) s_traj.sample(P.ffLookahead, qAhead);
  else memcpy(qAhead, s_q, sizeof(qAhead));
  if (s_limp) {   // someone is moving it by hand: trust the encoders
    for (int i = 0; i < kArmJoints; i++)
      if (s_servo[i].online) qAhead[i] = ticksToRad(i, s_servo[i].position);
  }
  s_com.cfg.bodyKg = P.bodyKg;
  s_com.cfg.bodyCom = {P.bodyComX, 0.0f, P.bodyComZ};
  s_com.cfg.armBase = {0.0f, 0.0f, P.armBaseZ};
  s_com.cfg.payloadKg = (s_grip == GripState::Holding) ? P.payloadKg : 0.0f;
  ComResult com = s_com.compute(s_kin.forward(qAhead));
  ArmFeedforward ff;
  ff.rawPitch = com.balancePitch;
  ff.ffPitch = (P.ffEnable > 0.5f) ? P.ffGain * com.balancePitch : 0.0f;
  ff.comX = com.com.x; ff.comY = com.com.y; ff.comZ = com.com.z;
  ff.moving = s_traj.active();
  g_armFF.write(ff);

  // ---- Status for the web page ----
  ArmFrames fr = s_kin.forward(s_q);
  uint8_t online = 0, maxT = 0;
  float v = 0;
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (s_servo[i].online) { online |= (1 << i); if (s_servo[i].temperature > maxT) maxT = s_servo[i].temperature; v = s_servo[i].voltage; }
  }
  for (int i = 0; i < kArmJoints; i++) {
    st.qCmd[i] = s_q[i] * kRad;
    st.qMeas[i] = s_servo[i].online ? ticksToRad(i, s_servo[i].position) * kRad : NAN;
  }
  st.gripPos = s_servo[GRIPPER_INDEX].position;
  st.gripLoad = s_servo[GRIPPER_INDEX].load;
  st.grip = s_grip;
  st.online = online;
  st.tip[0] = fr.tip.x; st.tip[1] = fr.tip.y; st.tip[2] = fr.tip.z;
  st.toolPitch = ArmKinematics::toolPitch(s_q) * kRad;
  st.maxTemp = maxT;
  st.servoV = v;
  st.moving = s_traj.active();
  st.limp = s_limp;
  st.ready = s_ready;
  s_status.write(st);
}

void armTask(void*) {
  const TickType_t period = pdMS_TO_TICKS(1000 / ARM_HZ);
  TickType_t last = xTaskGetTickCount();
  ArmStatus st;
  const float dt = 1.0f / ARM_HZ;
  for (;;) {
    vTaskDelayUntil(&last, period);
    s_tick++;
    uint32_t faults = g_telemetry.read().faults | g_power.read().faults;

    // Kill switch: stop all arm motion and hold where we are.
    bool kill = faults & F_KILL;
    if (kill && !s_frozen) { s_traj.hold(s_q); s_cycleLeft = 0; for (float& j : s_jog) j = 0; }
    s_frozen = kill;

    // Critical battery: fold the arm once to lower the CoM before the cut.
    if ((faults & (W_BATT_CRIT | F_BATT_CRIT)) && !s_battHomeDone && !s_frozen && !s_limp) {
      planPose(POSE_HOME); s_battHomeDone = true;
    }

    ArmCmd c;
    while (xQueueReceive(s_queue, &c, 0) == pdTRUE) handle(c, st);

    if (!s_frozen && !s_limp) {
      stepCycle(dt);
      if (s_traj.active()) { s_traj.advance(dt); s_traj.sample(0, s_q); }
      stepJog(dt, st);
      stepGripper(dt);
    }
    writeServos();
    readFeedback();

    // Health: missing, hot (> 65 C) or error bits -> warning.
    bool bad = false;
    for (int i = 0; i < SERVO_COUNT; i++) {
      const ServoState& s = s_servo[i];
      if (!s.online || s.temperature > 65 || (s.error & (sts::ERR_TEMP | sts::ERR_OVERLOAD | sts::ERR_CURRENT))) bad = true;
    }
    st.ready = s_ready;
    st.unhealthy = bad;   // the safety task turns this into the W_ARM warning
    publish(st);
  }
}
}  // namespace

namespace arm {

void begin() {
  s_queue = xQueueCreate(16, sizeof(ArmCmd));
  s_com.masses = kDefaultArmMasses;
  s_com.massCount = kDefaultArmMassCount;
  // Until we hear from the servos, assume the CAD home pose.
  for (int i = 0; i < kArmJoints; i++) s_q[i] = kPoses[POSE_HOME][i] * kDeg;
  s_traj.hold(s_q);

  g_servos.begin();
  int found = 0;
  for (int i = 0; i < SERVO_COUNT; i++) {
    // Read where each servo really is, so enabling torque causes no jump.
    for (int tries = 0; tries < 3 && !s_servo[i].online; tries++)
      g_servos.readFeedback(SERVO_IDS[i], s_servo[i]);
    if (s_servo[i].online) {
      found++;
      if (i < kArmJoints) s_q[i] = ticksToRad(i, s_servo[i].position);
      else s_gripGoal = s_servo[i].position;
      s_synced[i] = true;
    }
  }
  clampToLimits(s_q);
  s_traj.hold(s_q);
  syncTargetFromJoints();
  Serial.printf("[arm] %d/%d servos answered\n", found, SERVO_COUNT);
  if (found > 0) {
    writeServos();                 // goal = present position, so nothing jumps
    g_servos.torqueAll(true);      // the arm only moves when you ask it to
  }
  s_ready = found == SERVO_COUNT;
}

void startTask() {
  xTaskCreatePinnedToCore(armTask, "arm", 6144, nullptr, 5, nullptr, CORE_IO);
}

bool post(const ArmCmd& c) { return s_queue && xQueueSend(s_queue, &c, 0) == pdTRUE; }

bool poseByName(const char* name, int& idx) {
  for (int i = 0; i < POSE_COUNT; i++)
    if (strcasecmp(name, kPoseNames[i]) == 0) { idx = i; return true; }
  return false;
}

ArmStatus status() { return s_status.read(); }

}  // namespace arm
