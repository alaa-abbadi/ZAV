// Unit tests for lib/zav_core. Run on a PC:  pio test -e native
// They include a small physics simulation of ZAV balancing, so a sign
// mistake in the controller fails here instead of on the real robot.
#include <unity.h>
#include <initializer_list>
#include "arm_kinematics.h"
#include "attitude.h"
#include "balance_controller.h"
#include "filters.h"
#include "pid.h"
#include "sts_protocol.h"
#include "trajectory.h"

using namespace zav;

void setUp() {}
void tearDown() {}

// ---------------- Servo protocol ----------------
void test_sts_ping_packet() {
  uint8_t p[8];
  size_t n = sts::buildPing(1, p, sizeof(p));
  TEST_ASSERT_EQUAL(6, n);
  const uint8_t expect[6] = {0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB};   // ~(1+2+1)=0xFB
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, p, 6);
}

void test_sts_sync_write_layout() {
  uint8_t ids[2] = {1, 2}, data[14], p[64];
  sts::packGoal(0, 2048, 1000, data);
  sts::packGoal(0, 1000, 500, data + 7);
  size_t n = sts::buildSyncWrite(sts::ACC, 7, ids, data, 2, p, sizeof(p));
  TEST_ASSERT_EQUAL(8 + 2 * 8, n);
  TEST_ASSERT_EQUAL_HEX8(0xFE, p[2]);
  TEST_ASSERT_EQUAL(n - 4, p[3]);          // LEN = bytes after LEN
  TEST_ASSERT_EQUAL_HEX8(0x83, p[4]);
  TEST_ASSERT_EQUAL(41, p[5]);
  TEST_ASSERT_EQUAL(1, p[7]);
  TEST_ASSERT_EQUAL_HEX8(0x00, p[9]);       // 2048 low byte
  TEST_ASSERT_EQUAL_HEX8(0x08, p[10]);      // 2048 high byte
  TEST_ASSERT_EQUAL(sts::checksum(p + 2, n - 3), p[n - 1]);
}

void test_sts_parser_reads_reply_and_skips_garbage() {
  // garbage, then reply from ID 3: error 0, data 0x00 0x08 (2048)
  uint8_t r[] = {0x12, 0xFF, 0x00, 0xFF, 0xFF, 0x03, 0x04, 0x00, 0x00, 0x08, 0x00};
  r[10] = sts::checksum(r + 5, 5);
  sts::ReplyParser parser; sts::Reply rep;
  bool got = false;
  for (uint8_t b : r) got |= parser.feed(b, rep);
  TEST_ASSERT_TRUE(got);
  TEST_ASSERT_EQUAL(3, rep.id);
  TEST_ASSERT_EQUAL(2, rep.len);
  TEST_ASSERT_EQUAL(2048, rep.data[0] | (rep.data[1] << 8));
}

void test_sts_parser_rejects_bad_checksum() {
  uint8_t r[] = {0xFF, 0xFF, 0x03, 0x02, 0x00, 0x00};
  sts::ReplyParser parser; sts::Reply rep;
  bool got = false;
  for (uint8_t b : r) got |= parser.feed(b, rep);
  TEST_ASSERT_FALSE(got);
  TEST_ASSERT_EQUAL(1, parser.badChecksums);
}

void test_sts_sign_magnitude() {
  TEST_ASSERT_EQUAL(-5, sts::decodeSigned(sts::encodeSigned(-5, 15), 15));
  TEST_ASSERT_EQUAL(-300, sts::decodeSigned(0x0400 | 300, 10));
}

// ---------------- Arm kinematics ----------------
static void deg(float* q, std::initializer_list<float> d) { int i = 0; for (float v : d) q[i++] = v * kDeg; }

void test_fk_reach_pose_matches_cad() {
  // CAD notes: forward pose reaches about 237 mm from J1.
  ArmKinematics k; float q[6];
  deg(q, {0, -12, 28, 0, -16, 0});
  ArmFrames f = k.forward(q);
  TEST_ASSERT_FLOAT_WITHIN(0.004f, 0.237f, f.tip.x);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, f.tip.y);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.0f, ArmKinematics::toolPitch(q));   // gripper level
}

void test_ik_inverts_fk_over_workspace() {
  ArmKinematics k;
  int tested = 0;
  for (float yaw = -60; yaw <= 60; yaw += 30)
    for (float sh = -120; sh <= -10; sh += 22)
      for (float el = 20; el <= 130; el += 22)
        for (float wr = -60; wr <= 30; wr += 30) {
          float q[6]; deg(q, {yaw, sh, el, 0, wr, 10});
          ArmFrames f = k.forward(q);
          IkTarget t; t.pos = f.tip; t.pitch = ArmKinematics::toolPitch(q); t.roll = q[5];
          float s[6];
          if (k.inverse(t, s, 0) != IkResult::Ok) continue;
          ArmFrames g = k.forward(s);
          TEST_ASSERT_FLOAT_WITHIN(1e-4f, f.tip.x, g.tip.x);
          TEST_ASSERT_FLOAT_WITHIN(1e-4f, f.tip.y, g.tip.y);
          TEST_ASSERT_FLOAT_WITHIN(1e-4f, f.tip.z, g.tip.z);
          TEST_ASSERT_FLOAT_WITHIN(1e-4f, t.pitch, ArmKinematics::toolPitch(s));
          tested++;
        }
  TEST_ASSERT_GREATER_THAN(100, tested);
}

void test_ik_elbow_up_returns_cad_angles() {
  ArmKinematics k; float q[6], s[6];
  deg(q, {0, -125, 130, 0, -78, 0});   // CAD home
  ArmFrames f = k.forward(q);
  IkTarget t; t.pos = f.tip; t.pitch = ArmKinematics::toolPitch(q);
  TEST_ASSERT_EQUAL(IkResult::Ok, k.inverse(t, s, 0));
  for (int i = 0; i < 6; i++) TEST_ASSERT_FLOAT_WITHIN(1e-3f, q[i], s[i]);
}

void test_ik_out_of_reach() {
  ArmKinematics k; float s[6];
  IkTarget t; t.pos = {0.6f, 0, 0.1f};
  TEST_ASSERT_EQUAL(IkResult::OutOfReach, k.inverse(t, s, 0));
}

void test_com_reaching_forward_needs_lean_back() {
  ArmKinematics k; ComModel m;
  m.masses = kDefaultArmMasses; m.massCount = kDefaultArmMassCount;
  float home[6], reach[6];
  deg(home, {0, -125, 130, 0, -78, 0});
  deg(reach, {0, -12, 28, 0, -16, 0});
  ComResult a = m.compute(k.forward(home));
  ComResult b = m.compute(k.forward(reach));
  TEST_ASSERT_TRUE(b.com.x > a.com.x);               // CoM moves forward
  TEST_ASSERT_TRUE(b.balancePitch < a.balancePitch); // so lean back more
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.9f, b.totalKg);
}

// ---------------- Filters / PID ----------------
void test_kalman_learns_gyro_bias() {
  KalmanAngle kf; kf.reset(0);
  for (int i = 0; i < 20000; i++) kf.update(0.02f, 0.0f, 0.002f);   // still, gyro bias 0.02
  TEST_ASSERT_FLOAT_WITHIN(0.003f, 0.02f, kf.bias());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, kf.angle());
}

void test_complementary_follows_accel() {
  Complementary cf; cf.reset(0);
  for (int i = 0; i < 2000; i++) cf.update(0, 0.1f, 0.002f, 0.98f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.1f, cf.angle());
}

void test_pid_antiwindup() {
  Pid p; p.g.kp = 1; p.g.ki = 10; p.g.outMin = -1; p.g.outMax = 1; p.reset();
  for (int i = 0; i < 1000; i++) p.update(100, 0, 0.01f);
  TEST_ASSERT_TRUE(p.integral() < 1.01f);
}

void test_min_jerk_endpoints() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, minJerk(0));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1, minJerk(1));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, minJerk(0.5f));
}

// ---------------- Closed-loop balance simulation ----------------
// Inverted pendulum on a wheel whose acceleration we command (steppers).
//   theta'' = (g*sin(theta - thetaEq) - a*cos(theta)) / L
// thetaEq != 0 models a CoM that is not over the axle (arm reaching).
struct Sim {
  float L = 0.10f, th = 0, w = 0, x = 0, v = 0, thetaEq = 0;
  BalanceController c;
  AttitudeEstimator est;
  float lastAccel = 0;
  bool useEstimator = false;

  void step(const BalanceCommand& cmd, float dt) {
    AttitudeState s;
    if (useEstimator) {
      ImuSample m;
      m.gyro = {0, w, 0};
      // specific force seen by an IMU at the axle: gravity reaction + cart accel
      m.accel = {-std::sin(th) + lastAccel / kGravity * std::cos(th), 0, std::cos(th)};
      s = est.update(m, dt, lastAccel);
    } else {
      s.pitch = th; s.pitchRate = w;
    }
    const BalanceOutput& o = c.update(s, cmd, dt);
    float vWheel = 0.5f * (o.leftSpeed + o.rightSpeed);
    float a = (vWheel - v) / dt;              // stepper follows the speed command
    lastAccel = a;
    float acc = (kGravity * std::sin(th - thetaEq) - a * std::cos(th)) / L;
    w += acc * dt; th += w * dt;
    v = vWheel; x += v * dt;
  }
};

void test_sim_recovers_from_5_degrees() {
  Sim s; s.th = 5 * kDeg; s.c.reset(s.th, 0);
  BalanceCommand cmd;
  float worst = 0;
  for (int i = 0; i < 2500; i++) { s.step(cmd, 0.002f); worst = std::fmax(worst, std::fabs(s.th)); }
  TEST_ASSERT_FLOAT_WITHIN(0.5f * kDeg, 0.0f, s.th);     // upright after 5 s
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, s.v);            // and stopped
  TEST_ASSERT_TRUE(worst < 15 * kDeg);                    // never close to falling
}

void test_sim_tracks_speed_command() {
  Sim s; s.c.reset(0, 0);
  BalanceCommand cmd; cmd.speed = 0.3f;
  for (int i = 0; i < 4000; i++) s.step(cmd, 0.002f);   // 8 s
  TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.3f, s.v);
  TEST_ASSERT_TRUE(std::fabs(s.th) < 5 * kDeg);
}

void test_sim_feedforward_reduces_drift() {
  // CoM 4 degrees forward of the axle. With feedforward the robot leans back
  // right away; without it, it has to roll to find the balance point.
  float eq = -4 * kDeg;
  Sim a; a.thetaEq = eq; a.c.p.posHold = false; a.c.reset(0, eq);
  Sim b; b.thetaEq = eq; b.c.p.posHold = false; b.c.reset(0, 0);
  BalanceCommand withFF; withFF.ffPitch = eq;
  BalanceCommand noFF;
  float driftA = 0, driftB = 0;
  for (int i = 0; i < 3000; i++) {
    a.step(withFF, 0.002f); b.step(noFF, 0.002f);
    driftA = std::fmax(driftA, std::fabs(a.x)); driftB = std::fmax(driftB, std::fabs(b.x));
  }
  TEST_ASSERT_TRUE(driftA < 0.5f * driftB);
  TEST_ASSERT_FLOAT_WITHIN(0.5f * kDeg, eq, a.th);
  TEST_ASSERT_FLOAT_WITHIN(1.0f * kDeg, eq, b.th);   // speed integral finds it too, slower
}

void test_sim_with_real_estimator() {
  Sim s; s.useEstimator = true; s.th = 3 * kDeg;
  ImuSample m; m.accel = {-std::sin(s.th), 0, std::cos(s.th)};
  s.est.reset(m);
  s.c.reset(s.th, 0);
  BalanceCommand cmd;
  for (int i = 0; i < 2500; i++) s.step(cmd, 0.002f);
  TEST_ASSERT_FLOAT_WITHIN(1.0f * kDeg, 0.0f, s.th);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_sts_ping_packet);
  RUN_TEST(test_sts_sync_write_layout);
  RUN_TEST(test_sts_parser_reads_reply_and_skips_garbage);
  RUN_TEST(test_sts_parser_rejects_bad_checksum);
  RUN_TEST(test_sts_sign_magnitude);
  RUN_TEST(test_fk_reach_pose_matches_cad);
  RUN_TEST(test_ik_inverts_fk_over_workspace);
  RUN_TEST(test_ik_elbow_up_returns_cad_angles);
  RUN_TEST(test_ik_out_of_reach);
  RUN_TEST(test_com_reaching_forward_needs_lean_back);
  RUN_TEST(test_kalman_learns_gyro_bias);
  RUN_TEST(test_complementary_follows_accel);
  RUN_TEST(test_pid_antiwindup);
  RUN_TEST(test_min_jerk_endpoints);
  RUN_TEST(test_sim_recovers_from_5_degrees);
  RUN_TEST(test_sim_tracks_speed_command);
  RUN_TEST(test_sim_feedforward_reduces_drift);
  RUN_TEST(test_sim_with_real_estimator);
  return UNITY_END();
}
