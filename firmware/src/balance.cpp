#include "balance.h"
#include <Arduino.h>
#include <esp_task_wdt.h>
#include "attitude.h"
#include "balance_controller.h"
#include "config.h"
#include "imu.h"
#include "motors.h"
#include "params.h"
#include "shared.h"

using namespace zav;

namespace {

AttitudeEstimator s_att;
BalanceController s_ctl;
RobotState s_state = RobotState::Boot;

void loadParams() {
  BalanceParams& b = s_ctl.p;
  b.angKp = P.angKp; b.angKi = P.angKi; b.angKd = P.angKd;
  b.spdKp = P.spdKp; b.spdKi = P.spdKi; b.posKp = P.posKp; b.posHold = P.posHold > 0.5f;
  b.yawKp = P.yawKp; b.yawKi = P.yawKi;
  b.maxLean = P.maxLeanDeg * kDeg; b.maxAccel = P.maxAccel; b.maxSpeed = P.maxSpeed;
  b.maxYawRate = P.maxYawRate; b.cmdAccel = P.cmdAccel; b.leanRate = P.leanRate;
  b.wheelRadius = P.wheelRadius; b.trackWidth = P.trackWidth;
  b.outerDivider = BALANCE_HZ / 100;

  AttitudeConfig& a = s_att.cfg;
  a.mode = (int)P.filterMode;
  a.cfAlpha = P.cfAlpha;
  a.accelGate = P.accelGate;
  a.imuHeight = P.imuHeight;
  a.compensateAccel = P.accelComp > 0.5f;
  a.pitchOffset = P.levelDeg * kDeg;
}

bool calibrate() {
  // Robot must be still (lying down or held). ~2 s at 500 Hz.
  for (int attempt = 0; attempt < 10; attempt++) {
    g_balanceHeartbeat = g_balanceHeartbeat + 1;
    if (g_imu.calibrateGyro(BALANCE_HZ * 2, 0.6f)) {
      Serial.printf("[imu] gyro bias %.3f %.3f %.3f deg/s\n", g_imu.gyroBias()[0] * kRad,
                    g_imu.gyroBias()[1] * kRad, g_imu.gyroBias()[2] * kRad);
      return true;
    }
    Serial.println("[imu] robot moved during gyro calibration, retrying...");
    esp_task_wdt_reset();
  }
  Serial.println("[imu] could not get a still calibration; using the last bias");
  return false;
}

void setState(RobotState s) {
  if (s == s_state) return;
  Serial.printf("[state] %s -> %s\n", stateName(s_state), stateName(s));
  s_state = s;
}

void balanceTask(void*) {
  esp_task_wdt_add(nullptr);
  uint32_t ownFaults = 0;

  // IMU init here so its interrupt is serviced on this core.
  setState(RobotState::Calibrating);
  while (!g_imu.begin()) {
    ownFaults |= F_IMU;
    Telemetry t; t.state = s_state; t.faults = ownFaults; t.ms = millis();
    g_telemetry.write(t);
    Serial.println("[imu] MPU6050 not found on I2C (0x68). Retrying...");
    for (int i = 0; i < 10; i++) { g_balanceHeartbeat = g_balanceHeartbeat + 1; esp_task_wdt_reset(); delay(100); }
  }
  ownFaults &= ~F_IMU;
  Serial.printf("[imu] WHO_AM_I 0x%02X\n", g_imu.whoAmI());
  calibrate();
  loadParams();
  uint32_t paramVer = params::version();

  ImuSample s;
  while (!g_imu.read(s)) delay(2);
  s_att.reset(s);
  setState(RobotState::Idle);

  uint32_t lastUs = micros();
  uint32_t imuFailRun = 0, fallTicks = 0;
  float uprightT = 0, armingT = 0;
  float lastAccel = 0;
  uint32_t hzWindowStart = millis(), hzCount = 0;
  float loopHz = 0, loopUsMax = 0, windowUsMax = 0;
  uint32_t misses = 0, overruns = 0;

  for (;;) {
    if (!g_imu.waitForData(4)) misses++;   // falls back to polling if INT is missing
    uint32_t t0 = micros();
    float dt = (t0 - lastUs) * 1e-6f;
    lastUs = t0;
    g_balanceHeartbeat = g_balanceHeartbeat + 1;
    esp_task_wdt_reset();

    if (params::version() != paramVer) { paramVer = params::version(); loadParams(); }

    // ---- Sense ----
    bool ok = g_imu.read(s);
    if (ok) { imuFailRun = 0; ownFaults &= ~F_IMU; }
    else if (++imuFailRun >= 5) ownFaults |= F_IMU;   // 10 ms without data
    const AttitudeState& att = ok ? s_att.update(s, dt, lastAccel) : s_att.state();

    // ---- Inputs from other tasks ----
    PowerStatus pw = g_power.read();
    ArmFeedforward ff = g_armFF.read();
    DriveCommand dc = g_drive.read();
    uint32_t req = takeRequests();
    uint32_t faults = ownFaults | pw.faults;
    uint32_t nowMs = millis();

    bool linkLost = dc.stampMs != 0 && nowMs - dc.stampMs > JOYSTICK_TIMEOUT_MS;
    if (linkLost) faults |= W_LINK;
    float stickSpeed = linkLost ? 0 : clamp(dc.speed, -1.0f, 1.0f);
    float stickTurn = linkLost ? 0 : clamp(dc.turn, -1.0f, 1.0f);
    if (faults & (W_BATT_CRIT | F_BATT_CRIT)) { stickSpeed = 0; stickTurn = 0; }   // park
    if (fabsf(ff.comY) > 0.006f) faults |= W_ROLL;

    bool blocking = (faults & BLOCKING_FAULTS) != 0;
    float upErr = fabsf(att.pitch - ff.ffPitch);
    bool upright = upErr < P.armDeg * kDeg;
    bool tooFar = fabsf(att.pitch) > P.fallDeg * kDeg;

    // ---- Calibration requests (never while balancing) ----
    bool still = s_state != RobotState::Balancing && s_state != RobotState::Arming;
    if ((req & REQ_CAL_GYRO) && still) {
      g_motors.enable(false);
      setState(RobotState::Calibrating);
      calibrate();
      g_imu.read(s); s_att.reset(s);
      setState(RobotState::Idle);
      lastUs = micros();
      continue;
    }
    if ((req & REQ_CAL_LEVEL) && still) {
      // Robot held at its true upright (chassis vertical): store the IMU's
      // mounting offset so this reads 0.
      P.levelDeg = clamp(P.levelDeg + att.pitch * kRad, -15.0f, 15.0f);
      params::bump();
      loadParams();
      g_imu.read(s); s_att.reset(s);
      Serial.printf("[imu] level offset %.2f deg (type `save` to keep)\n", P.levelDeg);
    }

    // ---- State machine ----
    if (blocking) {
      if (s_state != RobotState::Fault) { g_motors.enable(false); setState(RobotState::Fault); }
    } else {
      switch (s_state) {
        case RobotState::Fault:
          setState(RobotState::Idle);
          break;
        case RobotState::Idle:
        case RobotState::Fallen:
          if (req & REQ_CLEAR) setState(RobotState::Idle);
          if (req & REQ_BALANCE_ON) {
            g_motors.enable(true);   // wheels hold while you stand it up
            armingT = 0; uprightT = 0;
            setState(RobotState::Arming);
          } else if (s_state == RobotState::Fallen && P.autoRestart > 0.5f) {
            uprightT = upright ? uprightT + dt : 0;
            if (uprightT > 1.0f) {
              g_motors.enable(true);
              s_ctl.reset(att.pitch, ff.ffPitch);
              setState(RobotState::Balancing);
            }
          }
          break;
        case RobotState::Arming:
          armingT += dt;
          uprightT = upright ? uprightT + dt : 0;
          if (req & REQ_BALANCE_OFF) { g_motors.enable(false); setState(RobotState::Idle); }
          else if (uprightT > 0.3f) {
            s_ctl.reset(att.pitch, ff.ffPitch);
            setState(RobotState::Balancing);
          } else if (armingT > 15.0f) {
            g_motors.enable(false); setState(RobotState::Idle);
          }
          break;
        case RobotState::Balancing:
          if (req & REQ_BALANCE_OFF) { g_motors.enable(false); setState(RobotState::Idle); break; }
          fallTicks = tooFar ? fallTicks + 1 : 0;
          if (fallTicks >= 3) { g_motors.enable(false); setState(RobotState::Fallen); break; }
          break;
        default:
          break;
      }
    }

    // ---- Control ----
    BalanceOutput out;
    if (s_state == RobotState::Balancing && !blocking) {
      BalanceCommand cmd;
      cmd.speed = stickSpeed * P.joySpeed;
      cmd.yawRate = stickTurn * P.joyYaw;
      cmd.ffPitch = ff.ffPitch;
      out = s_ctl.update(att, cmd, dt);
      g_motors.setSpeeds(out.leftSpeed, out.rightSpeed, P.maxAccel, P.wheelRadius);
      lastAccel = out.forwardAccel;
    } else {
      lastAccel = 0;
      if (s_state == RobotState::Arming && g_motors.enabled()) g_motors.setSpeeds(0, 0, P.maxAccel, P.wheelRadius);
    }

    // ---- Timing ----
    uint32_t execUs = micros() - t0;
    if (execUs > 1000000 / BALANCE_HZ) overruns++;
    if (execUs > windowUsMax) windowUsMax = execUs;
    hzCount++;
    if (nowMs - hzWindowStart >= 1000) {
      loopHz = hzCount * 1000.0f / (nowMs - hzWindowStart);
      loopUsMax = windowUsMax;
      hzCount = 0; windowUsMax = 0; hzWindowStart = nowMs;
    }

    // ---- Telemetry ----
    Telemetry t;
    t.ms = nowMs; t.state = s_state; t.faults = faults;
    t.pitch = att.pitch; t.pitchRate = att.pitchRate; t.accelPitch = att.accelPitch;
    t.roll = att.roll; t.yawRate = att.yawRate;
    t.ffPitch = ff.ffPitch;
    t.leanTarget = (s_state == RobotState::Balancing) ? out.leanTarget : ff.ffPitch;
    t.leanSpeed = out.leanFromSpeed;
    t.groundSpeed = out.groundSpeed; t.speedRef = out.speedRef; t.position = out.position;
    t.wheelL = out.leftSpeed; t.wheelR = out.rightSpeed; t.accel = out.forwardAccel;
    t.gyroBias = att.gyroBias; t.accelTrust = att.accelTrust;
    t.loopHz = loopHz; t.loopUsMax = loopUsMax;
    t.imuMisses = misses; t.imuErrors = g_imu.errors(); t.overruns = overruns;
    t.saturated = out.saturated;
    g_telemetry.write(t);
  }
}

}  // namespace

namespace balance {
void startTask() {
  xTaskCreatePinnedToCore(balanceTask, "balance", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, CORE_CONTROL);
}
}
