#include "motors.h"
#include <FastAccelStepper.h>
#include <TMCStepper.h>
#include "config.h"
#include "zav_math.h"

Motors g_motors;

namespace {
FastAccelStepperEngine s_engine;
FastAccelStepper* s_st[2] = {nullptr, nullptr};
TMC2209Stepper s_drvL(&Serial1, TMC_R_SENSE, TMC_ADDR_L);
TMC2209Stepper s_drvR(&Serial1, TMC_R_SENSE, TMC_ADDR_R);
TMC2209Stepper* s_drv[2] = {&s_drvL, &s_drvR};
bool s_uartStarted = false;
}  // namespace

bool Motors::begin() {
  // EN first: motors must be off before anything else happens.
  digitalWrite(PIN_MOTOR_EN, LOW);
  pinMode(PIN_MOTOR_EN, OUTPUT);
  s_engine.init();
  s_st[0] = s_engine.stepperConnectToPin(PIN_STEP_L);
  s_st[1] = s_engine.stepperConnectToPin(PIN_STEP_R);
  if (!s_st[0] || !s_st[1]) return false;
  // dirHighCountsUp: false flips the direction for that side.
  s_st[0]->setDirectionPin(PIN_DIR_L, !MOTOR_L_INVERT);
  s_st[1]->setDirectionPin(PIN_DIR_R, !MOTOR_R_INVERT);
  for (auto* s : s_st) {
    s->setAutoEnable(false);
    s->setSpeedInHz(1000);
    s->setAcceleration(10000);
  }
  return true;
}

bool Motors::configureDrivers(float rmsMa) {
  if (!s_uartStarted) {
    Serial1.begin(TMC_BAUD, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
    s_uartStarted = true;
    delay(5);
  }
  bool all = true;
  for (int i = 0; i < 2; i++) {
    TMC2209Stepper& d = *s_drv[i];
    DriverHealth& h = h_[i];
    d.begin();                       // pdn_disable + mstep_reg_select
    d.toff(4);
    d.blank_time(24);
    d.I_scale_analog(false);         // current from UART, not the Vref pot
    d.internal_Rsense(false);
    d.rms_current((uint16_t)rmsMa, 0.5f);   // hold current = 50% when standing still
    d.microsteps(MOTOR_MICROSTEPS);
    d.intpol(true);                  // 256 microstep interpolation: quieter
    d.en_spreadCycle(true);          // SpreadCycle: full torque at speed (balancing needs it)
    d.pwm_autoscale(true);
    d.TPOWERDOWN(20);
    // Read back to prove the link works and both drivers really use 1/16.
    uint8_t ver = d.version();
    uint16_t ms = d.microsteps();
    bool spread = d.en_spreadCycle();
    h.version = ver;
    h.commOk = (ver == 0x21);
    h.configured = h.commOk && ms == MOTOR_MICROSTEPS && spread;
    Serial.printf("[tmc] %s: version 0x%02X, microsteps %u, spreadCycle %d -> %s\n",
                  i == 0 ? "left" : "right", ver, ms, spread ? 1 : 0,
                  h.configured ? "OK" : "FAILED");
    all &= h.configured;
  }
  return all;
}

void Motors::pollHealth() {
  if (!s_uartStarted) return;
  for (int i = 0; i < 2; i++) {
    DriverHealth& h = h_[i];
    uint8_t ver = s_drv[i]->version();
    h.commOk = (ver == 0x21);
    if (!h.commOk) { h.configured = false; continue; }   // driver lost power or link
    uint32_t st = s_drv[i]->DRV_STATUS();
    h.rawStatus = st;
    h.preWarn  = st & (1u << 0);                 // otpw
    h.overTemp = st & (1u << 1);                 // ot
    h.shorted  = st & ((1u << 2) | (1u << 3) | (1u << 4) | (1u << 5));  // s2ga s2gb s2vsa s2vsb
  }
}

void Motors::enable(bool on) {
  if (!on) stopNow();
  enabled_ = on;
  digitalWrite(PIN_MOTOR_EN, on ? HIGH : LOW);
}

void Motors::stopNow() {
  for (auto* s : s_st)
    if (s) { s->forceStopAndNewPosition(0); }
}

void Motors::setOne(int i, float speed, float accelSteps, float stepsPerMetre) {
  FastAccelStepper* s = s_st[i];
  if (!s) return;
  float hz = fabsf(speed) * stepsPerMetre;
  if (hz < 1.0f) {               // slower than 1 step/s: just stop
    if (s->isRunning()) s->stopMove();
    return;
  }
  s->setSpeedInMilliHz((uint32_t)(hz * 1000.0f));
  s->setAcceleration((int32_t)accelSteps);
  if (speed > 0) s->runForward(); else s->runBackward();
}

void Motors::setSpeeds(float left, float right, float maxAccel, float wheelRadius) {
  if (!enabled_) return;
  float stepsPerMetre = (MOTOR_FULL_STEPS * MOTOR_MICROSTEPS) / (zav::kTwoPi * wheelRadius);
  // The controller already limits acceleration; let the stepper follow a bit
  // faster than that so it never lags the command.
  float accelSteps = 1.5f * maxAccel * stepsPerMetre;
  setOne(0, left, accelSteps, stepsPerMetre);
  setOne(1, right, accelSteps, stepsPerMetre);
}
