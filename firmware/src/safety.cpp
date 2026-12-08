#include "safety.h"
#include <Arduino.h>
#include "arm.h"
#include "config.h"
#include "filters.h"
#include "motors.h"
#include "params.h"
#include "shared.h"

namespace {

struct Button {
  explicit Button(int p) : pin(p) {}
  int pin;
  bool down = false;
  uint32_t since = 0;
  bool longFired = false;
  // Returns 1 on short press (on release), 2 once when held past longMs.
  int update(uint32_t now, uint32_t longMs) {
    bool pressed = digitalRead(pin) == LOW;
    int ev = 0;
    if (pressed && !down) { down = true; since = now; longFired = false; }
    else if (pressed && down && !longFired && now - since > longMs) { longFired = true; ev = 2; }
    else if (!pressed && down) {
      if (!longFired && now - since > 30) ev = 1;   // 30 ms debounce
      down = false;
    }
    return ev;
  }
};

Button s_btn1(PIN_BTN1), s_btn2(PIN_BTN2);
zav::LowPass1 s_vLp(0.5f);

void ledPattern(RobotState st, uint32_t faults, uint32_t now) {
  bool on;
  switch (st) {
    case RobotState::Balancing: on = true; break;
    case RobotState::Arming: on = (now / 100) % 2; break;
    case RobotState::Fallen: { uint32_t p = now % 1000; on = p < 100 || (p > 200 && p < 300); break; }
    case RobotState::Fault: on = (now / 50) % 2; break;
    case RobotState::Calibrating: on = (now / 250) % 2; break;
    default: on = (now / 500) % 2; break;   // idle: slow blink
  }
  if (st == RobotState::Balancing && (faults & W_BATT_LOW)) on = (now / 1000) % 4 != 0;   // blip = low batt
  digitalWrite(PIN_LED_BOARD, on);
  digitalWrite(PIN_LED, (now / 1000) % 2 == 0 && (now % 1000) < 60);   // heartbeat
}

void safetyTask(void*) {
  const TickType_t period = pdMS_TO_TICKS(1000 / SAFETY_HZ);
  TickType_t last = xTaskGetTickCount();
  const float dt = 1.0f / SAFETY_HZ;
  float lowT = 0, critT = 0, absT = 0, graceT = 0;
  bool battCritLatched = false, battLow = false;
  int killClear = 0;
  bool kill = true;
  uint32_t lastHeartbeat = 0, hbStale = 0;
  uint32_t lastCfgTry = 0, lastPoll = 0;
  bool driverFault = false, driverWarn = false;

  for (;;) {
    vTaskDelayUntil(&last, period);
    uint32_t now = millis();

    // ---- Battery ----
    float v = analogReadMilliVolts(PIN_VBAT) * 0.001f * VBAT_DIVIDER * P.vbatScale;
    float vf = s_vLp.update(v, dt);
    bool present = vf > VBAT_PRESENT;
    if (present) {
      lowT = (vf < VBAT_WARN) ? lowT + dt : 0;
      if (lowT > 2.0f) battLow = true;
      if (vf > VBAT_WARN + 0.2f) battLow = false;          // hysteresis
      critT = (vf < VBAT_CRIT) ? critT + dt : 0;
      absT = (vf < VBAT_ABS_MIN) ? absT + dt : 0;
      if (critT > 3.0f) graceT += dt;
      else if (vf > VBAT_CRIT + 0.3f) graceT = 0;
      if (graceT > VBAT_CRIT_GRACE_S || absT > 1.0f) battCritLatched = true;
      if (vf > 11.0f) battCritLatched = false;             // charged pack plugged in
    } else {
      lowT = critT = absT = graceT = 0; battLow = false;
    }

    // ---- Kill switch: assert instantly, release after 100 ms of "closed" ----
    if (digitalRead(PIN_KILL) == HIGH) { kill = true; killClear = 0; }
    else if (kill && ++killClear >= 5) kill = false;

    // ---- Motor drivers (UART) ----
    RobotState st = g_telemetry.read().state;
    bool motorsIdle = !g_motors.enabled();
    if (present && !g_motors.driversReady() && motorsIdle && now - lastCfgTry > 2000) {
      lastCfgTry = now;
      delay(100);   // let VM settle after the battery appears
      g_motors.configureDrivers(P.motorMa);
    }
    if (!present && g_motors.driversReady()) g_motors.invalidateConfig();
    if (present && now - lastPoll > 500) {
      lastPoll = now;
      g_motors.pollHealth();
      const DriverHealth& a = g_motors.health(0);
      const DriverHealth& b = g_motors.health(1);
      driverFault = a.overTemp || b.overTemp || a.shorted || b.shorted;
      driverWarn = a.preWarn || b.preWarn;
    }
    // Current change from the web page: re-send config when idle.
    static float lastMa = 0;
    if (present && motorsIdle && g_motors.driversReady() && lastMa != P.motorMa) {
      lastMa = P.motorMa;
      g_motors.configureDrivers(P.motorMa);
    }

    // ---- Balance loop watchdog (belt and braces: cut EN directly) ----
    bool loopDead = false;
    uint32_t hb = g_balanceHeartbeat;
    if (hb == lastHeartbeat) { if (++hbStale > 3) loopDead = true; } else hbStale = 0;
    lastHeartbeat = hb;
    if (loopDead) digitalWrite(PIN_MOTOR_EN, LOW);

    // ---- Fault word owned by this task ----
    uint32_t f = 0;
    if (kill) f |= F_KILL;
    if (!present) f |= F_NO_BATT;
    if (battCritLatched) f |= F_BATT_CRIT;
    else if (graceT > 0) f |= W_BATT_CRIT;
    if (battLow) f |= W_BATT_LOW;
    if (present && (!g_motors.driversReady() || driverFault)) f |= F_DRIVER;
    if (driverWarn) f |= W_DRIVER_TEMP;
    if (loopDead) f |= F_LOOP;
    if (g_otaActive) f |= F_OTA;
    if (arm::status().unhealthy) f |= W_ARM;

    PowerStatus ps;
    ps.vbat = vf; ps.present = present; ps.kill = kill; ps.faults = f;
    g_power.write(ps);

    // ---- Buttons ----
    int e1 = s_btn1.update(now, 1500);
    if (e1 == 1) {
      if (st == RobotState::Balancing || st == RobotState::Arming) postRequest(REQ_BALANCE_OFF);
      else postRequest(REQ_BALANCE_ON);
    } else if (e1 == 2) {
      postRequest(REQ_CLEAR);
    }
    int e2 = s_btn2.update(now, 1500);
    if (e2 == 1) { ArmCmd c{ArmCmdType::Pose, {(float)POSE_HOME}}; arm::post(c); }
    else if (e2 == 2) postRequest(REQ_CAL_GYRO);

    ledPattern(st, f | g_telemetry.read().faults, now);
  }
}

}  // namespace

namespace safety {
void begin() {
  pinMode(PIN_KILL, INPUT);       // external pull-up network on the PCB
  pinMode(PIN_BTN1, INPUT);       // GPIO36/39: input only, external 10k pull-ups
  pinMode(PIN_BTN2, INPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_LED_BOARD, OUTPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
  // Prime the filter so we don't start at 0 V.
  s_vLp.reset(analogReadMilliVolts(PIN_VBAT) * 0.001f * VBAT_DIVIDER * P.vbatScale);
}
void startTask() {
  xTaskCreatePinnedToCore(safetyTask, "safety", 4096, nullptr, 6, nullptr, CORE_IO);
}
}  // namespace safety
