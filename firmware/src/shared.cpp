#include "shared.h"

Shared<DriveCommand> g_drive;
Shared<ArmFeedforward> g_armFF;
Shared<Telemetry> g_telemetry;
Shared<PowerStatus> g_power;
volatile uint32_t g_balanceHeartbeat = 0;
volatile bool g_otaActive = false;

static portMUX_TYPE s_reqMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_requests = 0;

void postRequest(uint32_t r) {
  portENTER_CRITICAL(&s_reqMux); s_requests |= r; portEXIT_CRITICAL(&s_reqMux);
}
uint32_t takeRequests() {
  portENTER_CRITICAL(&s_reqMux); uint32_t r = s_requests; s_requests = 0; portEXIT_CRITICAL(&s_reqMux);
  return r;
}

const char* stateName(RobotState s) {
  switch (s) {
    case RobotState::Boot: return "BOOT";
    case RobotState::Calibrating: return "CALIBRATING";
    case RobotState::Idle: return "IDLE";
    case RobotState::Arming: return "ARMING";
    case RobotState::Balancing: return "BALANCING";
    case RobotState::Fallen: return "FALLEN";
    case RobotState::Fault: return "FAULT";
  }
  return "?";
}

String faultString(uint32_t f) {
  static const struct { uint32_t bit; const char* name; } names[] = {
    {F_KILL, "KILL"}, {F_BATT_CRIT, "BATT_CRIT"}, {F_IMU, "IMU"}, {F_DRIVER, "DRIVER"},
    {F_LOOP, "LOOP"}, {F_NO_BATT, "NO_BATT"}, {F_OTA, "OTA"},
    {W_BATT_LOW, "batt_low"}, {W_ARM, "arm"}, {W_LINK, "link"}, {W_ROLL, "roll"},
    {W_DRIVER_TEMP, "driver_hot"}, {W_BATT_CRIT, "batt_crit_grace"},
  };
  String s;
  for (auto& n : names)
    if (f & n.bit) { if (s.length()) s += ' '; s += n.name; }
  return s.length() ? s : String("none");
}
