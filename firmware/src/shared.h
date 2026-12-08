#pragma once
// Data shared between tasks on the two cores.
// Small structs are copied in/out under a spinlock (a few microseconds),
// so no task ever sees half-updated numbers.
#include <Arduino.h>
#include <freertos/FreeRTOS.h>

template <typename T>
class Shared {
 public:
  void write(const T& v) { portENTER_CRITICAL(&mux_); val_ = v; portEXIT_CRITICAL(&mux_); }
  T read() const { T v; portENTER_CRITICAL(&mux_); v = val_; portEXIT_CRITICAL(&mux_); return v; }
  template <typename F> void modify(F f) { portENTER_CRITICAL(&mux_); f(val_); portEXIT_CRITICAL(&mux_); }
 private:
  T val_{};
  mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

enum class RobotState : uint8_t { Boot = 0, Calibrating, Idle, Arming, Balancing, Fallen, Fault };
const char* stateName(RobotState s);

// Fault bits. "Blocking" faults keep the wheel motors off.
enum Fault : uint32_t {
  F_KILL        = 1u << 0,   // kill switch pressed or unplugged
  F_BATT_CRIT   = 1u << 1,   // battery under 10.5 V for a while (after grace) or under 9.9 V
  F_IMU         = 1u << 2,   // IMU not answering / bad data
  F_DRIVER      = 1u << 3,   // TMC2209 not configured, over-temp or short
  F_LOOP        = 1u << 4,   // balance loop stalled
  F_NO_BATT     = 1u << 5,   // running from USB only
  F_OTA         = 1u << 6,   // firmware update in progress
  // Not blocking (warnings):
  W_BATT_LOW    = 1u << 16,
  W_ARM         = 1u << 17,  // a servo is missing, hot or overloaded
  W_LINK        = 1u << 18,  // phone joystick link lost
  W_ROLL        = 1u << 19,  // robot leaning sideways (CoM off centre)
  W_DRIVER_TEMP = 1u << 20,  // TMC2209 pre-warning temperature
  W_BATT_CRIT   = 1u << 21,  // critical battery: grace period running
};
constexpr uint32_t BLOCKING_FAULTS = 0xFFFF;
String faultString(uint32_t f);

// Commands from the phone / console to the balance loop.
struct DriveCommand {
  float speed = 0;      // -1..1 stick
  float turn = 0;       // -1..1 stick, + = left
  uint32_t stampMs = 0; // when it arrived (link watchdog)
};

// One-shot requests (set by anyone, consumed by the balance task).
enum Request : uint32_t {
  REQ_BALANCE_ON  = 1u << 0,
  REQ_BALANCE_OFF = 1u << 1,
  REQ_CLEAR       = 1u << 2,
  REQ_CAL_GYRO    = 1u << 3,
  REQ_CAL_LEVEL   = 1u << 4,
};

// Output of the arm task for the balance task.
struct ArmFeedforward {
  float ffPitch = 0;     // rad, lean needed (already scaled by ffGain, 0 if disabled)
  float rawPitch = 0;    // rad, model value even when disabled (for plots)
  float comX = 0, comY = 0, comZ = 0;  // m, whole robot CoM vs axle
  bool moving = false;
};

// Snapshot written by the balance task every tick.
struct Telemetry {
  uint32_t ms = 0;
  RobotState state = RobotState::Boot;
  uint32_t faults = 0;
  float pitch = 0, pitchRate = 0, accelPitch = 0, roll = 0, yawRate = 0;
  float leanTarget = 0, leanSpeed = 0, ffPitch = 0;
  float groundSpeed = 0, speedRef = 0, position = 0;
  float wheelL = 0, wheelR = 0, accel = 0;
  float gyroBias = 0, accelTrust = 1;
  float loopHz = 0, loopUsMax = 0;
  uint32_t imuMisses = 0, imuErrors = 0, overruns = 0;
  bool saturated = false;
};

// Written by the safety task.
struct PowerStatus {
  float vbat = 0;         // filtered, volts
  bool present = false;
  bool kill = true;       // true = kill switch open (motors cannot run)
  uint32_t faults = 0;    // battery / kill / driver bits owned by the safety task
};

extern Shared<DriveCommand> g_drive;
extern Shared<ArmFeedforward> g_armFF;
extern Shared<Telemetry> g_telemetry;
extern Shared<PowerStatus> g_power;

// Requests are a lock-free bitmask.
void postRequest(uint32_t r);
uint32_t takeRequests();

// Balance task heartbeat (for the safety watchdog).
extern volatile uint32_t g_balanceHeartbeat;
extern volatile bool g_otaActive;   // firmware update running: motors stay off
