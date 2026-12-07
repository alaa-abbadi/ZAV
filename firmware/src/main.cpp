// ZAV firmware: two-wheeled self-balancing robot with a 6-joint arm.
//
//  core 1 ── balance task 500 Hz ── IMU ► tilt filter ► state machine ► PID ► steppers
//  core 0 ── arm task 50 Hz ────────── trajectories, IK, gripper, CoM feedforward
//         ── safety task 50 Hz ─────── battery, kill switch, drivers, watchdog, buttons, LEDs
//         ── comms task ────────────── WiFi page + WebSocket, serial console, OTA
//
// UNTESTED ON HARDWARE. Read docs/FIRMWARE.md before the first power-up.
#include <Arduino.h>
#include "arm.h"
#include "balance.h"
#include "config.h"
#include "motors.h"
#include "params.h"
#include "safety.h"
#include "shared.h"
#include "web.h"

void setup() {
  // Motors off before anything else can happen.
  digitalWrite(PIN_MOTOR_EN, LOW);
  pinMode(PIN_MOTOR_EN, OUTPUT);

  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("ZAV online. Zero angle, zero excuses.");
  Serial.println("firmware " ZAV_FW_VERSION ", type `help` for commands");

  bool loaded = params::load();
  Serial.println(loaded ? "[params] loaded from flash" : "[params] using defaults");

  safety::begin();
  if (!g_motors.begin()) Serial.println("[motors] stepper engine init FAILED");
  arm::begin();
  web::begin();

  safety::startTask();
  balance::startTask();
  arm::startTask();
  web::startTask();
}

void loop() {
  // Everything runs in its own FreeRTOS task; free this one.
  vTaskDelete(nullptr);
}
