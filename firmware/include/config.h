#pragma once
// ZAV config: every pin and fixed hardware number lives here.
// Tunable numbers (PID gains, limits...) live in src/params.cpp and can be
// changed live from the web page or the serial console, then saved to flash.
//
// Pins match the carrier PCB v1 (docs/WIRING.md, pcb/scripts/zav_design.py).
// Board: ESP32 DevKit V1 (WROOM-32, 30 pin).
#include <stdint.h>

#define ZAV_FW_VERSION "1.0.0"

// ---------------- Loop rates ----------------
constexpr int BALANCE_HZ   = 500;   // core 1, driven by the IMU data-ready interrupt
constexpr int ARM_HZ       = 50;    // core 0
constexpr int SAFETY_HZ    = 50;    // core 0
constexpr int TELEMETRY_HZ = 20;    // web page updates
constexpr int SERIAL_LOG_HZ = 50;   // CSV stream for the laptop plotter (fits 115200 baud)

// ---------------- Status LEDs ----------------
constexpr int PIN_LED       = 2;    // onboard blue LED
constexpr int PIN_LED_BOARD = 23;   // carrier board LED D2

// ---------------- Wheel steppers (TMC2209, STEP/DIR + shared UART) ----------------
constexpr int PIN_STEP_L = 26, PIN_DIR_L = 27;
constexpr int PIN_STEP_R = 25, PIN_DIR_R = 33;
constexpr int PIN_MOTOR_EN = 13;   // HIGH = motors allowed (also needs kill switch closed)
constexpr int PIN_KILL     = 35;   // reads HIGH when kill switch pressed/unplugged
constexpr int PIN_TMC_TX = 18, PIN_TMC_RX = 19;  // UART1
constexpr uint8_t TMC_ADDR_L = 0, TMC_ADDR_R = 1;  // set by MS1/MS2 straps on the PCB
constexpr float TMC_R_SENSE = 0.11f;   // ohm, BIGTREETECH TMC2209 V1.3
constexpr uint32_t TMC_BAUD = 115200;

constexpr int   MOTOR_FULL_STEPS = 200;   // 1.8 deg NEMA17 (17HS4401S)
constexpr int   MOTOR_MICROSTEPS = 16;    // set over UART. If UART fails the MS straps
                                          // give 1/8 (left) vs 1/32 (right): motors stay OFF.
constexpr bool  MOTOR_L_INVERT = false;   // flip if the left wheel spins backwards
constexpr bool  MOTOR_R_INVERT = true;    // right motor is mirrored

// ---------------- Servo bus (ST3215, 1 Mbps half duplex) ----------------
constexpr int PIN_SERVO_RX = 16, PIN_SERVO_TX = 17, PIN_SERVO_DIR = 4;  // UART2, DIR = RTS
constexpr uint32_t SERVO_BAUD = 1000000;
constexpr bool SERVO_BUS_ECHO = false;   // U4 blocks our own echo; set true if you see it
constexpr int SERVO_COUNT = 7;            // J1..J6 + gripper
constexpr uint8_t SERVO_IDS[SERVO_COUNT] = {1, 2, 3, 4, 5, 6, 7};
constexpr int GRIPPER_INDEX = 6;
constexpr int SERVO_TICKS_PER_REV = 4096;

// ---------------- IMU (MPU6050 / GY-521 on I2C) ----------------
constexpr int PIN_SDA = 21, PIN_SCL = 22, PIN_IMU_INT = 14;
constexpr uint8_t IMU_ADDR = 0x68;       // AD0 tied to GND on the PCB
constexpr uint32_t I2C_HZ = 400000;
// How the IMU is mounted. Robot frame: +X forward, +Y left, +Z up.
// Each entry picks the IMU axis (1 = X, 2 = Y, 3 = Z) for that robot axis;
// a minus sign flips it. Check with the serial command `imu`: tilt the robot
// forward and `pitch` must go positive; robot upright means az ~ +1 g.
constexpr int IMU_AXIS_MAP[3] = {+1, +2, +3};

// ---------------- Battery (3S LiPo) ----------------
constexpr int   PIN_VBAT     = 34;
constexpr float VBAT_DIVIDER = (100.0f + 22.0f) / 22.0f;   // 100k / 22k
constexpr float VBAT_PRESENT = 6.0f;    // below this we assume USB power only
constexpr float VBAT_WARN    = 10.8f;   // 3.6 V/cell
constexpr float VBAT_CRIT    = 10.5f;   // 3.5 V/cell: stop driving, park, then cut
constexpr float VBAT_ABS_MIN = 9.9f;    // 3.3 V/cell: cut immediately
constexpr float VBAT_CRIT_GRACE_S = 15.0f;

// ---------------- Buttons (external 10k pull-ups, pressed = LOW) ----------------
constexpr int PIN_BTN1 = 36, PIN_BTN2 = 39;

// ---------------- WiFi ----------------
// The robot makes its own WiFi network. Join it with your phone and open
// http://192.168.4.1 (or http://zav.local). Change the password before a demo!
#define ZAV_AP_SSID "ZAV-robot"
#define ZAV_AP_PASS "zerozero"         // 8+ characters
#define ZAV_HOSTNAME "zav"
// Optional: also join your home WiFi (leave SSID empty to skip).
#define ZAV_STA_SSID ""
#define ZAV_STA_PASS ""
constexpr uint32_t JOYSTICK_TIMEOUT_MS = 400;   // link lost -> stop driving

// ---------------- Task setup ----------------
constexpr int CORE_CONTROL = 1;   // balance loop only
constexpr int CORE_IO      = 0;   // WiFi, arm, safety, console
