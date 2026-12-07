#pragma once
// ZAV config: every pin and tuning number lives here.
// Pins match the carrier PCB v1 (docs/WIRING.md, pcb/scripts/zav_design.py).

// Loop rates
constexpr int BALANCE_HZ = 500;  // core 1
constexpr int ARM_HZ     = 50;   // core 0

// Safety
constexpr float FALL_ANGLE_DEG   = 40.0f;  // cut motors past this
constexpr float BATTERY_MIN_V    = 10.5f;  // 3S low-voltage cutoff

// Complementary filter
constexpr float CF_ALPHA = 0.98f;

// Status LEDs: GPIO2 = onboard blue LED, GPIO23 = board LED D2
constexpr int PIN_LED       = 2;
constexpr int PIN_LED_BOARD = 23;

// Wheel steppers (TMC2209, STEP/DIR + shared UART)
constexpr int PIN_STEP_L = 26, PIN_DIR_L = 27;
constexpr int PIN_STEP_R = 25, PIN_DIR_R = 33;
constexpr int PIN_MOTOR_EN = 13;   // HIGH = motors allowed (also needs kill switch closed)
constexpr int PIN_KILL     = 35;   // reads HIGH when kill switch pressed/unplugged
constexpr int PIN_TMC_TX = 18, PIN_TMC_RX = 19;  // UART1, driver addr: left 0, right 1

// Servo bus (STS3215, 1 Mbps half duplex, RTS drives direction)
constexpr int PIN_SERVO_RX = 16, PIN_SERVO_TX = 17, PIN_SERVO_DIR = 4;  // UART2
constexpr int SERVO_COUNT = 7;  // J1..J6 + gripper, IDs 1..7

// IMU (MPU6050 on I2C)
constexpr int PIN_SDA = 21, PIN_SCL = 22, PIN_IMU_INT = 14;

// Battery sense: 100k / 22k divider
constexpr int   PIN_VBAT     = 34;
constexpr float VBAT_DIVIDER = (100.0f + 22.0f) / 22.0f;

// Buttons (external 10k pull-ups, pressed = LOW)
constexpr int PIN_BTN1 = 36, PIN_BTN2 = 39;
