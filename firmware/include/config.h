#pragma once
// ZAV config: every pin and tuning number lives here.
// TODO: fill in real pins once wiring is decided.

// Loop rates
constexpr int BALANCE_HZ = 500;  // core 1
constexpr int ARM_HZ     = 50;   // core 0

// Safety
constexpr float FALL_ANGLE_DEG   = 40.0f;  // cut motors past this
constexpr float BATTERY_MIN_V    = 10.5f;  // 3S low-voltage cutoff

// Complementary filter
constexpr float CF_ALPHA = 0.98f;

// Status LED: GPIO2 is the blue onboard LED on most plain ESP32 dev boards
constexpr int PIN_LED = 2;
