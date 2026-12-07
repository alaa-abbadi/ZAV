#pragma once
// Safety task (core 0, 50 Hz): battery, kill switch, motor driver health,
// balance-loop watchdog, buttons and status LEDs.
namespace safety {
void begin();
void startTask();
}
