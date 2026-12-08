#pragma once
// The 500 Hz balance task (core 1): IMU -> tilt estimate -> state machine ->
// balance controller -> wheel speeds.
namespace balance {
void startTask();
}
