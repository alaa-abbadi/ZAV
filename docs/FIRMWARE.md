# ZAV firmware reference

Status: **compiles and passes PC simulation tests, NOT yet run on real hardware.** Treat every number below as a starting point.

## How it is organised

```
core 1   balance task, 500 Hz (woken by the IMU data-ready pin)
         IMU -> tilt filter -> state machine -> cascaded PID -> stepper speeds

core 0   arm task, 50 Hz       smooth joint paths, IK jogging, gripper, CoM feedforward
         safety task, 50 Hz    battery, kill switch, TMC2209 health, loop watchdog, buttons, LEDs
         comms task            WiFi page + WebSocket, USB console, wireless updates
```

| Folder | What |
|---|---|
| `firmware/lib/zav_core/` | Hardware-free maths: filters, Kalman, PID, balance controller, arm FK/IK, CoM model, servo packets. Unit tested on a PC. |
| `firmware/src/` | Hardware: IMU, motors, servo bus, arm, safety, balance task, web, console, settings. |
| `firmware/include/config.h` | Pins and fixed hardware numbers. |
| `firmware/src/params.cpp` | Every tunable setting, its range and default. |
| `firmware/test/` | Unit tests, including a physics simulation of ZAV balancing. |

## Control

```
stick speed ─► speed PI ─► lean target ─┐
arm pose ───► CoM model ─► lean offset ─┴─► tilt PID ─► wheel accel ─► ∫ ─► wheel speed
stick turn ─► yaw PI on gyro Z ───────────────────────────────────────────► left/right split
```

* **Tilt loop (500 Hz).** Output is wheel acceleration. With the CoM about 0.1 m above the axle, `kp` must be bigger than g (9.8) or the robot cannot catch itself. Defaults `angKp 32`, `angKd 2.1` aim for about 15 rad/s natural frequency with damping 0.7.
* **Speed loop (100 Hz).** Positive gain: to go forward, ask for a forward lean and the tilt loop drives under it. Its integral finds the real balance point. With the stick centred for 0.5 s it switches to position hold.
* **CoM feedforward.** The arm task knows the planned joint path, so it computes the whole-robot centre of mass **150 ms ahead** and asks for the lean `-atan2(x_com, z_com)` before the arm gets there. `ffEnable 0` turns it off for the ON vs OFF experiment (`arm cycle 3` moves home ↔ reach three times).
* **Tilt filter.** Complementary (default) or 2-state Kalman (`set filterMode 1`, learns gyro drift). The accelerometer is corrected for the robot's own acceleration and trusted less when |a| is far from 1 g.

## States

`BOOT → CALIBRATING → IDLE → ARMING → BALANCING → FALLEN`, plus `FAULT` whenever a blocking fault is present.

* **ARMING:** wheels hold. Stand ZAV up by hand; it starts once it is within `armDeg` (6°) of balance for 0.3 s. Gives up after 15 s.
* **FALLEN:** tilt past `fallDeg` (40°) for 6 ms cuts the motors.
* **Blocking faults** (motors off): kill switch, battery critical, IMU lost, TMC2209 not configured / hot / shorted, balance loop stalled, USB-only power, wireless update running.
* **Battery:** under 10.8 V = warning. Under 10.5 V for 3 s = stop driving, fold the arm, then cut after 15 s. Under 9.9 V for 1 s = cut now.
* **Phone link:** if joystick messages stop for 0.4 s, speed goes to zero.
* **Stepper safety:** if the TMC2209 UART setup fails the motors stay off, because the MS1/MS2 address straps would leave the two wheels at different microstep sizes (1/8 vs 1/32).

## First power-up checklist

1. USB only, no battery. Open the serial monitor (115200). Expect `ZAV online`, `[imu] WHO_AM_I ...`, servo count, WiFi line. State goes to `FAULT` with `NO_BATT`: correct.
2. `imu`: robot upright should read about +1 g on the axis mapped to Z. Tilt forward: `pitch` must go **up**. If not, fix `IMU_AXIS_MAP` in `config.h`.
3. Battery in, wheels **off the ground**. `tmc` should say both drivers `configured yes`.
4. Kill switch: press it, `status` must show `KILL`. Release: fault clears.
5. Arm: `servo scan` should list 1–7 (set IDs one servo at a time first with `servo id 1 N`). Calibrate: `arm limp`, pose the arm with every link straight forward (CAD zero), `arm zero`, `arm hold`, `save`. If a joint moves the wrong way, `set jNDir -1`.
6. Hold the chassis exactly vertical, `cal level`, `save`.
7. Tethered, kill switch in reach: phone joins **ZAV-robot** (password in `config.h`), open `http://192.168.4.1`, press **Balance** and stand it up.

## Tuning order

1. `angKp` up until it oscillates fast, then back off 30%. 2. `angKd` up until the wobble is damped. 3. `spdKp`, `spdKi` until it stops drifting. 4. Turn feedforward on and run `arm cycle 3` while logging (`log on` streams CSV for a laptop plot). Change settings live on the **Tune** tab or with `set name value`, then `save`.

## Assumptions to check on the real robot

* IMU axis directions and the 76 mm IMU height above the axle.
* `MOTOR_R_INVERT` (right motor mirrored).
* Masses and CoM in `params.cpp` (`bodyKg 1.43`, `bodyComZ 0.07`, `armBaseZ 0.1865`) and the arm mass table in `arm_kinematics.cpp` come from `cad/zoo/MASS.md` planning numbers. Weigh the real parts.
* Gripper open/close tick values and the grab load threshold.
* Servo bus direction pin: the ESP32 UART drives IO4 high while sending (RS485 half-duplex mode).

## Build

```
cd firmware
pio run                  # build
pio run -t upload        # flash over USB
pio device monitor       # console, type help
pio test -e native       # PC unit tests + balance simulation
pio run -e esp32dev-ota -t upload   # wireless, when joined to ZAV-robot
```

GitHub Actions builds the firmware and runs the tests on every push (`.github/workflows/firmware.yml`).
