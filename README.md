# ZAV: Zero-Angle Vehicle

![ZAV banner](media/renders/zav-banner.png)

its basically a 2-wheeled self-balancing robotic, it has a 6-axis arm plus a gripper on top, has 7 servos
ZAV spends its whole life trying to hold its tilt at **0°**. Its 6-axis arm keeps moving the robot's weight around, so ZAV has to predict where its center of mass is going and lean against it *before* it tips.


## How it works

```mermaid
flowchart LR
    IMU["IMU + filter<br/>(measured tilt)"] --> ANGLE
    JOY["Joystick<br/>(desired speed)"] --> SPEED["Speed loop<br/>PID"]
    SPEED -- target tilt --> ANGLE["Angle loop<br/>PID"]
    ANGLE -- wheel speed --> WHEELS["Wheel steppers"]

    TARGET["Arm target (x, y)"] --> IK["Inverse<br/>kinematics"]
    IK -- joint angles --> SERVOS["Arm servos"]
    IK --> COM["Center-of-mass<br/>estimate"]
    COM -- lean back early --> ANGLE
```

1. for senses:  an IMU measures tilt. A complementary filter blends the gyroscope (fast but drifts) with the accelerometer (stable but noisy) into one clean angle.
2. for balance :  two stacked PID loops run 500 times a second. The outer loop turns "go this fast" into "lean this much", and the inner loop drives the wheels to hold that lean.
3.for reach : inverse kinematics turns a gripper target (x, y) into shoulder, elbow and wrist angles.
4. predicting, ( interpreting actual human instinct behavior ) from the arm's *commanded* angles, ZAV estimates where its center of mass will move and leans back before the arm moves. This is called feedforward.

---

## Hardware

| System | Parts |
|---|---|
| Brain | ESP32 (dual-core: core 1 balance loop, core 0 arm + WiFi) |
| Sensing | MPU6050 IMU |
| Balance drive | 2× NEMA 17 steppers + TMC2209 drivers |
| Arm | 7× Feetech STS3215 smart servos (6-axis arm + gripper) |
| Power | 3S LiPo (11.1 V), 5 V and 7.4 V regulators |
| Electronics | Custom carrier PCB designed in KiCad |
| Body | 3D-printed decks, motor mounts, arm links, gripper, crash bars, 100 mm wheels (Zoo Design Studio, KCL) |

---



---

## Repo structure

```
ZAV/
├── README.md      ← you are here
├── JOURNAL.md     ← build log (mirrored from Fabricate)
├── cad/           ← Zoo KCL source (cad/zoo) + STEP export (cad/exports)
├── pcb/           ← KiCad project files
├── firmware/      ← ESP32 code (PlatformIO)
├── tools/         ← Python plotter + arm planner
└── docs/          ← diagrams, wiring, test results
```

---

## Built with

Onshape · KiCad · PlatformIO · ESP32-S3 · Python (matplotlib, OpenCV)

## Author

Built by [Alaa Abbadi](https://github.com/alaa-abbadi).
