# ZAV: Zero-Angle Vehicle

![ZAV banner](media/renders/zav-banner.png)

**A two-wheeled self-balancing robot with a robotic arm that can grab objects without falling over.**

ZAV spends its whole life trying to hold its tilt at **0°**. Its 6-axis arm keeps moving the robot's weight around, so ZAV has to predict where its center of mass is going and lean against it *before* it tips.

> 🚧 **Status: Design phase.** Follow the build in [JOURNAL.md](JOURNAL.md).
> Built through [Hack Club Fabricate](https://fabricate.hackclub.com/).

---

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

1. **Sense:** an IMU measures tilt. A complementary filter blends the gyroscope (fast but drifts) with the accelerometer (stable but noisy) into one clean angle.
2. **Balance:** two stacked PID loops run 500 times a second. The outer loop turns "go this fast" into "lean this much", and the inner loop drives the wheels to hold that lean.
3. **Reach:** inverse kinematics turns a gripper target (x, y) into shoulder, elbow and wrist angles.
4. **Predict:** from the arm's *commanded* angles, ZAV estimates where its center of mass will move and leans back before the arm moves. This is called feedforward.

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

## Roadmap

- [ ] **Phase 1: Bench test.** IMU reads tilt, steppers spin, servo moves
- [ ] **Phase 2: Balancing bot.** Balances for 60 s with a dummy weight on top
- [ ] **Phase 3: Custom PCB.** Robot runs on the PCB with no breadboard
- [ ] **Phase 4: Arm alone.** Gripper touches 5 marked points
- [ ] **Phase 5: Arm mounted.** Balances with the arm in 3 fixed poses
- [ ] **Phase 6: Feedforward.** Arm moves while balancing (OFF vs ON comparison)
- [ ] **Phase 7: Drive and grab.** Drives to an object and picks it up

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
