# ZAV Build Journal

> Mirror of my Hack Club Fabricate journal (Journal mode, Tier 1).
> One entry per work session. Newest at the bottom. Every entry has: date, hours, what I did, what broke, what I learned, next step, and at least one photo/screenshot.

**Total hours logged:** 0 h

---

## Devlog #1 — Planning ZAV (2026-12-06)

**Hours:** _x h_
**Phase:** 0 — Planning

### What is ZAV?
ZAV (Zero-Angle Vehicle) is a two-wheeled self-balancing robot with a 6-axis arm and gripper. The trick: it uses **center-of-mass feedforward**. Before the arm moves, the robot already leans the opposite way, so it doesn't wobble when it reaches out.

### The 5 systems

```
            ┌──────────────────────────┐
            │  5. ARM  (6-axis + grip) │  7x STS3215 servos
            └────────────┬─────────────┘
                         │ CoM shift → feedforward lean
┌────────────┐   ┌───────▼────────┐   ┌──────────────┐
│ 3. SENSING │──▶│ 4. CONTROL     │──▶│ 2. DRIVE     │
│ MPU6050    │   │ ESP32          │   │ 2x NEMA17 +  │
│ tilt angle │   │ PID @ 500 Hz   │   │ TMC2209      │
└────────────┘   └───────▲────────┘   └──────────────┘
                         │
            ┌────────────┴─────────────┐
            │ 1. POWER  3S LiPo → bucks│  5 V + 7.4 V, fuse, kill switch
            └──────────────────────────┘
```

| # | System | Parts | Job |
|---|--------|-------|-----|
| 1 | Power | 3S 2200 mAh LiPo, XT60, fuse, 5 V + 7.4 V bucks, kill switch | Feed everything safely |
| 2 | Drive | 2x NEMA17, 2x TMC2209 (SpreadCycle), 100 mm wheels | Move wheels to stay upright |
| 3 | Sensing | MPU6050 (+ optional VL53L0X) | Measure tilt angle |
| 4 | Control | ESP32 (core 1 balance 500 Hz, core 0 arm/WiFi 50 Hz) | Cascaded PID + state machine |
| 5 | Arm | 7x Feetech STS3215, 6-axis + gripper | Grab things without falling over |

### Build phases
1. Bench test parts
2. Balance with a dummy weight for 60 s
3. PCB v1
4. Arm alone (reach 5 points)
5. Arm mounted, hold 3 poses
6. Feedforward OFF vs ON comparison
7. Drive and grab

### Today I
- [ ] Picked the name, tier, and wrote the README
- [ ] Set up the repo folders
- [ ] _add more_

### What I learned
_…_

### Next
- Onshape NEMA17 motor mount
- Wokwi IMU tilt simulation

### Media
![ZAV banner](media/renders/zav-banner.png)

---

## Devlog #2: Designing the body (2026-12-06)

**Hours:** _x h (fill in)_
**Phase:** 0, Design

### What I did
- Started learning Onshape (modelling the NEMA 17 motor).
- Switched to Zoo Design Studio and used its AI (Zookeeper) to generate a full parametric draft in KCL: chassis, 3 decks, battery cradle, 6-axis arm and gripper. I then edited the KCL with help from an AI assistant.
- Moved the motors so they hang under the bottom deck. In the first draft the crash bars hit the ground at about 5 degrees of lean. Now the wheels are clearly the lowest point: 17 mm clearance at 15 degrees, crash bars touch at about 43 degrees.
- Wheels 90 to 100 mm.
- Put the IMU on the PCB, directly above the axle on the centre line, and set the PCB interface (100 x 80 mm, 4x M3).
- Glossy dark blue, black and white colour scheme. Exported a STEP file and a banner render.

### What broke / problems
- The AI draft looked good but had a real balance problem: the body was lower than the wheels at small lean angles.
- Switched from ESP32-S3 to a plain ESP32 DevKit V1 (30-pin), which the PCB is built around.

### What I learned
- For a balancing robot, the wheels must be the lowest point at every lean angle you expect, or it trips over itself.
- Estimated mass about 1.9 kg, arm about 478 g, centre of mass about 101 mm above the axle. A higher centre of mass falls more slowly, which makes balancing easier.

### Next
- Finish the PCB, then submit for design review.
- Bench test: ESP32 + MPU6050 tilt angle.

### Media
![render](media/renders/zav-home-render.png)

---

<!-- Copy this template for each new entry
## Devlog #N — Title (YYYY-MM-DD)
**Hours:** x h
**Phase:**
### What I did
### What broke / problems
### What I learned
### Next
### Media
-->
