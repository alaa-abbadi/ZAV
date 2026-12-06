# ZAV Build Journal

> Mirror of my Hack Club Fabricate journal (Journal mode, Tier 1).
> One entry per work session. Newest at the bottom. Every entry has: date, hours, what I did, what broke, what I learned, next step, and at least one photo/screenshot.

**Total hours logged:** 0 h

---

## Devlog #1 — Planning ZAV (2026-12-06)

**Hours:** _x h_
**Phase:** 0 — Planning

### What is ZAV?
ZAV (Zero-Angle Vehicle) is a two-wheeled self-balancing robot with a 3-DOF arm and gripper. The trick: it uses **center-of-mass feedforward**. Before the arm moves, the robot already leans the opposite way, so it doesn't wobble when it reaches out.

### The 5 systems

```
            ┌──────────────────────────┐
            │  5. ARM  (3-DOF + grip)  │  4x STS3215 servos
            └────────────┬─────────────┘
                         │ CoM shift → feedforward lean
┌────────────┐   ┌───────▼────────┐   ┌──────────────┐
│ 3. SENSING │──▶│ 4. CONTROL     │──▶│ 2. DRIVE     │
│ MPU6050    │   │ ESP32-S3       │   │ 2x NEMA17 +  │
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
| 2 | Drive | 2x NEMA17, 2x TMC2209 (SpreadCycle), 80–100 mm wheels | Move wheels to stay upright |
| 3 | Sensing | MPU6050 (+ optional VL53L0X) | Measure tilt angle |
| 4 | Control | ESP32-S3 (core 1 balance 500 Hz, core 0 arm/WiFi 50 Hz) | Cascaded PID + state machine |
| 5 | Arm | 4x Feetech STS3215, 3-DOF + gripper | Grab things without falling over |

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
_![screenshot](media/photos/devlog01.png)_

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
