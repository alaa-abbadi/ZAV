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

---

## 3D model

![ZAV 3D model](media/renders/zav-home-render.png)

## PCB

![PCB layout](media/screenshots/pcb-v1-routed.png)

![Schematic](media/screenshots/pcb-v1-schematic.png)

## Bill of materials

| # | Part | Qty | Unit (USD) | Total (USD) | Link |
|---|---|---|---|---|---|
| 1 | ESP32 DevKit V1 30-pin WROOM-32, USB-C (2-pack, 1 spare) | 1 | 12.99 | 12.99 | [Amazon](https://amazon.com/ESP-WROOM-32-Development-Bluetooth-Microcontroller-ESP32-DevKitC-32/dp/B0D8SXW8JP) |
| 2 | GY-521 MPU6050 IMU (3-pack, 2 spares) | 1 | 8.99 | 8.99 | [Amazon](https://www.amazon.com/HUAREW-MPU6050-Gyroscope-Accelerometer-Converter/dp/B0CRVR1P66) |
| 3 | NEMA17 stepper 17HS4401S, 40 mm, 1.5 A | 2 | 8.10 | 16.20 | [OpenELAB](https://openelab.io/products/hanpose-nema17-42mm-12v-stepper) |
| 4 | BIGTREETECH TMC2209 V1.3 driver | 2 | 6.30 | 12.60 | [3DJake](https://3djake.com/bigtreetech/stepper-motor-driver) |
| 5 | Pololu aluminium hub, 5 mm shaft, M3 (2-pack) for printed wheels | 1 | 11.49 | 11.49 | [Pololu](https://www.pololu.com/product/1998) |
| 6 | Waveshare ST3215 serial bus servo, 7.4 V (STS3215 equivalent) | 7 | 16.31 | 114.17 | [Waveshare](https://www.waveshare.com/st3215-servo.htm?sku=33014) |
| 7 | 3S LiPo 2200 mAh 25C, XT60 (Gens Ace) | 1 | 19.99 | 19.99 | [BuddyRC](https://buddyrc.com/products/gens-ace-25c-2200mah-11-1v-3s-lipo-battery-pack-with-xt60-plug) |
| 8 | B3AC 2S/3S LiPo balance charger (AC, no extra PSU) | 1 | 12.00 | 12.00 | [HobbyKing](https://hobbyking.com/hobbykingr-b3ac-compact-charger-eu-plug.html) |
| 9 | LiPo fireproof storage bag | 1 | 8.99 | 8.99 | [Bambu Lab store](https://asia.store.bambulab.com/en/products/lipo-battery-fireproof-storage-bag) |
| 10 | 300 W 20 A CC-CV buck module (set 7.4 V, servo rail) | 1 | 17.99 | 17.99 | [Newegg](https://www.newegg.com/p/2VH-03B1-00001) |
| 11 | MP1584EN 3 A mini buck module (set 5 V, logic rail) | 1 | 1.50 | 1.50 | [AliExpress](https://www.aliexpress.com/item/32261885063.html) |
| 12 | XT60 inline on/off switch lead, 14 AWG | 1 | 8.99 | 8.99 | [Amazon](https://amazon.com/Antianxia-Connectors-14AWG-16in-Motorcycles-Connections/dp/B0D5D2H2P4) |
| 13 | E-stop 22 mm NC mushroom button (kill switch) | 1 | 8.99 | 8.99 | [Amazon](https://www.amazon.com/uxcell-Mushroom-Emergency-Switch-ZB2-BE102C/dp/B0097A9MXA) |
| 14 | Brass heat-set inserts M3 x 4 mm (50) | 1 | 5.95 | 5.95 | [Adafruit](https://www.adafruit.com/products/4255) |
| 15 | PETG filament 1.75 mm 1 kg (body, arm, wheel rims) | 1 | 13.99 | 13.99 | [Elegoo](https://us.elegoo.com/products/petg-pro-filament-1-75mm-colored-1kg) |
| 16 | M3 socket head screw + nut kit | 1 | 12.99 | 12.99 | [Amazon](https://www.amazon.com/702PCS-M3-Screws-Nuts-Assortment/dp/B0C8M4WK8D) |
| 17 | 14 AWG silicone wire red/black 10 ft | 1 | 9.99 | 9.99 | [Amazon](https://www.amazon.com/BNTECHGO-Flexible-Conductor-Resistant-Extension/dp/B08PBZG7QL) |
| 18 | Carrier PCB v1, 2 layers, 100 x 80 mm (5 pcs) | 1 | 2.00 | 2.00 | [JLCPCB](https://jlcpcb.com/features/pcb-prototype) |
| 19 | PCB J1: XT60PW-M board connector | 1 | 0.60 | 0.60 | [LCSC](https://www.lcsc.com/product-detail/C98732.html) |
| 20 | PCB F1: Keystone 3568 mini blade fuse holder | 1 | 0.80 | 0.80 | [LCSC](https://www.lcsc.com/product-detail/C5249699.html) |
| 21 | PCB F1 fuse: 15 A mini blade fuse | 1 | 0.30 | 0.30 | [LCSC](https://www.lcsc.com/product-detail/Blade-Fuses_Littelfuse_0297015-WXNV_15A-32V_C151095.html) |
| 22 | PCB Q1: IRF4905PBF P-MOSFET TO-220 | 1 | 0.90 | 0.90 | [LCSC](https://www.lcsc.com/product-detail/C2564.html) |
| 23 | PCB Q2: BS170 N-MOSFET TO-92 | 1 | 0.20 | 0.20 | [LCSC](https://www.lcsc.com/product-detail/C111691.html) |
| 24 | PCB U4: SN74LVC2G241DCTR buffer | 1 | 0.30 | 0.30 | [LCSC](https://www.lcsc.com/product-detail/C2676069.html) |
| 25 | PCB C1: 470 uF 25 V, 10 mm | 1 | 0.10 | 0.10 | [LCSC](https://www.lcsc.com/product-detail/Aluminum-Electrolytic-Capacitors-Leaded_470uF-25V_C44594.html) |
| 26 | PCB C2: 1000 uF 16 V, 10 mm | 1 | 0.15 | 0.15 | [LCSC](https://www.lcsc.com/product-detail/C165516.html) |
| 27 | PCB C3: 100 uF 25 V, 8 mm | 1 | 0.10 | 0.10 | [LCSC](https://www.lcsc.com/product-detail/C350221.html) |
| 28 | PCB C5, C6: 100 uF 35 V, 6.3 mm | 2 | 0.05 | 0.10 | [LCSC](https://www.lcsc.com/product-detail/C19504.html) |
| 29 | PCB C4, C7, C8: 100 nF ceramic, 2.54 mm | 3 | 0.10 | 0.30 | [LCSC](https://www.lcsc.com/product-detail/Multilayer-Ceramic-Capacitors-MLCC-Leaded_KEMET-C320C104K5R5TA_C600221.html) |
| 30 | PCB R1, R6, R9, R11-R14: 10 k axial | 7 | 0.02 | 0.14 | [LCSC](https://www.lcsc.com/product-detail/C410695.html) |
| 31 | PCB R3, R8: 100 k axial | 2 | 0.02 | 0.04 | [LCSC](https://www.lcsc.com/product-detail/Through-Hole-Resistors_CCO-Chian-Chia-Elec-MF1-4W-100K-1-T_C119369.html) |
| 32 | PCB R4: 22 k axial | 1 | 0.02 | 0.02 | [LCSC](https://www.lcsc.com/product-detail/C58612.html) |
| 33 | PCB R2, R5: 1 k axial | 2 | 0.02 | 0.04 | [LCSC](https://www.lcsc.com/product-detail/C410696.html) |
| 34 | PCB R7, R10: 100 ohm axial | 2 | 0.02 | 0.04 | [LCSC](https://www.lcsc.com/product-detail/Through-Hole-Resistors_TyoHM-RD-1-4W-100R-J-T-B-A1_C433780.html) |
| 35 | PCB R15: 330 ohm axial | 1 | 0.02 | 0.02 | [LCSC](https://www.lcsc.com/product-detail/Metal-Film-Resistor-TH_330R-3300-1_C119313.html) |
| 36 | PCB D1: 3 mm LED green | 1 | 0.05 | 0.05 | [LCSC](https://www.lcsc.com/product-detail/Light-Emitting-Diodes-LED_3mm-Green_C85161.html) |
| 37 | PCB D2: 3 mm LED blue | 1 | 0.05 | 0.05 | [LCSC](https://www.lcsc.com/product-detail/Light-Emitting-Diodes-LED_3mmled-Blue-light-Have-side_C86881.html) |
| 38 | PCB SW1, SW2: 6 mm tactile button | 2 | 0.10 | 0.20 | [LCSC](https://www.lcsc.com/product-detail/C455198.html) |
| 39 | PCB J3: 5.08 mm screw terminal 2-pos (2 side by side = 4-pos) | 2 | 0.15 | 0.30 | [LCSC](https://www.lcsc.com/product-detail/C474952.html) |
| 40 | PCB J6, J7: JST XH 4-pin (motors) | 2 | 0.10 | 0.20 | [LCSC](https://www.lcsc.com/product-detail/C144395.html) |
| 41 | PCB J9, J10: JST XH 3-pin (servo bus) | 2 | 0.08 | 0.16 | [LCSC](https://www.lcsc.com/product-detail/C144394.html) |
| 42 | PCB J8: JST XH 2-pin (kill switch) | 1 | 0.06 | 0.06 | [LCSC](https://www.lcsc.com/product-detail/C158012.html) |
| 43 | PCB: female header 1x15 (ESP32 socket) | 2 | 0.15 | 0.30 | [LCSC](https://www.lcsc.com/product-detail/C124408.html) |
| 44 | PCB: female header 1x8 (TMC2209 x2, GY-521) | 5 | 0.10 | 0.50 | [LCSC](https://www.lcsc.com/product-detail/C27438.html) |
| 45 | PCB J4, J11, J12: male header 1x40 (cut to 4, 4, 8) | 1 | 0.15 | 0.15 | [LCSC](https://www.lcsc.com/product-detail/C2337.html) |
| 46 | Shipping: LCSC parts | 1 | 10.00 | 10.00 | LCSC |
| 47 | Shipping: JLCPCB boards | 1 | 15.00 | 15.00 | JLCPCB |
| 48 | Shipping: Amazon, Waveshare, Pololu, hobby stores (combined) | 1 | 40.00 | 40.00 | various |
| | **Total incl. shipping** | | | **370.93** | |
