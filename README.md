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
| Arm | 7× Waveshare ST3215 (STS3215 type) smart servos (6-axis arm + gripper) |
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
├── BOM.csv        ← parts list with links and total
├── cad/           ← Zoo KCL source (cad/zoo) + STEP export (cad/exports)
├── pcb/           ← KiCad project files
├── firmware/      ← ESP32 code (PlatformIO)
├── tools/         ← Python plotter + arm planner
├── docs/          ← diagrams, wiring, test results
└── media/         ← renders and screenshots
```

**CAD files**
- Source CAD (Zoo Design Studio, KCL): [`cad/zoo/`](cad/zoo/) (open `cad/zoo/main.kcl`)
- Full assembly STEP (body, battery, PCB and ESP32 outlines): [`cad/exports/zav-home.step`](cad/exports/zav-home.step)
- PCB STEP: [`cad/exports/zav-pcb.step`](cad/exports/zav-pcb.step)

---

## Built with

Zoo Design Studio (KCL) · KiCad · PlatformIO · ESP32 · Python (matplotlib, OpenCV)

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
| 1 | NEMA17 17HS4401S stepper, 40 mm, 1.5 A (3-pack, 1 spare) | 1 | 24.58 | 24.58 | [AliExpress](https://www.aliexpress.com/item/1005005882534386.html) |
| 2 | BIGTREETECH TMC2209 V1.3 stepper driver | 2 | 8.05 | 16.1 | [AliExpress](https://www.aliexpress.com/item/33029587820.html) |
| 3 | GY-521 MPU6050 IMU | 1 | 3.17 | 3.17 | [AliExpress](https://www.aliexpress.com/item/1005006145823876.html) |
| 4 | Feetech STS3215 7.4 V serial bus servo, 6-pack (RCmall) | 1 | 113.81 | 113.81 | [AliExpress](https://www.aliexpress.com/item/1005009390989235.html) |
| 5 | Feetech STS3215 7.4 V serial bus servo, single | 1 | 25.29 | 25.29 | [AliExpress](https://www.aliexpress.com/item/1005008534578683.html) |
| 6 | 300 W 20 A CC-CV buck module (set 7.4 V, servo rail) | 1 | 6.32 | 6.32 | [AliExpress](https://www.aliexpress.com/item/1000000156707453.html) |
| 7 | MP1584EN buck module, fixed 5 V (logic rail) | 1 | 3.44 | 3.44 | [AliExpress](https://www.aliexpress.com/item/1005008248152058.html) |
| 8 | XT60 heavy-duty inline on/off switch | 1 | 6.74 | 6.74 | [AliExpress](https://www.aliexpress.com/item/1005005224857810.html) |
| 9 | 16 mm latching e-stop button, small head (kill switch, 16.2 mm hole in shroud) | 1 | 4.77 | 4.77 | [AliExpress](https://www.aliexpress.com/item/1005009505038209.html) |
| 10 | Mini blade fuse holder, inline, 15 A | 1 | 4.4 | 4.4 | [AliExpress](https://www.aliexpress.com/item/1005007524710574.html) |
| 11 | 14 AWG silicone wire, red/black pair, 1 m | 1 | 6.34 | 6.34 | [AliExpress](https://www.aliexpress.com/item/1005008409314314.html) |
| 12 | JST XH2.54 pre-crimped connector kit, 2 to 6 pin | 1 | 10.05 | 10.05 | [AliExpress](https://www.aliexpress.com/item/1005008151585881.html) |
| 13 | Brass inserts M3, OD 4.2 mm, 4 mm long (50) | 1 | 4.74 | 4.74 | [AliExpress](https://www.aliexpress.com/item/1005003582355741.html) |
| 14 | M3 hex socket screw + nut kit (420 pcs) | 1 | 12.0 | 12.0 | [AliExpress](https://www.aliexpress.com/item/1005003776689434.html) |
| 15 | M3 x 40 mm standoffs, female-female (30) | 1 | 12.8 | 12.8 | [AliExpress](https://www.aliexpress.com/item/1005008713639234.html) |
| 16 | M3 x 10 mm grub screws, cup point (50) | 1 | 2.35 | 2.35 | [AliExpress](https://www.aliexpress.com/item/1005003460371315.html) |
| 17 | NBR O-ring OD 95 x CS 4 mm (10) | 1 | 5.68 | 5.68 | [AliExpress](https://www.aliexpress.com/item/1005003036517385.html) |
| 18 | Velcro LiPo strap 15 x 200 mm (battery to top deck, 20 x 4 mm slots) | 1 | 4.00 | 4.00 | [AliExpress](https://www.aliexpress.com/item/1005012682481585.html) |
| 19 | Soldering iron kit, 60 W adjustable, UK plug | 1 | 5.49 | 5.49 | [AliExpress](https://www.aliexpress.com/item/1005012604108168.html) |
| 20 | Solder wire 63/37, 0.8 mm, 100 g | 1 | 6.58 | 6.58 | [AliExpress](https://www.aliexpress.com/item/1005013403956153.html) |
| 21 | 18-in-1 wire stripper / crimper | 1 | 6.85 | 6.85 | [AliExpress](https://www.aliexpress.com/item/1005010326441091.html) |
| 22 | Heat shrink tubing kit (127 pcs) | 1 | 3.73 | 3.73 | [AliExpress](https://www.aliexpress.com/item/1005007103309007.html) |
| 23 | ANENG SZ308 multimeter | 1 | 7.65 | 7.65 | [AliExpress](https://www.aliexpress.com/item/1005007428133018.html) |
| 24 | ESP32 dev board 30-pin WROOM-32, USB-C (Shutao 2-set, 1 spare) | 1 | 21.67 | 21.67 | [Amazon.sa](https://www.amazon.sa/s?k=Shutao+ESP32+2Set+30Pin+Type-C) |
| 25 | 3S LiPo 2200 mAh, XT60 (SAK) | 1 | 34.13 | 34.13 | [Amazon.sa](https://www.amazon.sa/dp/B0H73ZLC1F) |
| 26 | KASTWAVE B3AC 2S/3S LiPo balance charger | 1 | 19.58 | 19.58 | [Amazon.sa](https://www.amazon.sa/s?k=KASTWAVE+B3AC+LiPo+charger) |
| 27 | LiPo fireproof bag, 125 x 64 x 50 mm | 1 | 5.28 | 5.28 | [AliExpress](https://www.aliexpress.com/item/1005004613933351.html) |
| 28 | 3D prints: 26 body + arm parts in 9600 resin (cad/stl) | 1 | 65.34 | 65.34 | [JLC3DP](https://jlc3dp.com/) |
| 29 | Carrier PCB v1, 2 layers, 1 oz, 5 pcs (pcb/production/gerbers.zip) | 1 | 5.3 | 5.3 | [JLCPCB](https://jlcpcb.com/) |
| 30 | JLC coupon | 1 | -10.0 | -10.0 | JLCPCB |
| 31 | PCB J1: XT60PW-M board connector | 1 | 0.5900 | 0.59 | [LCSC](https://www.lcsc.com/product-detail/C98732.html) |
| 32 | PCB F1 fuse: 15 A mini blade (10, spares) | 10 | 0.1100 | 1.10 | [LCSC](https://www.lcsc.com/product-detail/C151095.html) |
| 33 | PCB Q1: IRF4905PBF P-MOSFET | 1 | 0.6100 | 0.61 | [LCSC](https://www.lcsc.com/product-detail/C2564.html) |
| 34 | PCB Q2: BS170 N-MOSFET | 5 | 0.2100 | 1.05 | [LCSC](https://www.lcsc.com/product-detail/C258163.html) |
| 35 | PCB U4: SN74LVC2G241DCTR buffer | 1 | 0.7100 | 0.71 | [LCSC](https://www.lcsc.com/product-detail/C2676069.html) |
| 36 | PCB C1: 470 uF 25 V | 10 | 0.0740 | 0.74 | [LCSC](https://www.lcsc.com/product-detail/C44594.html) |
| 37 | PCB C2: 1000 uF 16 V | 5 | 0.2320 | 1.16 | [LCSC](https://www.lcsc.com/product-detail/C165516.html) |
| 38 | PCB C3: 100 uF 25 V | 5 | 0.2140 | 1.07 | [LCSC](https://www.lcsc.com/product-detail/C350221.html) |
| 39 | PCB C5, C6: 100 uF 35 V | 20 | 0.0370 | 0.74 | [LCSC](https://www.lcsc.com/product-detail/C19504.html) |
| 40 | PCB C4, C7, C8: 100 nF | 5 | 0.2700 | 1.35 | [LCSC](https://www.lcsc.com/product-detail/C600221.html) |
| 41 | PCB R1, R6, R9, R11-R14: 10 k | 50 | 0.0148 | 0.74 | [LCSC](https://www.lcsc.com/product-detail/C410695.html) |
| 42 | PCB R3, R8: 100 k | 50 | 0.0112 | 0.56 | [LCSC](https://www.lcsc.com/product-detail/C119369.html) |
| 43 | PCB R4: 22 k | 50 | 0.0126 | 0.63 | [LCSC](https://www.lcsc.com/product-detail/C58612.html) |
| 44 | PCB R2, R5: 1 k | 50 | 0.0150 | 0.75 | [LCSC](https://www.lcsc.com/product-detail/C410696.html) |
| 45 | PCB R7, R10: 100 ohm | 50 | 0.0112 | 0.56 | [LCSC](https://www.lcsc.com/product-detail/C119304.html) |
| 46 | PCB R15: 330 ohm | 50 | 0.0118 | 0.59 | [LCSC](https://www.lcsc.com/product-detail/C119313.html) |
| 47 | PCB D1: 3 mm LED green | 20 | 0.0365 | 0.73 | [LCSC](https://www.lcsc.com/product-detail/C85161.html) |
| 48 | PCB D2: 3 mm LED blue | 10 | 0.0450 | 0.45 | [LCSC](https://www.lcsc.com/product-detail/C86881.html) |
| 49 | PCB SW1, SW2: 6 mm button | 10 | 0.0540 | 0.54 | [LCSC](https://www.lcsc.com/product-detail/C455198.html) |
| 50 | PCB J3: 5.08 mm screw terminal 2-pos | 5 | 0.1940 | 0.97 | [LCSC](https://www.lcsc.com/product-detail/C474952.html) |
| 51 | PCB J6, J7: JST XH 4-pin | 10 | 0.0510 | 0.51 | [LCSC](https://www.lcsc.com/product-detail/C144395.html) |
| 52 | PCB J9, J10: Molex SPOX 22-03-5035 3-pin (servo) | 5 | 0.0980 | 0.49 | [LCSC](https://www.lcsc.com/product-detail/C293315.html) |
| 53 | PCB J8: JST XH 2-pin | 20 | 0.0375 | 0.75 | [LCSC](https://www.lcsc.com/product-detail/C158012.html) |
| 54 | PCB ESP32 socket: female header 1x15 | 5 | 0.2860 | 1.43 | [LCSC](https://www.lcsc.com/product-detail/C124408.html) |
| 55 | PCB TMC2209 x2 + GY-521: female header 1x8 | 5 | 0.1220 | 0.61 | [LCSC](https://www.lcsc.com/product-detail/C27438.html) |
| 56 | PCB J4, J11, J12: male header 1x40 | 5 | 0.1640 | 0.82 | [LCSC](https://www.lcsc.com/product-detail/C2337.html) |
| 57 | LCSC discounts | 1 | -3.03 | -3.03 | [LCSC](https://www.lcsc.com/) |
| 58 | Shipping: AliExpress (servo 6-pack SAR 46.10 + grub screws SAR 8.48, rest Choice free) | 1 | 14.55 | 14.55 | AliExpress |
| 59 | Shipping: JLC order to LCSC Hong Kong warehouse (SF Express, 1.87 kg) | 1 | 7.13 | 7.13 | JLCPCB |
| 60 | Shipping: LCSC Global Direct to Saudi (combined with JLC box) | 1 | 19.49 | 19.49 | LCSC |
| 61 | Shipping: Amazon.sa battery delivery | 1 | 3.2 | 3.2 | Amazon.sa |
| | **Total incl. shipping** | | | **499.77** | |
