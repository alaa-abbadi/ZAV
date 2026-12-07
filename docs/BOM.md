# Bill of Materials (v2, 6-axis arm)

> ⚠️ **All prices are rough guesses (USD) and NOT verified.** Check AliExpress / Amazon / LCSC before submitting to Fabricate. Shipping to Jordan/KSA not included. Scraps→USD rate not confirmed.
> Spreadsheet version: `BOM.csv` (same items, opens in Excel/Sheets).
> Changed 2026-12-06: arm is now 6 joints + gripper = **7 STS3215 servos**, plain ESP32 that I already own, carrier PCB designed now (see `pcb/`).

## Main parts

| # | Part | Qty | Est. each | Est. total | System | Verified? |
|---|------|-----|-----------|-----------|--------|-----------|
| 1 | **ESP32 DevKit V1 (DOIT), 30-pin, ESP32-WROOM-32, USB-C if offered** (buy new, get 2 so one is a spare). Not an S3: its pins don't fit this PCB. Check the listing's drawing: pin rows 25.4 mm apart | 2 | 6 | 12 | Control | ☐ |
| 2 | MPU6050 (GY-521) | 1 | 4 | 4 | Sensing | ☐ |
| 3 | NEMA17 stepper (~40 mm, 1.5–2 A) | 2 | 15 | 30 | Drive | ☐ |
| 4 | TMC2209 StepStick module (UART capable, e.g. BTT v1.3) | 2 | 7 | 14 | Drive | ☐ |
| 5 | Wheels 100 mm + 5 mm hubs | 2 | 7 | 14 | Drive | ☐ |
| 6 | **Feetech STS3215 servo, 7.4 V version** | **7** | 20 | **140** | Arm (J1–J6 + gripper) | ☐ |
| 7 | Extra servo cables (3-pin, 15–30 cm) | 4 | 1 | 4 | Arm | ☐ |
| 8 | 3S LiPo 2200 mAh, **≥25C**, XT60 | 1 | 25 | 25 | Power | ☐ |
| 9 | LiPo balance charger | 1 | 35 | 35 | Power | ☐ |
| 10 | LiPo safe bag | 1 | 10 | 10 | Power | ☐ |
| 11 | **7.4 V buck: 20 A / 300 W CC-CV step-down module** (set 7.4 V, current limit ~10 A) | 1 | 10 | 10 | Power | ☐ |
| 12 | 5 V buck, 3 A (MP1584 / LM2596 module) | 1 | 3 | 3 | Power | ☐ |
| 13 | XT60 pigtail with inline switch (≥15 A) | 1 | 6 | 6 | Power | ☐ |
| 14 | Kill switch: NC mushroom e-stop + 2-pin XH cable | 1 | 5 | 5 | Safety | ☐ |
| 15 | VL53L0X ToF (optional) | 1 | 5 | 5 | Sensing | ☐ |
| 16 | PLA/PETG filament 1 kg | 1 | 20 | 20 | Body | ☐ |
| 17 | M3 screws + heat-set inserts kit | 1 | 12 | 12 | Body | ☐ |
| 18 | PCB v1 fab, 2 layers, 100 × 80 mm (5 pcs + shipping) | 1 | 20 | 20 | PCB | ☐ |
| 19 | PCB parts (table below) | 1 set | 25 | 25 | PCB | ☐ |
| 20 | Wires (14 AWG silicone for power), heat shrink | 1 | 8 | 8 | All | ☐ |
| 21 | USB bus-servo adapter (optional, to set servo IDs from a laptop) | 1 | 10 | 10 | Arm | ☐ |
| 22 | PS4 or Xbox Bluetooth controller (optional, pairs with plain ESP32 via Bluepad32; phone WiFi joystick works without it) | 1 | 0 | 0 | Control | ☐ own one? |
| | **Estimated total** | | | **≈ $412** | | |

Target budget from plan: $250–450, fully grant-funded. The 3 extra servos (+$60) are most of the increase; the ESP32 is now free.

## PCB parts (carrier board v1, see `pcb/zav-schematic.pdf`)

| Ref | Part | Qty | Note |
|-----|------|-----|------|
| J1 | XT60PW-M (horizontal, PCB mount) | 1 | GUESS: board-side gender, check vs battery plug |
| F1 | Mini blade fuse holder (Keystone 3568) + 15 A mini fuse | 1 | |
| Q1 | IRF4905 P-MOSFET, TO-220 | 1 | GUESS part, reverse-battery protection |
| Q2 | BS170 N-MOSFET, TO-92 | 1 | motor enable |
| U4 | SN74LVC2G241DCTR (SSOP-8) | 1 | only SMD part, servo bus |
| C1 | 470 µF 25 V electrolytic, 10 mm | 1 | |
| C2 | 1000 µF 16 V electrolytic, 10 mm | 1 | servo rail |
| C3 | 100 µF 16 V, 8 mm | 1 | |
| C5, C6 | 100 µF 35 V, 6.3 mm | 2 | next to each TMC2209 |
| C4, C7, C8 | 100 nF ceramic | 3 | |
| R1, R6, R9, R11–R14 | 10 k | 7 | |
| R3 / R4 | 100 k / 22 k | 1 each | battery divider |
| R8 | 100 k | 1 | |
| R2, R5 | 1 k | 2 | |
| R7, R10 | 100 Ω | 2 | |
| R15 | 330 Ω | 1 | |
| D1, D2 | 3 mm LED (green, blue) | 2 | |
| SW1, SW2 | 6 mm tactile button | 2 | |
| J3 | 4-pos 5.08 mm screw terminal | 1 | 7.4 V buck in/out |
| J6, J7 | JST-XH 4-pin | 2 | motors |
| J9, J10 | JST-XH 3-pin | 2 | servo bus (GUESS: check servo plug fits) |
| J8 | JST-XH 2-pin | 1 | kill switch |
| — | Female header 1×15 | 2 | ESP32 socket |
| — | Female header 1×8 | 5 | 2 per TMC2209 + GY-521 |
| J4, J11 | Male header 1×4 | 2 | |
| J12 | Male header 1×8 | 1 | |

## Power check (why these parts)

```
3S LiPo 11.1 V ──15 A fuse──┬── TMC2209 x2 ──> NEMA17 x2     ~1.5 A avg, ~3 A peak
                            ├── 7.4 V buck ──> 7x STS3215   ~1.4 A avg, ~6 A peak (from battery)
                            └── 5 V buck ───> ESP32 + IMU   ~0.2 A
```

| Load | Typical | Peak | Notes |
|------|---------|------|-------|
| 7× STS3215 on 7.4 V rail | ~2 A | ~8 A (2–3 joints pushing hard) | stall ≈ 2.7 A each (from memory, **check datasheet**). All 7 stalled = ~19 A, so set a torque limit in firmware |
| 2× NEMA17 via TMC2209 | ~1.5 A | ~3 A | from battery side |
| ESP32 + IMU | ~0.2 A | ~0.3 A | |
| **Battery total** | **~3 A** | **~9–10 A** | |

- **Battery: 2200 mAh is enough.** About 3 A average → roughly 30–35 min of use (80 % of capacity). Peak 10 A is only ~5C; a 25C pack can give 55 A. A 3000 mAh pack would add ~60 g and ~10 min; only worth it if the mass budget allows.
- **7.4 V buck: the old "≥5 A" module is too small for 7 servos.** XL4016-type modules (sold as "8 A") are really ~5 A continuous. Use a 20 A / 300 W CC-CV module and set its current limit near 10 A.
- **Fuse 15 A** sits above the ~10 A peak but well below what wires and the XT60 can carry.

## Already own (don't buy)
- _laptop, soldering iron?, multimeter? fill in_
