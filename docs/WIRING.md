# ZAV wiring (carrier board v1)

> DRAFT, 2026-12-06. Every pin below matches `pcb/scripts/zav_design.py` (the single source of truth for the schematic and PCB). Items marked **GUESS** must be checked on the real parts before ordering the PCB.

## Big picture

```
                 ┌───────────────────────── ZAV carrier PCB (100 x 80 mm) ─────────────────────────┐
 3S LiPo ─XT60─► │ J1 ─► F1 15A ─► Q1 reverse-protect ─► VBAT ─┬─► U2 TMC2209 ─► J6 ─► left NEMA17   │
 (switch in      │                                             ├─► U3 TMC2209 ─► J7 ─► right NEMA17  │
  the lead)      │                                             ├─► J3 ─► 7.4V buck ─► J3 ─► +7V4 ──┐ │
                 │                                             └─► J4 ─► 5V buck ──► J4 ─► +5V    │ │
                 │                                                                     │          │ │
                 │   ESP32 DevKit (socket) ◄── +5V (VIN)           GY-521 IMU (centre) ◄┘          │ │
                 │     │ 3V3 ─► TMC logic, U4, pull-ups                                            │ │
                 │     ├─ UART2 + DIR ─► U4 74LVC2G241 ─► SERVO_BUS ─┬─► J9  servos J1–J3 ◄───────┤ │
                 │     │                                             └─► J10 servos J4–J6 + grip ◄┘ │
                 │     ├─ IO13 ─► Q2 ─► TMC EN (needs J8 kill switch closed)                       │
                 │     └─ I2C ─► IMU + J11 spare                                                   │
                 └─────────────────────────────────────────────────────────────────────────────────┘
```

Think of it like a house: the battery is the water main, the fuse is the shut-off valve, and the three rails (VBAT, 7.4 V, 5 V) are pipes of different pressure going to different rooms.

## ESP32 pin map (plain ESP32, 30-pin DOIT DevKit V1 layout, **GUESS: check your board**)

| GPIO | Net | Goes to | Why this pin |
|------|-----|---------|--------------|
| 26 | STEP_L | U2 STEP | any output works with FastAccelStepper |
| 27 | DIR_L | U2 DIR | |
| 25 | STEP_R | U3 STEP | |
| 33 | DIR_R | U3 DIR | |
| 13 | MOTOR_EN_CMD | Q2 gate (100 Ω) | high = motors allowed |
| 35 | KILL | kill switch sense | input only; high = kill pressed or unplugged |
| 18 | TMC_TX | both TMC2209 PDN_UART via 1 k | UART1 TX |
| 19 | TMC_UART | both TMC2209 PDN_UART | UART1 RX |
| 17 | SERVO_TX | U4 (to bus) | UART2 TX |
| 16 | SERVO_RX | U4 (from bus) | UART2 RX |
| 4 | SERVO_DIR | U4 direction | UART2 RTS: high = sending |
| 21 / 22 | SDA / SCL | GY-521, J11 | default I2C |
| 14 | IMU_INT | GY-521 INT | data-ready interrupt |
| 34 | VBAT_SENSE | 100 k / 22 k divider | input only ADC; 12.6 V reads 2.27 V |
| 36 (VP) | BTN1 | SW1, 10 k pull-up | input only |
| 39 (VN) | BTN2 | SW2, 10 k pull-up | input only |
| 23 | LED_STAT_IO | D2 blue LED via 330 Ω | |
| 2 | — | onboard LED | |
| 32, 5, 15, 12 | spare | J12 AUX header | 12 must be LOW at boot |
| VIN | +5V | from 5 V buck | |
| 3V3 | +3V3 | TMC VIO, U4, pull-ups, J11 | ESP32's own regulator |

## Connectors

| Ref | What plugs in | Pins (1 → n) |
|-----|---------------|--------------|
| J1 | Battery (XT60, switch pigtail inline) | 1 GND, 2 +BATT. **GUESS: board-side gender** |
| J3 | 7.4 V buck module (screw terminal) | 1 VIN+ (VBAT), 2 VIN−, 3 VOUT−, 4 VOUT+ (+7V4) |
| J4 | 5 V buck module | 1 IN+ (VBAT), 2 IN−, 3 OUT−, 4 OUT+ (+5V) |
| J5 | GY-521 (socket) | VCC(5V) GND SCL SDA XDA XCL AD0(GND) INT |
| J6 / J7 | Left / right NEMA17 | 2B 2A 1A 1B. **Check coil pairs with a multimeter** |
| J8 | Kill switch, normally closed | KILL, GND |
| J9 / J10 | Servo chains | GND, V+ (7.4 V), DATA. **GUESS: match your servo cable order** |
| J11 | Spare I2C (VL53L0X) | 3V3 GND SCL SDA |
| J12 | AUX | 5V 3V3 GND IO32 IO5 IO15 IO12 GND |

## How the tricky bits work

**Kill switch (fail-safe).** The TMC2209 EN pin is pulled HIGH (= motors off) by a 10 k resistor. Q2 can pull it LOW only when the ESP32 says yes (IO13 high) **and** the normally-closed kill switch is closed. Press the switch, cut the wire, or unplug it, and the motors stop even if the code crashes.

```
+3V3 ─10k─┬─ EN (both TMC2209)        IO13 ─100Ω─ Q2 gate (100k to GND)
          └─ Q2 drain                 Q2 source ─┬─ 10k ─ +3V3
                                                 ├─ IO35 (sense)
                                                 └─ J8 kill switch (NC) ─ GND
```

**Servo bus.** STS3215 servos talk on one shared data wire (half duplex, 1 Mbps). U4 has two buffers: one sends ESP32 TX onto the wire when IO4 is HIGH, the other passes the wire to ESP32 RX when IO4 is LOW. In Arduino: `Serial2.setPins(16, 17, -1, 4); Serial2.setMode(UART_MODE_RS485_HALF_DUPLEX);` so the UART flips IO4 for you.

**TMC2209 UART.** Both drivers share one wire. Their address comes from MS1/MS2: U2 (left) = 0, U3 (right) = 1. Use UART to set SpreadCycle, current and microsteps.

## Servo IDs and chains

| Chain | Port | Servos (ID) |
|-------|------|-------------|
| A | J9 | J1 base (1), J2 shoulder (2), J3 elbow (3) |
| B | J10 | J4 (4), J5 (5), J6 wrist (6), gripper (7) |

Each XH connector is rated about 3 A, so the 7 servos are split over two ports. Set IDs one servo at a time before chaining them (factory ID is 1 on all).
