# pcb/ — ZAV carrier board v1 (KiCad)

**Status: DRAFT v0.1 (2026-12-06). Schematic done, parts placed, GND pours done. NOT routed yet. Do not order.**

![placement](../docs/images/pcb-v1-placement.png)

## Files
| File | What |
|------|------|
| `zav.kicad_pro` / `.kicad_sch` / `.kicad_pcb` | KiCad project (made with KiCad 7, opens in 8/9) |
| `zav-schematic.pdf` | Schematic to read without KiCad |
| `zav.kicad_sym`, `zav.pretty/` | Project symbols + ESP32 30-pin footprint |
| `scripts/zav_design.py` | **Single source of truth**: every part, pin, net and position |
| `scripts/build_all.sh` | Regenerates schematic + board from `zav_design.py` (overwrites hand edits!) |
| `drc_report.txt` | Last DRC run |

The schematic uses **net labels instead of wires**: two pins with the same label name are connected. Same idea as group-chat names: everyone named `SDA` is in the same chat.

## Mechanical (agreed with the body CAD)
- 100 × 80 mm, 2 mm corners, origin = board centre, directly above the wheel axle. X forward, Y left.
- 4× M3 holes at (±42, ±36), 7 mm printed bosses.
- GY-521 at the centre (0, 0), axes aligned. ESP32 at (−18.5, +24), USB toward the −X edge.
- XT60 and motor plugs on the +X edge (toward the wire slot at x = +66).
- Nothing on the bottom side. Tallest top part is the TMC2209 + heatsink (< 30 mm).
- The ESP32 sits above the H2 screw head: unplug the ESP32 before screwing that corner.

## Next step: routing
1. Open `zav.kicad_pcb` in KiCad. You'll see thin "ratsnest" lines = connections still to draw.
2. Route by hand (good practice) or install the **Freerouting** plugin from the KiCad Plugin Manager and autoroute, then fix by hand.
3. Use the net classes already set: `BigPower` 2.5 mm (battery, 7.4 V), `Power` 1.0 mm (VBAT, GND, 5 V, motor coils), Default 0.3 mm.
4. Re-fill zones (B), run DRC, then export Gerbers to `gerbers/`.

## Check before ordering (GUESSES)
- [ ] **ESP32 board**: is yours the 30-pin DOIT layout with rows 25.4 mm apart? Measure. A 38-pin board needs a new footprint.
- [ ] **TMC2209 module** pins 4 and 5 (UART/PDN): both are tied to the UART line. Check your module's pinout.
- [ ] **Servo plug**: STS3215 3-pin order (GND / V+ / DATA) and whether JST-XH fits the servo cable. Wrong order can kill a servo.
- [ ] **XT60 gender** on the board vs your battery.
- [ ] **Q1 IRF4905**: gets warm at 10 A peaks (≈2 W). Fine for short peaks; add a small clip-on heatsink if it runs hot.
- [ ] Servo stall current (~2.7 A each, from memory) and buck module ratings: check datasheets.
- [ ] Motor coil pairs on J6/J7 with a multimeter.
- [ ] Print the board 1:1 on paper and lay the real parts on it.
- [ ] Breadboard test the kill-switch circuit and servo bus before ordering (one evening).

**License:** CERN-OHL-P-2.0 (see `../LICENSE-HARDWARE`).
