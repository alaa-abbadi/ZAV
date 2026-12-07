# pcb/ — ZAV carrier board v1 (KiCad)

**Status: DRAFT v0.2 (2026-12-07). Routed, DRC clean for copper. Not checked against real parts yet. Do not order until the checklist below is done.**

![routed board](../docs/images/pcb-v1-routed.png)

Red = top copper, blue = bottom copper, both sides are mostly GND pour.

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

## How it was routed (v0.2, by Claude, AI-assisted)
Routed with `scripts/route_all.sh`, a small home-made autorouter (`scripts/autoroute.py`). It works like a maze solver (A* search) on a 0.217 mm grid with two layers:
1. **Power first, wide**: battery path 2.5 mm, +7V4 servo rail 2.5 mm, VBAT 1.5 mm, motor coils 0.8 mm. A track is narrowed only where pins are too close (VBAT_F at Q1 is 1.5 mm).
2. **Signals** at 0.3 mm. Top layer prefers left-right runs, bottom prefers up-down, so they cross without fighting. Nets that fail get moved to the front and everything is re-routed (up to 8 passes).
3. **GND** is mostly the copper pour on both sides, tied together by 47 stitching vias. Pads the pour can't reach get a short GND track.
4. `cleanup.py` removes redundant vias, then the pours are filled and DRC runs.

Result: 402 track segments, 102 vias (47 are GND stitching), 0 unconnected, 0 clearance errors. Remaining DRC items are silkscreen text overlaps (cosmetic) and the intended ESP32-over-H2 overlap.

**Re-running `build_all.sh` or `route_all.sh` erases this routing and makes it again.** If you hand-edit tracks in KiCad, stop using the scripts for the board.

## Before export
1. Open `zav.kicad_pcb`, press **B** (refill zones), run DRC (Inspect, Design Rules Checker).
2. Tidy silkscreen labels that overlap (cosmetic).
3. Plot Gerbers + drill files into `gerbers/` (File, Fabrication Outputs).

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
