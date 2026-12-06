# ZAV design notes

## Model references

- `main.kcl`: folded home. `reachPose.kcl`: forward reach. Both use the same chassis, arm and component files. All dimensions are millimeters. World +X is forward, +Z up, and the axle runs along Y at Z = 30 mm. `chassisDatums.kcl` and `armDatums.kcl` expose shared dimensions and pose angles. Adjust function-backed sketches through named KCL dimensions rather than the point-and-click sketch editor.
- NEMA 17 local +Z is along the shaft, with its mounting face at Z = 0. The 24 mm shaft projection includes the 2 mm pilot boss. Motor bores are Ø2.5 × 4.5 mm tap-drill references for M3; printed insert seats are nominal Ø4.2 × 5 mm where specified. Flat depth 0.5 mm and length 15 mm are provisional. Wheel hub depth 16.6 mm leaves 0.6 mm nominal axial reserve. Test this fit with the chosen motor and printer.
- The 70 × 48 × 5 mm bracket foot has four Ø3.4 deck clearances on a 59 × 31 mm pattern. The face has a 22.6 mm teardrop pilot clearance and nominal M3 head counterbores. Check actual engagement before selecting motor screws. Bottom deck has integral lower risers; the four 40 mm purchased standoffs connect the middle and top decks.
- Arm joints and gripper are posed solids, not validated motion constraints. The forward pose shows about 237 mm horizontal fingertip reach from J1. That is not a certification of the complete 250 mm swept envelope. Servo shells, horns and mounts remain prototype references. Exact screw access, cable routing, snap retention and gripper travel have not been verified.

## Shroud FDM screen

Screened the shroud alone in +Z, at 0.2 mm sampled layers and 45° threshold. Mesh integrity, sampled walls/gaps, overhangs, ideal contact and layer islands checked. Minimum sampled wall 2.80 mm against a 2.40 mm target, minimum sampled gap 2.79 mm, ideal contact 1,182 mm². No islands detected in 506 layers. Sixteen overhang regions include vent roofs, wheel windows and snap tabs. This is not a continuous thickness check, printer fit, adhesion or support-free result. No printer envelope or acceptable gap/contact limits were supplied. Verify bridging and snap behavior with a slicer and coupons before committing to the whole shell.

## Balance

See `MASS.md`. The chassis is laterally mirrored, but the arm's servo placements do not guarantee that its lateral CG is exactly centered. Neither model pose is trimmed exactly over the axle. Center of gravity shifts with pose, hardware and payload; these are upright, unloaded static estimates, not a stability simulation.

## 2026-12-06 changes (Claude)

Backup of the previous version: `../zav-backup-before-claude-2026-12-06`.

- Wheels 90 → 100 mm (`wheelRadius = 50mm`).
- Motors and brackets now hang UNDER the bottom deck (brackets mirrored). Axle is 35 mm below the deck top, so wheels are clearly the lowest point.
- `middleZ` 57 → 25 mm (that gap no longer holds motors). Shroud height follows `topZ`; wheel windows cut to 22 mm.
- Bracket insert bosses moved to the top face of the bottom deck.
- Ground clearance at 15° lean (100 mm wheels): bracket bottom 17 mm, motor corner 25 mm, crash bar tip 52 mm. The old layout's crash bars touched the ground at about 5°. The crash bars now touch first at about 43°.
- Estimated CG above axle: about 101 mm home, about 91 mm forward reach (was 77 mm). Total about 1.91 kg; arm + gripper about 478 g.
- Arm lateral balance: J2, J3 and the wrist housing sit about 22 mm off the centre plane (−, +, −). The net is about −0.6 mm for the whole robot. Not changed.
- Still open: IMU is at x = −61 mm; it should move near x = 0 (over the axle) when the PCB layout allows.

- Colours: glossy dark blue frame (decks, brackets, arm links), glossy black servos/motors/wheels/jaws, glossy white shroud and servo horns. Palette lives in chassisDatums.kcl (navy, glossBlack, glossWhite, gloss = roughness 12).

## 2026-12-06 evening (Claude)

- PCB now centred over the axle (`pcbCenter = 0`). The ESP32 devkit and MPU6050 plug into the PCB; the IMU is at the board centre, directly above the axle on the centre line. Removed the separate ESP strap bridge and IMU pad from the middle deck.
- PCB interface: 100 x 80 mm, 4x M3 at (±42, ±36), 7 mm bosses with heat-set inserts, ≤ 5 mm bottom-side parts, ≤ 30 mm top-side parts.
- Print bed check (from the STEP): biggest part is the bottom deck with crash bars, 210 x 100 x 30 mm, so it needs a bed of 220 mm or more. Shroud 166 x 105 x 75. Every other part is under 150 mm.
- Still open: horn-to-link fastening is a reference only. Finalise it after the servos arrive and the horns are measured.
- PCB thread confirmed the interface. ESP32 module body spans x -40 to +12 (espCenter -14), USB toward -X. Tallest top parts: TMC2209 + heatsinks, 25 mm at (+30, ±24); clears the top deck by about 6 mm. Fit the (-42, +36) PCB screw before plugging in the ESP32. Servo ports are on the -Y edge, XT60 and motor plugs on the +X edge (wire slot at x = +66).
