# cad/ — Mechanical design

Onshape is the source of truth. This folder keeps **exports** so the repo is useful without an Onshape account.

- `parts/` — single parts (motor mount, decks, arm links) as `.step` + `.stl`
- `assembly/` — full robot `.step`
- `exports/` — screenshots / drawings for the journal

Rules: always export STEP (editable) **and** STL (printable). Put the Onshape link here:

**Onshape document:** _link here_

Key numbers: NEMA17 hole pattern 31 mm, M3 · wheels 80–100 mm · heat-set inserts · layout top→bottom: arm, battery, PCB+IMU (centerline), motors.

**License:** CERN-OHL-P-2.0 (see `../LICENSE-HARDWARE`).
