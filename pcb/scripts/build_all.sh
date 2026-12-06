#!/bin/sh
# Regenerate everything from zav_design.py (needs KiCad 7+ with its Python module).
# WARNING: this overwrites zav.kicad_sch and zav.kicad_pcb, including any routing you did by hand.
set -e
cd "$(dirname "$0")"
python3 gen_footprints.py
python3 gen_sch.py
python3 build_pcb.py
python3 route.py pour
python3 set_netclasses.py
rm -f ../zav.kicad_prl
cd .. && kicad-cli sch export pdf zav.kicad_sch -o zav-schematic.pdf
