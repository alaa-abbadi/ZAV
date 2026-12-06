#!/bin/sh
# render.sh OUT.png  -> top view of the board (silk, fab, courtyard, copper)
cd "$(dirname "$0")/.."
kicad-cli pcb export svg zav.kicad_pcb -o /tmp/zav_top.svg --layers F.Cu,B.Cu,F.SilkS,F.Fab,F.CrtYd,Edge.Cuts --page-size-mode 2 --exclude-drawing-sheet >/dev/null 2>&1
node "$(dirname "$0")/svg2png.js" /tmp/zav_top.svg "$1" ${2:-1400}
