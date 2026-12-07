#!/bin/sh
# Full routing run: fresh board -> signals (with retries) -> GND fixes -> pours + DRC.
# WARNING: overwrites zav.kicad_pcb, including any hand routing.
set -e
export PYTHONHASHSEED=0
cd "$(dirname "$0")"
python3 build_pcb.py
FIRST=""
for i in 1 2 3 4 5 6 7 8; do
  python3 build_pcb.py >/dev/null
  OUT=$(python3 autoroute.py signals $FIRST 2>/dev/null | grep '^FAILED:' | sed 's/^FAILED: *//')
  echo "pass $i failed: [$OUT]"
  [ -z "$OUT" ] && break
  FIRST="$OUT $FIRST"
done
for i in 1 2 3; do
  LONELY=$(python3 gnd_check.py 2>/dev/null | tail -1)
  echo "GND pads needing a track: [$LONELY]"
  [ -z "$LONELY" ] && [ $i -gt 1 ] && break
  python3 autoroute.py gnd $LONELY 2>/dev/null | tail -2
done
python3 cleanup.py 2>/dev/null | tail -1
python3 route.py pour 2>/dev/null | grep "Found"
python3 set_netclasses.py
rm -f ../zav.kicad_prl
