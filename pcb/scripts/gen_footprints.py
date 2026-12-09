"""Writes custom footprints into pcb/zav.pretty."""
import os, uuid
out = os.path.join(os.path.dirname(__file__), "..", "zav.pretty")
os.makedirs(out, exist_ok=True)
def u(): return str(uuid.uuid4())
pads = []
for i in range(15):
    y = -17.78 + i * 2.54
    for col, x in ((0, -12.7), (1, 12.7)):
        n = i + 1 + 15 * col
        shape = "rect" if n == 1 else "circle"
        pads.append(f'  (pad "{n}" thru_hole {shape} (at {x} {y:.2f}) (size 1.7 1.7) (drill 1.0) (layers "*.Cu" "*.Mask") (tstamp {u()}))')
        if col == 1:  # second row 22.86 mm from the left row, for narrow (0.9") boards; same pin number = same net
            pads.append(f'  (pad "{n}" thru_hole circle (at {x - 2.54:.2f} {y:.2f}) (size 1.7 1.7) (drill 1.0) (layers "*.Cu" "*.Mask") (tstamp {u()}))')
# module outline: 28.5 x 52 with antenna end at -Y (GUESS: measure your board)
body = [(-14.25, -30.5), (14.25, -30.5), (14.25, 21.5), (-14.25, 21.5)]
lines = []
for a, b in zip(body, body[1:] + body[:1]):
    lines.append(f'  (fp_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (stroke (width 0.12) (type solid)) (layer "F.SilkS") (tstamp {u()}))')
cy = [(-15, -31), (15, -31), (15, 22), (-15, 22)]
for a, b in zip(cy, cy[1:] + cy[:1]):
    lines.append(f'  (fp_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (stroke (width 0.05) (type solid)) (layer "F.CrtYd") (tstamp {u()}))')
txt = f'''(footprint "ESP32_DevKit_30pin_W25.4mm" (version 20221018) (generator pcbnew)
  (layer "F.Cu")
  (descr "Plain ESP32 DevKit (DOIT V1 style), 2x15 pins, rows 25.4 mm apart, plus a second right-hand row at 22.86 mm for narrow boards. Solder the socket into whichever row fits.")
  (attr through_hole)
  (fp_text reference "REF**" (at 0 -26) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))) (tstamp {u()}))
  (fp_text value "ESP32_DevKit_30pin" (at 0 0) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))) (tstamp {u()}))
  (fp_text user "ANTENNA" (at 0 -28) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))) (tstamp {u()}))
  (fp_text user "USB" (at 0 19.5) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))) (tstamp {u()}))
{chr(10).join(lines)}
{chr(10).join(pads)}
)
'''
open(os.path.join(out, "ESP32_DevKit_30pin_W25.4mm.kicad_mod"), "w").write(txt)
print("ok")
