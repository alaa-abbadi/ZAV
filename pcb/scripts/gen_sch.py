"""Generates pcb/zav.kicad_sch (+ zav.kicad_sym) from zav_design.py.
Every pin gets a net label, so wires are not needed: same label = same net."""
import os, sys, uuid, hashlib
sys.path.insert(0, os.path.dirname(__file__))
from zav_design import P
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..")
G = 2.54
def u(): return str(uuid.uuid4())
def snap(v): return round(v / 1.27) * 1.27
KIND = {"R": "R", "C": "C", "CP6": "C_Pol", "CP8": "C_Pol", "CP10": "C_Pol", "LED": "LED", "BTN": "Button",
        "XT60": "XT60", "FUSE": "Fuse", "TO220": "PMOS", "TO92": "NMOS", "SSOP8": "74LVC2G241",
        "STEPSTICK": "TMC2209_Module", "ESP30": "ESP32_DevKit_30pin"}
from zav_design import FP
FPKEY = {v: k for k, v in FP.items()}
syms = {}
def sym_for(p):
    key = FPKEY[p["fp"]]
    names = [(n, p["pins"][n][0]) for n in sorted(p["pins"], key=lambda x: int(x))]
    kind = KIND.get(key, "Conn_" + key)
    sig = kind + "|" + "|".join(f"{a}:{b}" for a, b in names)
    if sig not in syms:
        base = kind; i = 1
        while base in [s["name"] for s in syms.values()]:
            i += 1; base = f"{kind}_{i}"
        n = len(names)
        if key == "STEPSTICK":
            left = [x for x in names if int(x[0]) <= 8]; right = sorted([x for x in names if int(x[0]) > 8], key=lambda x: -int(x[0]))
        else:
            half = (n + 1) // 2; left, right = names[:half], names[half:]
        lw = max([len(b) for a, b in left] + [1]); rw = max([len(b) for a, b in right] + [1])
        w = max(5.08, snap((lw + rw) * 1.0 + 3) // 5.08 * 5.08 + 5.08)
        rows = max(len(left), len(right))
        top = snap((rows - 1) * G / 2)
        pins = []
        for i, (num, nm) in enumerate(left):
            pins.append((num, nm, -w / 2 - G, top - i * G, 0))
        for i, (num, nm) in enumerate(right):
            pins.append((num, nm, w / 2 + G, top - i * G, 180))
        syms[sig] = dict(name=base, w=w, top=top, rows=rows, pins=pins, small=(n <= 2))
    return syms[sig]

def lib_symbol(s, prefix=""):
    nm = prefix + s["name"]
    h = s["top"] + G * 0.75; bot = s["top"] - (s["rows"] - 1) * G - G * 0.75
    out = [f'  (symbol "{nm}" (in_bom yes) (on_board yes)',
           f'    (property "Reference" "U" (at 0 {h + 1.27:.2f} 0) (effects (font (size 1.27 1.27))))',
           f'    (property "Value" "{s["name"]}" (at 0 {bot - 1.27:.2f} 0) (effects (font (size 1.27 1.27))))',
           f'    (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))',
           f'    (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))',
           f'    (symbol "{s["name"]}_0_1"',
           f'      (rectangle (start {-s["w"]/2:.2f} {h:.2f}) (end {s["w"]/2:.2f} {bot:.2f}) (stroke (width 0.254) (type default)) (fill (type background)))',
           '    )', f'    (symbol "{s["name"]}_1_1"']
    for num, pn, x, y, a in s["pins"]:
        hide = " hide" if s["small"] else ""
        out.append(f'      (pin passive line (at {x:.2f} {y:.2f} {a}) (length 2.54){hide} (name "{pn}" (effects (font (size 1.0 1.0)))) (number "{num}" (effects (font (size 1.0 1.0)))))')
    out += ['    )', '  )']
    return "\n".join(out)

ROOT = "8a3c2f1e-5b6d-4c7a-9e0f-2a1b3c4d5e6f"
order = ["power", "mcu", "drive", "safety", "servo", "sensors", "ui", "exp"]
titles = {"power": "POWER", "mcu": "ESP32 (socketed)", "drive": "WHEEL DRIVE", "safety": "KILL SWITCH",
          "servo": "SERVO BUS", "sensors": "IMU", "ui": "BUTTONS + LED", "exp": "EXPANSION"}
NOTES = [
 "NOTES (v0.1 DRAFT, not checked on a bench yet)",
 "Power: XT60 -> F1 15 A fuse -> Q1 P-FET (reverse battery) -> VBAT 9.9-12.6 V.",
 "Main switch: inline in the battery lead (XT60 switch pigtail), rated 15 A or more.",
 "J3: off-board 7.4 V buck, 10 A class, feeds +7V4 servo rail. J4: off-board 5 V 3 A buck.",
 "TMC2209: one shared UART (IO18 TX via 1k, IO19 RX). U2 addr 0 (MS1 low), U3 addr 1 (MS1 high).",
 "Motor enable: EN high = off. Q2 pulls EN low only if IO13 high AND kill switch closed.",
 "Kill switch J8 is normally closed. Unplugged or pressed = motors off (fail safe).",
 "Servo bus: U4 74LVC2G241. IO4 high = transmit, low = receive (ESP32 UART RS485 half-duplex mode, RTS).",
 "Battery sense: VBAT x 22k/122k -> IO34 (12.6 V reads 2.27 V).",
 "GUESS: check ESP32 board pinout, TMC2209 module pin 4/5, servo connector order before ordering.",
]
items, labels, ncs, texts = [], [], [], []
x0, y0, colw, ymax = 25.4, 30.48, 0, 280
x, y = x0, y0
for g in order:
    comps = [p for p in P if p["grp"] == g]
    texts.append((x, y - 5.08, titles[g]))
    for p in comps:
        s = sym_for(p)
        maxlab = max([len(n[1] or "") for n in p["pins"].values()] + [4])
        hgt = (s["rows"] + 1) * G + 7.62
        width = s["w"] + 2 * G + 2 * (maxlab * 1.1 + 2)
        if y + hgt > ymax:
            x += colw + 10.16; y = y0; colw = 0
        cx = snap(x + width / 2); cy = snap(y + s["top"] + G)
        items.append((p, s, cx, cy))
        for num, pn, px, py, a in s["pins"]:
            ax, ay = cx + px, cy - py
            net = p["pins"][num][1]
            if net:
                ang, just = (180, "right") if a == 0 else (0, "left")
                labels.append((net, ax, ay, ang, just))
            else:
                ncs.append((ax, ay))
        y += hgt; colw = max(colw, width)
    y += 7.62
    if y > ymax - 20:
        x += colw + 10.16; y = y0; colw = 0

lines = [f'(kicad_sch (version 20230121) (generator eeschema)', f'  (uuid {ROOT})', '  (paper "A3")',
         '  (title_block (title "ZAV carrier board v1") (date "2026-12-06") (rev "0.1 DRAFT") (comment 1 "Generated by pcb/scripts/gen_sch.py from zav_design.py") (comment 2 "Net labels connect pins: same name = same net"))',
         '  (lib_symbols']
for s in syms.values():
    lines.append(lib_symbol(s, "zav:"))
lines.append('  )')
lines_notes = []
for i, t in enumerate(NOTES):
    lines_notes.append(f'  (text "{t}" (at 240.0 {30.48 + i * 3.81:.2f} 0) (effects (font (size 1.4 1.4)) (justify left bottom)) (uuid {u()}))')
for tx, ty, t in texts:
    lines.append(f'  (text "{t}" (at {tx:.2f} {ty:.2f} 0) (effects (font (size 2 2) bold) (justify left bottom)) (uuid {u()}))')
lines += lines_notes
for p, s, cx, cy in items:
    h = s["top"] + G * 0.75
    bot = s["top"] - (s["rows"] - 1) * G - G * 0.75
    val = p["value"].replace('"', "'")
    pinl = "\n".join(f'    (pin "{num}" (uuid {u()}))' for num, *_ in s["pins"])
    lines.append(f'''  (symbol (lib_id "zav:{s["name"]}") (at {cx:.2f} {cy:.2f} 0) (unit 1) (in_bom yes) (on_board yes) (dnp no)
    (uuid {u()})
    (property "Reference" "{p["ref"]}" (at {cx:.2f} {cy - h - 1.27:.2f} 0) (effects (font (size 1.27 1.27))))
    (property "Value" "{val}" (at {cx:.2f} {cy - bot + 1.9:.2f} 0) (effects (font (size 1.0 1.0))))
    (property "Footprint" "{p["fp"]}" (at {cx:.2f} {cy:.2f} 0) (effects (font (size 1.27 1.27)) hide))
    (property "Datasheet" "" (at {cx:.2f} {cy:.2f} 0) (effects (font (size 1.27 1.27)) hide))
{pinl}
    (instances (project "zav" (path "/{ROOT}" (reference "{p["ref"]}") (unit 1))))
  )''')
for net, lx, ly, a, j in labels:
    lines.append(f'  (label "{net}" (at {lx:.2f} {ly:.2f} {a}) (effects (font (size 1.0 1.0)) (justify {j} bottom)) (uuid {u()}))')
for nx, ny in ncs:
    lines.append(f'  (no_connect (at {nx:.2f} {ny:.2f}) (uuid {u()}))')
lines += ['  (sheet_instances (path "/" (page "1")))', ')']
open(os.path.join(OUT, "zav.kicad_sch"), "w").write("\n".join(lines) + "\n")
# standalone symbol library (same symbols) for editing
lib = ['(kicad_symbol_lib (version 20220914) (generator zav_gen)'] + [lib_symbol(s) for s in syms.values()] + [')']
open(os.path.join(OUT, "zav.kicad_sym"), "w").write("\n".join(lib) + "\n")
print("symbols", len(syms), "parts", len(items), "labels", len(labels), "max x", round(x + colw))
