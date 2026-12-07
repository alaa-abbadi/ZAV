"""Autoroute pcb/zav.kicad_pcb with Freerouting, then pour GND and run DRC.
Usage: python3 route.py export   -> /tmp/zav.dsn for Freerouting (power nets get wide-track classes)
       python3 route.py import   -> read /tmp/zav.ses, pour GND, DRC
       python3 route.py pour     -> pour GND + DRC only (no routing)"""
import os, re, sys, pcbnew
sys.path.insert(0, os.path.dirname(__file__))
from zav_design import HIGH_CURRENT, BOARD
HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "..", "zav.kicad_pcb")
DSN, SES = "/tmp/zav.dsn", "/tmp/zav.ses"
OX, OY = 150.0, 100.0
def kc(X, Y): return pcbnew.VECTOR2I(pcbnew.FromMM(OX + X), pcbnew.FromMM(OY - Y))
b = pcbnew.LoadBoard(PCB)
if sys.argv[1] == "export":
    pcbnew.ExportSpecctraDSN(b, DSN)
    d = open(DSN).read()
    # default rule 0.3 mm track / 0.25 mm clearance, power classes wider
    d = re.sub(r"\(width \d+(\.\d+)?\)", "(width 300)", d, count=0)
    d = re.sub(r"\(clearance \d+(\.\d+)?\)", "(clearance 250)", d)
    groups = {}
    for n, w in HIGH_CURRENT.items():
        groups.setdefault(w, []).append(n)
    cls = ""
    for w, ns in groups.items():
        q = " ".join(f'"{n}"' if not re.match(r"^\w+$", n) else n for n in ns)
        cls += f'    (class pwr{int(w*1000)} {q}\n      (circuit (use_via Via[0-1]_800:400_um))\n      (rule (width {int(w*1000)}) (clearance 300))\n    )\n'
        for n in ns:  # remove from default class
            for form in (f'"{n}"', n):
                d = re.sub(r'(\(class kicad_default[^()]*?)\s' + re.escape(form) + r'(?=[\s)])', r'\1', d)
    d = d.replace("    (class kicad_default", cls + "    (class kicad_default", 1)
    open(DSN, "w").write(d)
    print("wrote", DSN)
else:
    if sys.argv[1] == "import":
        print("import", pcbnew.ImportSpecctraSES(b, SES))
    W, H = BOARD[0] / 2, BOARD[1] / 2
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(b); z.SetLayer(layer); z.SetNet(b.FindNet("GND"))
        ol = z.Outline(); ol.NewOutline()
        for x, y in ((-W, H), (W, H), (W, -H), (-W, -H)):
            ol.Append(kc(x, y).x, kc(x, y).y)
        z.SetLocalClearance(pcbnew.FromMM(0.4)); z.SetMinThickness(pcbnew.FromMM(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(pcbnew.FromMM(0.4)); z.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.6))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        b.Add(z)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    # pads whose thermal relief ends up with a single spoke: connect them solid instead
    pcbnew.WriteDRCReport(b, "/tmp/zav_drc_pre.txt", pcbnew.EDA_UNITS_MILLIMETRES, True)
    starved = re.findall(r"\[starved_thermal\].*?\n.*?\n.*?\n\s*@\([^)]*\): PTH pad (\S+) \[\S+\] of (\S+)", open("/tmp/zav_drc_pre.txt").read())
    if starved:
        for num, ref in starved:
            for p in b.FindFootprintByReference(ref).Pads():
                if p.GetNumber() == num: p.SetZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
        print("solid zone connection:", starved)
        pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(PCB, b)
    pcbnew.WriteDRCReport(b, os.path.join(HERE, "..", "drc_report.txt"), pcbnew.EDA_UNITS_MILLIMETRES, True)
    print(open(os.path.join(HERE, "..", "drc_report.txt")).read()[:3000])
