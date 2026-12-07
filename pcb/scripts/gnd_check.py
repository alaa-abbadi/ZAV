"""Pour GND on a copy of the board in memory and print GND pads the pour can't reach."""
import os, re, sys, pcbnew
sys.path.insert(0, os.path.dirname(__file__))
from zav_design import BOARD
HERE = os.path.dirname(os.path.abspath(__file__))
b = pcbnew.LoadBoard(os.path.join(HERE, "..", "zav.kicad_pcb"))
W, H = BOARD[0] / 2, BOARD[1] / 2
for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
    z = pcbnew.ZONE(b); z.SetLayer(layer); z.SetNet(b.FindNet("GND"))
    ol = z.Outline(); ol.NewOutline()
    for x, y in ((-W, H), (W, H), (W, -H), (-W, -H)):
        ol.Append(pcbnew.FromMM(150 + x), pcbnew.FromMM(100 - y))
    z.SetLocalClearance(pcbnew.FromMM(0.4)); z.SetMinThickness(pcbnew.FromMM(0.25))
    z.SetThermalReliefGap(pcbnew.FromMM(0.4)); z.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.6))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    b.Add(z)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.WriteDRCReport(b, "/tmp/gnd_check.txt", pcbnew.EDA_UNITS_MILLIMETRES, True)
txt = open("/tmp/gnd_check.txt").read()
pads = set(re.findall(r"(?i)pad (\S+) \[GND\] of (\S+)", txt))
print(" ".join(f"{ref}.{num}" for num, ref in sorted(pads)))
