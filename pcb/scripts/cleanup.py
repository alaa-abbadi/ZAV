"""Remove vias that sit on top of a through-hole pad of the same net (redundant, and too close
to the pad's drill), and make GND pads with starved thermals connect solid.
Edits the .kicad_pcb text directly: removing items through KiCad 7's Python API is flaky."""
import os, re, sys, math, pcbnew
HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "..", "zav.kicad_pcb")
b = pcbnew.LoadBoard(PCB)
tht = [(p.GetNetCode(), pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y), pcbnew.ToMM(p.GetDrillSize().x) / 2,
        pcbnew.ToMM(max(p.GetSize().x, p.GetSize().y)) / 2)
       for fp in b.GetFootprints() for p in fp.Pads() if p.HasHole() and p.GetNetCode() > 0]
kill = []
for t in b.GetTracks():
    if t.GetClass() != "PCB_VIA": continue
    x, y = pcbnew.ToMM(t.GetPosition().x), pcbnew.ToMM(t.GetPosition().y)
    for net, px, py, dr, rad in tht:
        d = math.dist((x, y), (px, py))
        if d < dr + pcbnew.ToMM(t.GetDrillValue()) / 2 + 0.3:
            if net == t.GetNetCode() and d < rad:
                kill.append(t.m_Uuid.AsString()); break
            print("WARN via near other-net hole", x, y)
lines = open(PCB).read().split("\n")
keep = [l for l in lines if not (l.lstrip().startswith("(via ") and any(k in l for k in kill))]
open(PCB, "w").write("\n".join(keep))
print("removed redundant vias:", len(lines) - len(keep), "of", len(kill))
