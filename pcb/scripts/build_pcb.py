"""Builds pcb/zav.kicad_pcb from zav_design.py (placement only, routing is done by route.sh)."""
import os, sys, pcbnew
sys.path.insert(0, os.path.dirname(__file__))
from zav_design import P, HOLES, BOARD
HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "..", "zav.kicad_pcb")
LIBS = {"zav": os.path.join(HERE, "..", "zav.pretty")}
OX, OY = 150.0, 100.0
def kc(X, Y): return pcbnew.VECTOR2I(pcbnew.FromMM(OX + X), pcbnew.FromMM(OY - Y))
def lib(fp):
    l, n = fp.split(":")
    return LIBS.get(l, f"/usr/share/kicad/footprints/{l}.pretty"), n

b = pcbnew.BOARD()
nets = {}
def net(n):
    if n not in nets:
        ni = pcbnew.NETINFO_ITEM(b, n); b.Add(ni); nets[n] = ni
    return nets[n]
nc = 0
for p in P:
    path, name = lib(p["fp"])
    fp = pcbnew.FootprintLoad(path, name)
    assert fp, p["fp"]
    fp.SetReference(p["ref"]); fp.SetValue(p["value"][:40])
    fp.SetFPIDAsString(p["fp"])
    b.Add(fp)
    fp.SetOrientationDegrees(p["rot"])
    fp.SetPosition(kc(0, 0))
    # centre on courtyard (or pad bbox) so design coords are part centres
    bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox() if fp.GetCourtyard(pcbnew.F_CrtYd).OutlineCount() else fp.GetBoundingBox(False, False)
    if p["ref"] == "U1":
        c = fp.GetPosition()
    else:
        c = bb.GetCenter()
    off = fp.GetPosition() - c
    fp.SetPosition(kc(*p["pos"]) + off)
    for pad in fp.Pads():
        num = pad.GetNumber()
        if num in p["pins"]:
            n = p["pins"][num][1]
            pad.SetNet(net(n) if n else net(f"unconnected-({p['ref']}-{p['pins'][num][0]}-Pad{num})"))
        elif num == "":
            pass
        else:
            print("WARN unmapped pad", p["ref"], num)
for i, (x, y) in enumerate(HOLES):
    fp = pcbnew.FootprintLoad("/usr/share/kicad/footprints/MountingHole.pretty", "MountingHole_3.2mm_M3")
    fp.SetReference(f"H{i+1}"); fp.SetFPIDAsString("MountingHole:MountingHole_3.2mm_M3"); fp.SetPosition(kc(x, y)); b.Add(fp)
# outline with 2 mm corner radius
W, H, R = BOARD[0] / 2, BOARD[1] / 2, 2.0
def seg(a, c):
    s = pcbnew.PCB_SHAPE(b); s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts)
    s.SetStart(kc(*a)); s.SetEnd(kc(*c)); s.SetWidth(pcbnew.FromMM(0.1)); b.Add(s)
import math
def arc(ctr, start, end):
    cx, cy = ctr; a0 = math.atan2(start[1]-cy, start[0]-cx); a1 = math.atan2(end[1]-cy, end[0]-cx)
    da = (a1 - a0 + math.pi) % (2*math.pi) - math.pi; am = a0 + da/2
    mid = (cx + R*math.cos(am), cy + R*math.sin(am))
    s = pcbnew.PCB_SHAPE(b); s.SetShape(pcbnew.SHAPE_T_ARC); s.SetLayer(pcbnew.Edge_Cuts)
    s.SetArcGeometry(kc(*start), kc(*mid), kc(*end)); s.SetWidth(pcbnew.FromMM(0.1)); b.Add(s)
seg((-W + R, H), (W - R, H)); seg((W, H - R), (W, -H + R)); seg((W - R, -H), (-W + R, -H)); seg((-W, -H + R), (-W, H - R))
arc((W - R, H - R), (W - R, H), (W, H - R)); arc((W - R, -H + R), (W, -H + R), (W - R, -H))
arc((-W + R, -H + R), (-W + R, -H), (-W, -H + R)); arc((-W + R, H - R), (-W, H - R), (-W + R, H))
# silkscreen title
t = pcbnew.PCB_TEXT(b); t.SetText("ZAV carrier v1  github.com/alaa-abbadi/ZAV  X fwd ->"); t.SetLayer(pcbnew.B_SilkS)
t.SetPosition(kc(0, -38.5)); t.SetMirrored(True); t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(1.2), pcbnew.FromMM(1.2))); b.Add(t)
ds = b.GetDesignSettings()
ds.SetCopperLayerCount(2)
ds.m_TrackMinWidth = pcbnew.FromMM(0.2); ds.m_MinClearance = pcbnew.FromMM(0.2)
b.SetCopperLayerCount(2)
pcbnew.SaveBoard(PCB, b)

# overlap report (courtyards)
fps = list(b.GetFootprints())
bad = 0
for i, a in enumerate(fps):
    ba = a.GetBoundingBox(False, False)
    if not pcbnew.BOX2I(kc(-W, H), pcbnew.VECTOR2I(pcbnew.FromMM(2*W), pcbnew.FromMM(2*H))).Contains(ba.GetCenter()):
        print("OFFBOARD", a.GetReference())
    for c in fps[i+1:]:
        ca = a.GetCourtyard(pcbnew.F_CrtYd); cc = c.GetCourtyard(pcbnew.F_CrtYd)
        if ca.OutlineCount() and cc.OutlineCount():
            x = ca.BBox().Intersects(cc.BBox())
            if x:
                inter = pcbnew.SHAPE_POLY_SET(ca); inter.BooleanIntersection(cc, pcbnew.SHAPE_POLY_SET.PM_FAST)
                if inter.OutlineCount() and inter.Area() > 0:
                    bad += 1; print("OVERLAP", a.GetReference(), c.GetReference(), round(inter.Area()/1e12, 2), "mm2")
for a in fps:
    bb = a.GetCourtyard(pcbnew.F_CrtYd).BBox() if a.GetCourtyard(pcbnew.F_CrtYd).OutlineCount() else a.GetBoundingBox(False, False)
    x0 = pcbnew.ToMM(bb.GetLeft()) - OX; x1 = pcbnew.ToMM(bb.GetRight()) - OX
    y0 = OY - pcbnew.ToMM(bb.GetBottom()); y1 = OY - pcbnew.ToMM(bb.GetTop())
    if x0 < -W or x1 > W or y0 < -H or y1 > H: print("EDGE", a.GetReference(), round(x0,1), round(x1,1), round(y0,1), round(y1,1))
print("overlaps:", bad, "nets:", len(nets))
