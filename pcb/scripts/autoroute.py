"""Small 2-layer grid maze router (A*) for zav.kicad_pcb.
Why: so the board can be routed from a script. It is simple, not smart:
power nets first with wide tracks, then signals, then GND. Check the result by eye.
Usage (route_all.sh runs these in order):
  python3 autoroute.py signals [NET ...]     route every net except GND; listed nets go first
  python3 autoroute.py gnd [REF.PAD ...]     add GND tracks for pads the pour can't reach, plus stitching vias"""
import os, sys, math, heapq
import numpy as np
import pcbnew
sys.path.insert(0, os.path.dirname(__file__))
from zav_design import HIGH_CURRENT

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "..", "zav.kicad_pcb")
G = 0.65 / 3             # grid pitch, mm (1/3 of the SSOP pin pitch so U4 pins sit on the grid)
CLR = 0.22               # copper clearance, mm (fine for JLCPCB/PCBWay)
EDGE = 0.6               # keep copper this far from the board edge
VIA_D, VIA_DRILL = 0.8, 0.4
VIA_COST, TURN_COST = 25.0, 0.4

b = pcbnew.LoadBoard(PCB)
FPS = list(b.GetFootprints())          # grab lists first: KiCad 7 swig wrappers get flaky after edits
PADS = [(fp.GetReference(), p) for fp in FPS for p in fp.Pads()]
NETS = dict(b.GetNetsByNetcode())
# Needs a fresh board without tracks or zones: run build_pcb.py first.
# (Removing zones from Python breaks KiCad 7's swig wrappers, so we don't try.)
assert b.GetAreaCount() == 0 and (sys.argv[1] == "gnd" or b.Tracks().size() == 0), "run build_pcb.py first"
from zav_design import BOARD
X0, Y0 = 150.0 - BOARD[0] / 2, 100.0 - BOARD[1] / 2   # board is centred on (150, 100) in KiCad coords
_u4 = [p for r, p in PADS if r == "U4" and p.GetNumber() == "1"][0].GetPosition()
X0 -= G - (pcbnew.ToMM(_u4.x) - X0) % G; Y0 -= G - (pcbnew.ToMM(_u4.y) - Y0) % G   # align grid to U4 pins
NX = int(round(BOARD[0] / G)) + 3
NY = int(round(BOARD[1] / G)) + 3
def to_cell(xmm, ymm): return int(round((xmm - X0) / G)), int(round((ymm - Y0) / G))
def to_mm(ix, iy): return X0 + ix * G, Y0 + iy * G

WIDTHS = sorted(set([0.3, 0.5, 0.8, 1.0, 1.5, 2.5]))

# blocking maps per (track width class) per layer: 0 free, >0 owned by net code, -1 blocked
maps = {w: np.zeros((2, NX, NY), dtype=np.int32) for w in WIDTHS}

def stamp(layer_list, cx, cy, rad_mm, net, rect=None):
    """Mark copper of `net` (dilated per width class) at circle (cx,cy,rad) or rect (x0,y0,x1,y1)."""
    for w, m in maps.items():
        d = w / 2 + CLR
        if rect:
            x0, y0, x1, y1 = rect
            i0, j0 = to_cell(x0 - d, y0 - d); i1, j1 = to_cell(x1 + d, y1 + d)
            i0, j0 = max(i0, 0), max(j0, 0); i1, j1 = min(i1, NX - 1), min(j1, NY - 1)
            sl = (slice(i0, i1 + 1), slice(j0, j1 + 1)); mask = None
        else:
            r = rad_mm + d
            i0, j0 = to_cell(cx - r, cy - r); i1, j1 = to_cell(cx + r, cy + r)
            i0, j0 = max(i0, 0), max(j0, 0); i1, j1 = min(i1, NX - 1), min(j1, NY - 1)
            if i1 < i0 or j1 < j0: continue
            xs = X0 + np.arange(i0, i1 + 1) * G; ys = Y0 + np.arange(j0, j1 + 1) * G
            mask = ((xs[:, None] - cx) ** 2 + (ys[None, :] - cy) ** 2) <= r * r
            sl = (slice(i0, i1 + 1), slice(j0, j1 + 1))
        for L in layer_list:
            sub = m[L][sl]
            sel = np.ones_like(sub, dtype=bool) if mask is None else mask
            if net is None:
                sub[sel] = -1
            else:
                free = sel & (sub == 0); other = sel & (sub != 0) & (sub != net)
                sub[free] = net; sub[other] = -1

# board edge keepout
for w, m in maps.items():
    k = int(math.ceil((EDGE + w / 2) / G)) + 1
    m[:, :k, :] = -1; m[:, -k:, :] = -1; m[:, :, :k] = -1; m[:, :, -k:] = -1

# pads
pads_by_net = {}
PADCELLS = {}
for fpref, p in PADS:
    if True:
        layers = []
        if p.IsOnLayer(pcbnew.F_Cu): layers.append(0)
        if p.IsOnLayer(pcbnew.B_Cu): layers.append(1)
        code = p.GetNetCode()
        net = code if code > 0 else None
        pos = p.GetPosition(); cx, cy = pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y)
        pb = p.GetBoundingBox()
        if p.GetShape() == pcbnew.PAD_SHAPE_CIRCLE:
            stamp(layers or [0, 1], cx, cy, pcbnew.ToMM(p.GetSize().x) / 2, net)
        else:
            stamp(layers or [0, 1], 0, 0, 0, net, rect=(pcbnew.ToMM(pb.GetLeft()), pcbnew.ToMM(pb.GetTop()), pcbnew.ToMM(pb.GetRight()), pcbnew.ToMM(pb.GetBottom())))
        if p.HasHole() and not layers:  # NPTH mounting hole: block a ring for screw heads
            stamp([0, 1], cx, cy, pcbnew.ToMM(p.GetDrillSize().x) / 2 + 1.2, None)
        if net:
            i0, j0 = to_cell(pcbnew.ToMM(pb.GetLeft()) + 0.1, pcbnew.ToMM(pb.GetTop()) + 0.1)
            i1, j1 = to_cell(pcbnew.ToMM(pb.GetRight()) - 0.1, pcbnew.ToMM(pb.GetBottom()) - 0.1)
            cells = set()
            ci, cj = to_cell(cx, cy)
            for L in layers:
                cells.add((L, ci, cj))
                for i in range(i0, i1 + 1):
                    for j in range(j0, j1 + 1):
                        x, y = to_mm(i, j)
                        if p.HitTest(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))):
                            cells.add((L, i, j))
            PADCELLS.setdefault(code, set()).update(cells)
            pads_by_net.setdefault(code, []).append(dict(ref=f"{fpref}.{p.GetNumber()}", c=(cx, cy), cells=cells, layers=layers))

DIRS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
vmap_w = min(w for w in WIDTHS if w / 2 + CLR >= VIA_D / 2 + CLR - 1e-9)

def astar(net, w, src, dst, goal_xy):
    m = maps[w]; vm = maps[max(w, vmap_w)]
    mine = src | PADCELLS.get(net, set())
    gx, gy = goal_xy
    def h(i, j):
        dx, dy = abs(i - gx), abs(j - gy); return (max(dx, dy) - min(dx, dy)) + 1.414 * min(dx, dy)
    def ok(L, i, j):
        if (L, i, j) in mine: return True
        if not (0 <= i < NX and 0 <= j < NY): return False
        v = m[L, i, j]; return v == 0 or v == net
    openq = []; best = {}; prev = {}
    for s in src:
        L, i, j = s
        st = (L, i, j, -1)
        best[st] = 0.0; heapq.heappush(openq, (h(i, j), 0.0, st))
    n = 0
    while openq:
        f, g, st = heapq.heappop(openq)
        if g > best.get(st, 1e18): continue
        L, i, j, d = st
        if (L, i, j) in dst:
            path = [(L, i, j)]; cur = st
            while cur in prev:
                cur = prev[cur]; path.append(cur[:3])
            return path[::-1]
        n += 1
        if n > 1500000: return None
        for k, (di, dj, c) in enumerate(DIRS):
            ni, nj = i + di, j + dj
            if not ok(L, ni, nj): continue
            if di and dj and not (ok(L, i + di, j) or ok(L, i, j + dj)): continue
            wrong = (L == 0 and di == 0) or (L == 1 and dj == 0)   # top prefers X runs, bottom prefers Y runs
            ng = g + c + (TURN_COST if d not in (-1, k) else 0) + (0.5 if wrong else 0)
            nst = (L, ni, nj, k)
            if ng < best.get(nst, 1e18):
                best[nst] = ng; prev[nst] = st; heapq.heappush(openq, (ng + h(ni, nj), ng, nst))
        # via
        if (lambda v0, v1: (v0 == 0 or v0 == net) and (v1 == 0 or v1 == net))(vm[0, i, j], vm[1, i, j]):
            nst = (1 - L, i, j, -1); ng = g + VIA_COST
            if ng < best.get(nst, 1e18):
                best[nst] = ng; prev[nst] = st; heapq.heappush(openq, (ng + h(i, j), ng, nst))
    return None

def commit(net, w, path):
    ni = NETS[net]
    tree_cells = set()
    # simplify into straight runs
    runs = []; start = path[0]
    for a, c, d in zip(path, path[1:], path[2:]):
        if a[0] != c[0] or c[0] != d[0] or (c[1] - a[1], c[2] - a[2]) != (d[1] - c[1], d[2] - c[2]):
            runs.append((start, c)); start = c
    runs.append((start, path[-1]))
    for a, c in runs:
        if a[0] != c[0]:  # via
            x, y = to_mm(a[1], a[2])
            v = pcbnew.PCB_VIA(b); v.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
            vd = max(VIA_D, min(w, 1.2)); v.SetWidth(pcbnew.FromMM(vd)); v.SetDrill(pcbnew.FromMM(max(VIA_DRILL, vd / 2)))
            v.SetNet(ni); b.Add(v)
            stamp([0, 1], x, y, vd / 2, net)
            continue
        x1, y1 = to_mm(a[1], a[2]); x2, y2 = to_mm(c[1], c[2])
        if (x1, y1) != (x2, y2):
            t = pcbnew.PCB_TRACK(b); t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
            t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2))); t.SetWidth(pcbnew.FromMM(w))
            t.SetLayer(pcbnew.F_Cu if a[0] == 0 else pcbnew.B_Cu); t.SetNet(ni); b.Add(t)
    for L, i, j in path:
        x, y = to_mm(i, j); stamp([L], x, y, w / 2, net); tree_cells.add((L, i, j))
    return tree_cells

def widths_for(name):
    w0 = HIGH_CURRENT.get(name, 0.3)
    return [w for w in sorted(WIDTHS, reverse=True) if w <= w0] or [0.3]

names = {code: n.GetNetname() for code, n in NETS.items()}
gnd = next(c for c, nm in names.items() if nm == "GND")

# existing copper (from an earlier pass) blocks other nets
existing = {}
GND_VIAS_AT_LOAD = False
if b.Tracks().size():
    for t in list(b.GetTracks()):
        code = t.GetNetCode()
        if t.GetClass() == "PCB_VIA":
            x, y = pcbnew.ToMM(t.GetPosition().x), pcbnew.ToMM(t.GetPosition().y)
            stamp([0, 1], x, y, pcbnew.ToMM(t.GetWidth()) / 2, code)
            ci = to_cell(x, y); existing.setdefault(code, set()).update({(0,) + ci, (1,) + ci})
            if code == gnd: GND_VIAS_AT_LOAD = True
        else:
            L = 0 if t.GetLayer() == pcbnew.F_Cu else 1
            x1, y1 = pcbnew.ToMM(t.GetStart().x), pcbnew.ToMM(t.GetStart().y)
            x2, y2 = pcbnew.ToMM(t.GetEnd().x), pcbnew.ToMM(t.GetEnd().y)
            n = max(1, int(math.dist((x1, y1), (x2, y2)) / G))
            for q in range(n + 1):
                x, y = x1 + (x2 - x1) * q / n, y1 + (y2 - y1) * q / n
                stamp([L], x, y, pcbnew.ToMM(t.GetWidth()) / 2, code)
                existing.setdefault(code, set()).add((L,) + to_cell(x, y))

def route_net(code, pads, tree, tree_pts, failed, grow=True):
    name = names[code]
    todo = list(pads)
    while todo:
        k = min(range(len(todo)), key=lambda q: min(math.dist(todo[q]["c"], t) for t in tree_pts))
        pd = todo.pop(k)
        near = min(tree_pts, key=lambda t: math.dist(pd["c"], t))
        goal = to_cell(*near)
        done = False
        for w in widths_for(name):
            path = astar(code, w, pd["cells"], tree, goal)
            if path:
                newc = commit(code, w, path) | pd["cells"]
                if grow:
                    tree |= newc; tree_pts.append(pd["c"]); tree_pts += [to_mm(i, j) for L, i, j in path[::8]]
                done = True
                if w < HIGH_CURRENT.get(name, 0.3): print(f"  {name} {pd['ref']}: narrowed to {w} mm")
                break
        if not done:
            failed.append(name)
            if grow: tree |= pd["cells"]; tree_pts.append(pd["c"])

mode = sys.argv[1]
failed = []
if mode == "signals":
    first = sys.argv[2:]
    prio = first + ["VBAT_RAW", "VBAT_F", "+7V4", "VBAT", "ML_1A", "ML_1B", "ML_2A", "ML_2B", "MR_1A", "MR_1B", "MR_2A", "MR_2B", "+5V", "+3V3"]
    order = []
    for n in prio:
        for c, nm in names.items():
            if nm == n and c not in order: order.append(c)
    order += sorted([c for c in pads_by_net if c not in order and c != gnd], key=lambda c: len(pads_by_net[c]))
    for code in order:
        pads = pads_by_net.get(code, [])
        if len(pads) < 2: continue
        route_net(code, pads[1:], set(pads[0]["cells"]), [pads[0]["c"]], failed)
elif mode == "gnd":
    want = set(sys.argv[2:])
    pads = pads_by_net[gnd]
    lonely = [p for p in pads if p["ref"] in want]
    tree = set(existing.get(gnd, set())); pts = []
    for p in pads:
        if p["ref"] not in want: tree |= p["cells"]; pts.append(p["c"])
    route_net(gnd, lonely, tree, pts, failed, grow=False)   # each lonely pad must reach pour-connected copper
    # stitching vias tie the top and bottom GND pours together
    vm = maps[1.0]; nv = 0
    have_vias = GND_VIAS_AT_LOAD
    for X in ([] if have_vias else [float(v) for v in np.arange(-44, 45, 8.0)]):
        for Y in [float(v) for v in np.arange(-34, 35, 8.0)]:
            i, j = to_cell(150 + X, 100 - Y)
            if vm[0, i, j] in (0, gnd) and vm[1, i, j] in (0, gnd):
                v = pcbnew.PCB_VIA(b); v.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(150 + X), pcbnew.FromMM(100 - Y)))
                v.SetWidth(pcbnew.FromMM(VIA_D)); v.SetDrill(pcbnew.FromMM(VIA_DRILL)); v.SetNet(NETS[gnd]); b.Add(v)
                stamp([0, 1], 150 + X, 100 - Y, VIA_D / 2, gnd); nv += 1
    print("stitching vias:", nv)
pcbnew.SaveBoard(PCB, b)
print("FAILED:", " ".join(sorted(set(failed))))
