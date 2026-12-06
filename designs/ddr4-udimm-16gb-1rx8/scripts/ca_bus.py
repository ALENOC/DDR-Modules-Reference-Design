"""Command/address bus of the 16 GB card, built around the periodic hop of
ca_cell.py.

The grid router (route.py) leaves the data lanes, the supplies and a first
command/address routing. This script removes the command/address copper and
VPP/VREFCA, and builds the bus again:

  1. the hop template (ca-cell.json) between neighbouring packages, U1..U4 and
     U6..U9: every hop of every net is the same copper, so the hops match;
  2. U4 to U6 on the layer of the hop, the same path for every DRAM group;
  3. U9 to the VTT termination resistors (CK0 to its 36 ohm pair);
  4. contacts to U1, matched in delay to CK0 and corrected for the hop residue
     (the skew after k hops is k times the residue of one hop, so the contact
     to U1 run of each net is shifted by -3.5 hops of residue, which leaves
     +-3.5 at U1 and U9); once that is met, each target moves again by what
     centres the skew with the DRAM loading (fly-by model of si_flyby.py);
  5. VPP and VREFCA as trees.

Routing is octilinear (45 degree bends only, at least 0.3 mm of straight
track between two bends) with common/tools/ddrgen/astar_oct.c.

usage: ca_bus.py [BOARD_IN] [BOARD_OUT]
"""

import json
import math
import os
import sys

import numpy as np
import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "common", "tools"))

import design as D  # noqa: E402
import gen_pcb as G  # noqa: E402
import route as R  # noqa: E402
from ddrgen import astar_oct as AO  # noqa: E402

OX, OY = G.OX, G.OY
LAYERS = [P.F_Cu, P.In2_Cu, P.In4_Cu, P.In5_Cu, P.B_Cu]
LNAME = ["F.Cu", "In2.Cu", "In4.Cu", "In5.Cu", "B.Cu"]
LIDX = {n: i for i, n in enumerate(LNAME)}
TW = 0.1
GROUPS = [["U1", "U2", "U3", "U4"], ["U6", "U7", "U8", "U9"]]
UNTERMINATED = {"RESET_N", "ALERT_N"}
CLOCKS = {"CK0_P", "CK0_N"}
DIRS = AO.DIRS
BACKWARDS = [8.0 if dx < 0 else 0.0 for dx, dy in AO.DIRS]   # step cost against the bus direction
STEP = 0.1
MIN_RUN = 3
TERM_CUT = 4                 # cells of the U9 exit left to the termination router


def mm(v):
    return P.ToMM(v)


_FP = {}


def footprint(board, ref):
    """Footprints are looked up once, right after loading: after tracks are
    removed, the SWIG wrappers of GetFootprints() lose their type."""
    if not _FP:
        _FP.update({f.GetReference(): f for f in board.GetFootprints()})
    return _FP[ref]


def vec(x, y):
    return P.VECTOR2I(P.FromMM(OX + x), P.FromMM(OY + y))


# ------------------------------------------------------------------ board edits
# Every wrapper of an item that was added to or removed from the board stays
# referenced here: if Python collects one, SWIG frees memory the board still
# uses (as route.py does with Router.added).
_KEEP = []


def rip(board, nets):
    gone = [t for t in board.GetTracks() if t.GetNetname().lstrip("/") in nets]
    for t in gone:
        board.Remove(t)
    _KEEP.extend(gone)
    return len(gone)


def add_track(board, net, layer, a, b, width=TW):
    t = P.PCB_TRACK(board)
    t.SetStart(vec(*a))
    t.SetEnd(vec(*b))
    t.SetLayer(layer)
    t.SetWidth(P.FromMM(width))
    t.SetNet(board.FindNet(net))
    board.Add(t)
    _KEEP.append(t)
    return t


def add_via(board, net, at):
    v = P.PCB_VIA(board)
    v.SetPosition(vec(*at))
    v.SetLayerPair(P.F_Cu, P.B_Cu)
    v.SetWidth(P.FromMM(0.4))
    v.SetDrill(P.FromMM(0.2))
    v.SetNet(board.FindNet(net))
    board.Add(v)
    _KEEP.append(v)
    return v


def fanout(board, nets):
    """Dog-bones and fan-out vias of the generator for the given nets."""
    for ref in D.DRAMS:
        part = D.BY_REF[ref]
        for ball, net in part.pins.items():
            if net not in nets:
                continue
            bx, by = D.ball_xy(ref, ball)
            ox, oy = G.fanout_offset(ball)
            v = (round(bx + ox, 4), round(by + oy, 4))
            add_track(board, net, P.F_Cu, (bx, by), v, 0.2 if net == "VPP" else TW)
            add_via(board, net, v)


def polyline(cells):
    """Grid cells (x, y in 0.1 mm) to the corner points of the path."""
    pts = [cells[0]]
    for a, b, c in zip(cells, cells[1:], cells[2:]):
        if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1]):
            pts.append(b)
    if len(cells) > 1:
        pts.append(cells[-1])
    return pts


def lay_path(board, net, layer, cells):
    pts = polyline(cells)
    return [add_track(board, net, layer, (a[0] * STEP, a[1] * STEP), (b[0] * STEP, b[1] * STEP))
            for a, b in zip(pts, pts[1:])]


def lay_ml_path(board, net, path):
    """A multi-layer cell path [(layer index, x, y)]: tracks, and a via where
    the layer changes. Returns the new items."""
    items = []
    run = [path[0]]
    for p in path[1:]:
        if p[0] != run[-1][0]:
            if len(run) > 1:
                items += lay_path(board, net, LAYERS[run[0][0]], [(x, y) for _, x, y in run])
            items.append(add_via(board, net, (p[1] * STEP, p[2] * STEP)))
            run = [p]
        else:
            run.append(p)
    if len(run) > 1:
        items += lay_path(board, net, LAYERS[run[0][0]], [(x, y) for _, x, y in run])
    return items


# ------------------------------------------------------------------ template
def place_template(board, cell):
    """Hops U1..U4 and U6..U9, and the partial hops at the ends of each group.
    Returns the ports {(net, name): (layer index, x, y, dir, run)} in board
    cells: 'u1' (arrive at it moving in dir), 'u4' (leave it), 'u6', 'u9'."""
    per, x0, y0 = cell["period"], cell["x0"], cell["y0"]
    ports = {}

    def to_board(cx, cells):
        bx0 = int(round((cx + x0) / STEP))
        by0 = int(round((D.DRAM_Y + y0) / STEP))
        return [(bx0 + u, by0 + j) for u, j in cells]

    for net, lp in cell["loops"].items():
        li = LIDX[lp["layer"]]
        layer = LAYERS[li]
        cells = [tuple(c) for c in lp["cells"]]
        k = next(i for i, (u, j) in enumerate(cells) if u == per)
        for grp in GROUPS:
            for a, b in zip(grp, grp[1:]):
                lay_path(board, net, layer, to_board(D.dram_center(a)[0], cells))
            first, last = grp[0], grp[-1]
            # entry into the first package: the template from the seam on
            ent = to_board(D.dram_center(first)[0] - per * STEP, cells[k:])
            items = lay_path(board, net, layer, ent)
            if first == "U1":
                ENTRIES[net] = (li, ent, items)
                ENTRY_LAYER[net] = lp["layer"]
                ENTRY_Y[net] = ent[0][1] * STEP
            d_out = (ent[1][0] - ent[0][0], ent[1][1] - ent[0][1])
            ports[(net, "u1" if first == "U1" else "u6")] = (li, ent[0][0], ent[0][1], DIRS.index(d_out), 0)
            # exit from the last package up to the seam
            if last == "U9" and net in UNTERMINATED:
                continue
            ex = to_board(D.dram_center(last)[0], cells[:k + 1])
            if last == "U9":
                # stop short of the seam: the termination vias stand there
                seam = ex[-1][0]
                while ex[-1][0] > seam - TERM_CUT:
                    ex.pop()
            items = lay_path(board, net, layer, ex)
            d_in = (ex[-1][0] - ex[-2][0], ex[-1][1] - ex[-2][1])
            run = 0
            for q in range(len(ex) - 1, 0, -1):
                if (ex[q][0] - ex[q - 1][0], ex[q][1] - ex[q - 1][1]) != d_in:
                    break
                run += 1
            ports[(net, "u4" if last == "U4" else "u9")] = (li, ex[-1][0], ex[-1][1], DIRS.index(d_in), run)
            if last == "U9":
                EXITS[net] = (li, ex, len(ex) - 1 - run, items)
    return ports


# U9 exits: net -> (layer index, cells, index of the last bend, track items)
EXITS = {}
# U1 entries: net -> (layer index, cells from the seam on, track items)
ENTRIES = {}
ENTRY_LAYER = {}
ENTRY_Y = {}


def entry_targets(net):
    """Targets for the contact-to-U1 router along the first straight run of
    the U1 entry, each to be reached moving along the run, and the bend after
    it reached in the direction of the next run."""
    li, ent, _ = ENTRIES[net]
    d1 = (ent[1][0] - ent[0][0], ent[1][1] - ent[0][1])
    out = []
    for i in range(len(ent) - 1):
        d = (ent[i + 1][0] - ent[i][0], ent[i + 1][1] - ent[i][1])
        if d != d1:
            out.append((li, ent[i][0], ent[i][1], DIRS.index(d)))
            break
        out.append((li, ent[i][0], ent[i][1], DIRS.index(d1)))
    return out


def trim_entry(board, net, at):
    li, ent, items = ENTRIES[net]
    k = ent.index(at)
    for t in items:
        board.Remove(t)
    _KEEP.extend(items)
    ENTRIES[net] = (li, ent[k:], lay_path(board, net, LAYERS[li], ent[k:]))


def exit_starts(net):
    """Start states for the termination router along the last straight run of
    the U9 exit: the track may leave it anywhere, also at the bend itself in
    the direction of the run before."""
    li, ex, s, _ = EXITS[net]
    d = (ex[-1][0] - ex[-2][0], ex[-1][1] - ex[-2][1])
    out = [(li, ex[i][0], ex[i][1], DIRS.index(d), i - s) for i in range(s + 1, len(ex))]
    if s > 0:
        dp = (ex[s][0] - ex[s - 1][0], ex[s][1] - ex[s - 1][1])
        rp = 0
        for q in range(s, 0, -1):
            if (ex[q][0] - ex[q - 1][0], ex[q][1] - ex[q - 1][1]) != dp:
                break
            rp += 1
        out.append((li, ex[s][0], ex[s][1], DIRS.index(dp), rp))
    return out


def trim_exit(board, net, start):
    """Cuts the U9 exit back to the cell where the termination track leaves it."""
    li, ex, s, items = EXITS[net]
    k = ex.index(start)
    for t in items:
        board.Remove(t)
    _KEEP.extend(items)
    EXITS[net] = (li, ex[:k + 1], s, lay_path(board, net, LAYERS[li], ex[:k + 1]))


# ------------------------------------------------------------------ U4 to U6
# sign of the first diagonal of the bridge: down on In2/In4 (their hops leave
# the seam rising), up on In5 (its hops leave the seam falling)
BRIDGE_DIP = {1: 1, 2: 1, 3: -1}


def bridge_steps(li, span):
    """Parallel bridges with 12 diagonal cells on each layer."""
    m = BRIDGE_DIP[li]
    mid = span // 2
    # Leave each seam horizontally, even when the adjoining hop is diagonal.
    return [((1, 0), mid - 3), ((1, m), 6), ((1, 0), span - mid - 12), ((1, -m), 6), ((1, 0), 3)]


def bridge(board, ports):
    for (net, k), (li, x, y, d, run) in ports.items():
        if k != "u4":
            continue
        li2, x2, y2, d2, _ = ports[(net, "u6")]
        assert (li2, y2) == (li, y) and x2 - x >= 20, net
        assert DIRS[d][0] == DIRS[d2][0] == 1, net
        cells = [(x, y)]
        for (sx, sy), n in bridge_steps(li, x2 - x):
            for _ in range(n):
                cells.append((cells[-1][0] + sx, cells[-1][1] + sy))
        assert cells[-1] == (x2, y2), net
        lay_path(board, net, LAYERS[li], cells)


# ------------------------------------------------------------------ multi-layer routing on the board grid
R.LAYERS = LAYERS
R.LNAME = LNAME


class Board:
    """route.py's occupancy grid with the five signal layers, and octilinear
    multi-layer A* on a window of it."""

    def __init__(self, board):
        self.b = board
        self.g = R.Grid(board)
        self.items = []
        self.starts = {}
        self.ends = {}

    def code(self, net):
        return self.b.FindNet(net).GetNetCode()

    def route(self, net, starts, targets, layers, via_region=None, block=None, margin=3.0,
              cost=None, via_cost=15.0, turn=0.6, dir_cost=None, commit=True, via_ignores_block=False):
        """starts [(li, i, j, dir, run)], targets [(li, i, j, dir)] in board
        cells; layers: indices the path may use; via_region (NY, NX) bool;
        block {li: (NY, NX) bool} extra keep-outs; cost {li: (NY, NX) float}
        extra cost per cell."""
        pts = [(s[1], s[2]) for s in starts] + [(t[1], t[2]) for t in targets]
        m = int(round(margin / STEP))
        i0 = max(0, min(p[0] for p in pts) - m)
        i1 = min(R.NX - 1, max(p[0] for p in pts) + m)
        j0 = max(0, min(p[1] for p in pts) - m)
        j1 = min(R.NY - 1, max(p[1] for p in pts) + m)
        code = self.code(net)
        nl = len(LAYERS)
        free = np.zeros((nl, j1 - j0 + 1, i1 - i0 + 1), bool)
        for li in range(nl):
            o = self.g.own[li][j0:j1 + 1, i0:i1 + 1]
            free[li] = (o == -1) | (o == code)
        occ = free.copy()
        for li in range(nl):
            if block and li in block:
                free[li] &= ~block[li][j0:j1 + 1, i0:i1 + 1]
        # a via needs room on every layer; with via_ignores_block the extra
        # keep-outs only steer the tracks and the via_region places the vias
        via_ok = ~self.g.no_via[j0:j1 + 1, i0:i1 + 1]
        for li in range(nl):
            via_ok &= R.erode(occ[li] if via_ignores_block else free[li], R.VIA_DISK)
        if via_region is not None:
            via_ok &= via_region[j0:j1 + 1, i0:i1 + 1]
        ok = free.copy()
        for li in range(nl):
            if li not in layers:
                ok[li] = False
        c = np.zeros(ok.shape, np.float32)
        if cost:
            for li, a in cost.items():
                c[li] = a[j0:j1 + 1, i0:i1 + 1]
        path = AO.astar_ml(ok, c, via_ok, [(l, i - i0, j - j0, d, r) for (l, i, j, d, r) in starts],
                           [(l, i - i0, j - j0, d) for (l, i, j, d) in targets],
                           via_cost=via_cost, turn=turn, min_run=MIN_RUN, dir_cost=dir_cost)
        if path is None:
            return None
        path = [(l, i + i0, j + j0) for (l, i, j) in path]
        self.starts[net] = path[0][1:]
        self.ends[net] = path[-1][1:]
        if commit:
            self.items += self.commit(net, path)
        return path

    def commit(self, net, path):
        items = lay_ml_path(self.b, net, path)
        for t in items:
            self.g.add_item(t)
        return items

    # rip-up and retry: the grid is saved before a group of routes and put
    # back, with the group's items removed, before the next attempt
    def snapshot(self):
        self.items = []
        return ([a.copy() for a in self.g.own], [a.copy() for a in self.g.cu], self.g.no_via.copy())

    def restore(self, snap):
        for t in self.items:
            self.b.Remove(t)
        _KEEP.extend(self.items)
        self.items = []
        self.g.own = [a.copy() for a in snap[0]]
        self.g.cu = [a.copy() for a in snap[1]]
        self.g.no_via = snap[2].copy()

    def negotiate(self, jobs, rounds=8):
        """jobs: [(net, route kwargs)]. Routes them in turn; the nets that fail
        go first in the next round. Keeps the round with fewest failures."""
        snap = self.snapshot()
        order = list(range(len(jobs)))
        best = None
        for rnd in range(rounds):
            failed = [k for k in order if self.route(jobs[k][0], **jobs[k][1]) is None]
            print(f"  round {rnd}: {len(failed)} failed", [jobs[k][0] for k in failed])
            if best is None or len(failed) < len(best[0]):
                best = (failed, list(order))
            if not failed:
                return []
            self.restore(snap)
            order = failed + [k for k in order if k not in failed]
        failed, order = best
        for k in order:
            self.route(jobs[k][0], **jobs[k][1])
        return [jobs[k][0] for k in failed]

    def pad_targets(self, ref, num, li=0):
        pad = next(p for p in footprint(self.b, ref).Pads() if p.GetNumber() == num)
        bb = pad.GetBoundingBox()
        x0, y0 = mm(bb.GetLeft()) - OX, mm(bb.GetTop()) - OY
        x1, y1 = mm(bb.GetRight()) - OX, mm(bb.GetBottom()) - OY
        return [(li, i, j, -1) for i in range(int(math.ceil(x0 / STEP)), int(x1 / STEP) + 1)
                for j in range(int(math.ceil(y0 / STEP)), int(y1 / STEP) + 1)]


def mask(x0, y0, x1, y1):
    m = np.zeros((R.NY, R.NX), bool)
    m[max(0, int(y0 / STEP)):int(y1 / STEP) + 1, max(0, int(x0 / STEP)):int(x1 / STEP) + 1] = True
    return m


# ------------------------------------------------------------------ U9 to the terminations
# The VTT termination block of gen_pcb (two columns of 39 ohm resistors facing
# outwards, VTT decoupling between them) leaves no room for the fly-by exits of
# U9 to fan out: the vias of the left column would stand on the exits. It is
# rebuilt here with the columns facing each other: the signal pads face the
# middle, where the signal vias stand in two columns, the VTT pads face out
# onto two VTT strips, and the VTT decoupling sits on the back near the edge.
TERM_ROWS = [2.5 + 1.2 * i for i in range(13)]
TERM_BOX = (124.85, 17.95)            # x from, y up to: the block of gen_pcb
TERM_COL = ((126.2, 180), (130.1, 0))  # resistor columns: x, rotation (signal pad inwards)
TERM_VIA_X = (127.35, 128.95)         # signal vias of the left and the right column
CK_VIA = {"CK0_P": (125.25, 19.5), "CK0_N": (125.25, 18.3)}
VTT_STRIPS = ((125.3, 1.0, 126.15, 17.4), (130.2, 1.0, 131.65, 17.4))
VTT_ISLAND = (124.9, 0.6, 132.9, 17.95)
DECAP_AT = [(x, y) for y in (3.0, 6.0, 9.0, 12.0) for x in (131.5, 132.55)]
DECAP_VIA = 1.15                      # via centre from the decap centre, along its axis
LEFT_STITCH = [(125.7, 1.9)]          # VTT via under the left strip, above the fan-out


def zone(board, layer, net, rect, priority, name):
    """Copper zone with the settings of gen_pcb."""
    x0, y0, x1, y1 = rect
    z = P.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(board.FindNet(net))
    z.SetAssignedPriority(priority)
    z.SetZoneName(name)
    inner_plane = layer in (P.In1_Cu, P.In3_Cu, P.In6_Cu)
    z.SetLocalClearance(P.FromMM(0.10 if inner_plane else 0.15))
    z.SetMinThickness(P.FromMM(0.10 if inner_plane else 0.15))
    z.SetPadConnection(P.ZONE_CONNECTION_FULL if layer not in (P.F_Cu, P.B_Cu) else P.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(P.FromMM(0.2))
    z.SetThermalReliefSpokeWidth(P.FromMM(0.25))
    ol = z.Outline()
    ol.NewOutline()
    for (x, y) in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        ol.Append(P.FromMM(OX + x), P.FromMM(OY + y))
    board.Add(z)
    _KEEP.append(z)
    return z


def pad_xy(board, ref, num):
    pad = next(p for p in footprint(board, ref).Pads() if p.GetNumber() == num)
    return mm(pad.GetPosition().x) - OX, mm(pad.GetPosition().y) - OY


def rebuild_term_block(board, ports):
    """Returns {net: (x, y)} of the termination vias."""
    x0, y1 = TERM_BOX
    gone = []
    for t in list(board.GetTracks()):
        if t.GetNetname().lstrip("/") not in ("VTT", "GND"):
            continue
        pts = [t.GetPosition()] if t.GetClass() == "PCB_VIA" else [t.GetStart(), t.GetEnd()]
        inside = [mm(p.x) - OX >= x0 and mm(p.y) - OY <= y1 for p in pts]
        if all(inside):
            gone.append(t)
        elif any(inside):            # the VTT trunk from the key: now runs over both strips
            assert t.GetNetname() == "VTT" and t.GetLayer() == P.F_Cu, "unexpected item across the block"
            e = t.GetEnd()
            t.SetEnd(P.VECTOR2I(P.FromMM(OX + VTT_STRIPS[1][2] - 0.75), e.y))
    for t in gone:
        board.Remove(t)
    _KEEP.extend(gone)
    for z in list(board.Zones()):
        if z.GetZoneName() in ("VTT strip", "VTT island"):
            board.Remove(z)
            _KEEP.append(z)
    zone(board, P.In3_Cu, "VTT", VTT_ISLAND, 2, "VTT island")
    for k, rect in enumerate(VTT_STRIPS):
        zone(board, P.F_Cu, "VTT", rect, 2, f"VTT strip {'LR'[k]}")
    for at in LEFT_STITCH:
        # tied to the trunk by a track: a via joined only through zones
        # takes the net of the stale pour fill when the board is saved
        add_via(board, "VTT", at)
        add_track(board, "VTT", P.F_Cu, at, (at[0], 1.0), 0.4)
    # VTT decoupling on the back, a via beyond each pad
    caps = [p.ref for p in D.PARTS if p.note == "VTT decoupling"]
    for ref, (x, y) in zip(caps, DECAP_AT):
        fp = footprint(board, ref)
        fp.SetPosition(vec(x, y))
        fp.SetOrientationDegrees(90)
        for pad in fp.Pads():
            px, py = mm(pad.GetPosition().x) - OX, mm(pad.GetPosition().y) - OY
            vy = y + math.copysign(DECAP_VIA, py - y)
            net = pad.GetNetname().lstrip("/")
            add_via(board, net, (x, vy))
            add_track(board, net, P.B_Cu, (x, vy), (px, py), 0.3)
    # resistors in the order of the fly-by exits at U9, two per row
    nets = sorted([n for (n, k) in ports if k == "u9" and not n.startswith("CK0")],
                  key=lambda n: (ports[(n, "u9")][2], ports[(n, "u9")][0]))
    ref = {p.pins["1"]: p.ref for p in D.PARTS if p.note.startswith("VTT term")}
    assert len(nets) == 2 * len(TERM_ROWS)
    vias = {}
    for k, net in enumerate(nets):
        row, col = TERM_ROWS[k // 2], k % 2
        cx, rot = TERM_COL[col]
        fp = footprint(board, ref[net])
        fp.SetPosition(vec(cx, row))
        fp.SetOrientationDegrees(rot)
        px, py = pad_xy(board, ref[net], "1")
        assert (px > cx) == (col == 0), "signal pad must face the middle"
        v = (TERM_VIA_X[col], row)
        add_via(board, net, v)
        add_track(board, net, P.F_Cu, v, (px, py))
        vias[net] = v
    for net, r in (("CK0_P", "R35"), ("CK0_N", "R36")):
        v = CK_VIA[net]
        add_via(board, net, v)
        add_track(board, net, P.F_Cu, v, pad_xy(board, r, "1"))
        vias[net] = v
    return vias


def terminate(bd, ports, vias):
    """U9 exit to the termination via, on the layer of the hop."""
    todo = [(n, ports[(n, "u9")]) for (n, k) in ports if k == "u9"]
    # inner tracks first: the nets whose via is closest to their exit leave
    # the outer lanes free for the ones that travel further
    todo.sort(key=lambda t: abs(vias[t[0]][1] / STEP - t[1][2]) + abs(vias[t[0]][0] / STEP - t[1][1]) / 4)
    none = np.zeros((R.NY, R.NX), bool)
    # a cost that falls towards the vias: of two paths of equal length the
    # one that climbs late is cheaper, so the inner tracks (routed first) keep
    # to the right and leave the left lanes to the outer ones
    gx = int(round(TERM_VIA_X[0] / STEP))
    lean = np.clip(gx - np.arange(R.NX), 0, None)[None, :].repeat(R.NY, 0).astype(np.float32) * 0.02
    # the left via column is a fence with one gate per net: a net of the left
    # column enters it at its own via, a net of the right column passes it
    # just below its row; so the tracks of a layer keep the order of their
    # exits and none closes the way to another
    c0 = int(round((TERM_VIA_X[0] - 0.4) / STEP))
    c1 = int(round((TERM_VIA_X[0] + 0.4) / STEP))
    jobs = []
    for net, (li, x, y, d, run) in todo:
        vx, vy = vias[net]
        tx, ty = int(round(vx / STEP)), int(round(vy / STEP))
        tg = [(li, tx, ty, -1)]
        block = None
        if not net.startswith("CK0"):
            fence = np.zeros((R.NY, R.NX), bool)
            fence[:, c0:c1 + 1] = True
            if vx == TERM_VIA_X[0]:
                fence[ty, c0:tx + 1] = False
            else:
                # below its row: the net of the left column in the same row
                # comes earlier in the exit order, so it lies above
                gy = ty + 6
                fence[gy, c0:c1 + 1] = False
            block = {li: fence}
        jobs.append((net, dict(starts=exit_starts(net), targets=tg, layers=(li,), cost={li: lean},
                               block=block, via_region=none, margin=2.5, turn=1.5, dir_cost=BACKWARDS)))
    failed = bd.negotiate(jobs)
    for net, start in bd.starts.items():
        if net not in failed:
            trim_exit(bd.b, net, start)
    return failed


# ------------------------------------------------------------------ contacts to U1
# Every net leaves its contact on an outer-layer lane that climbs through the
# middle of the card (between U4 and U6), and the lanes carry the delay
# tuning. Two classes, by the side from which the track enters U1:
#   top: the lane climbs to the top strip; a via drops into one of eight
#        stripline channels above the packages, which runs left and turns
#        down at the left end into the U1 entry from above;
#   low: the lane stops at its own row of the band between the bridges and
#        the contacts; a via drops onto the row, which first runs right (the
#        trombone that tunes the delay), turns back on the next row and runs
#        left under U4..U1, then up at the left end into the U1 entry from below.
# On each inner layer the two classes must not cross where they turn into the
# entries, so the top class takes the highest entries of the layer and the low
# class the rest. TOP_COUNT sets the split: the channels bound the top class,
# the rows under the packages (In2 and In5 only, In4 carries the DQ fan-out
# there) bound the low class. The two low nets of In4 run on In5 and change
# layer left of U1, between the two latch notches of the edge.
TOP_COUNT = {1: 6, 2: 7, 3: 7}        # top-class nets per inner layer (In2, In4, In5)
TRUNK_X = 67.95                       # the VTT trunk on F.Cu: lanes stay on one side of it
ZONES = {"L": (47.5, 66.9), "R": (69.0, 84.0)}
VIA_COL = 0.8                         # a lane keeps this far from a low via column
TOP_GAP = 0.45                        # top lanes of the two sides keep this far apart (vias)
LOW_SHIFT = 0.45                      # a low lane that would pass a low via moves this far aside
LOW_JOG = 0.75                        # ... from this far above its contact (clear of the plane vias)
JOG_Y = {0: 27.0, 4: 24.4}            # top lanes shift sideways from here (back: above R37)
TRUNK_CLEAR_ROW = 2.0                 # vias right of the VTT trunk stay below its top run
CHANNELS = [0.4 + 0.8 * m for m in range(8)]   # stripline channels of the top class
CH_END_X = 47.0                       # the channels are built up to here, then routed
LEFT_END_X = 6.0                      # inner layers turn down to U1 left of this
LOW_LEFT_END_X = 8.5
LOW_RUN_Y = 19.7                      # the low class runs under the packages below this
LOW_MAX_Y = 27.7                      # no inner-layer track under the edge contacts
BAND = (16.0, 0.5)                    # first row and pitch of the low-class rows
DROP_X = 51.0                         # the top back row of a layer drops to its corridor here
DROP_GAP = 0.6                        # spacing of the parallel drops
CORR_ROWS = [21.7, 22.8, 23.3, 24.8, 25.5]   # straight rows clear of the DQ vias under U1..U4
CORR_END_X = 41.0                     # the corridors are built up to here, then routed
CORR_FREE_X = LOW_LEFT_END_X                     # left of this the track leaves its corridor for U1
XT_MAX = 81.8                         # trombones turn back left of U6
XT_GAP = 0.25                         # the outer U-turn of the clock pair clears the inner one
# In5 to In4 vias of the low In4 nets left of U1, between the two latch
# notches of the edge, outermost net first: the outer one climbs on In4 left
# of the inner one
POCKET_VIAS = [(0.6, 17.2, 1.4, 19.8), (2.3, 17.2, 3.0, 19.8)]
SERP = dict(pitch=0.4, chamfer=0.1, amax=1.0, margin=0.15, ymin=7.0)
# delay per mm by layer index (F, In2, In4, In5, B): KiSI field solver on the
# 8-layer stackup, 0.10 mm tracks
VEL = {0: 6.13, 1: 6.95, 2: 6.96, 3: 7.0, 4: 6.13}
MATCH_TOL = {"ca": 0.5, "ck": 0.03}   # mm of the tuning layer left after the last pass


def contacts():
    out = {}
    for p in _FP["J1"].Pads():
        n = p.GetNetname().lstrip("/")
        if n in D.CA_FLYBY:
            out[n] = (0 if p.IsOnLayer(P.F_Cu) else 4, mm(p.GetPosition().x) - OX,
                      mm(p.GetBoundingBox().GetTop()) - OY)
    return out


def split_classes(nets):
    top, low = [], []
    for li in (1, 2, 3):
        group = sorted([n for n in nets if LIDX[ENTRY_LAYER[n]] == li], key=lambda n: ENTRY_Y[n])
        top += group[:TOP_COUNT[li]]
        low += group[TOP_COUNT[li]:]
    return top, low


def low_plan(low):
    """Band rows of the low class: {net: (layer index, out row y, back row y)}.
    Per layer the back rows keep the order the tracks need where they turn up
    into the entries (lowest entry on top). The clock pair nests its U-turns
    (N outside P) so the legs stay side by side; the other nets take a row
    pair each, In5 and In2 alternating."""
    def layer_of(n):
        return 1 if LIDX[ENTRY_LAYER[n]] == 1 else 3
    in2 = sorted([n for n in low if layer_of(n) == 1], key=lambda n: -ENTRY_Y[n])
    own5 = sorted([n for n in low if LIDX[ENTRY_LAYER[n]] == 3], key=lambda n: -ENTRY_Y[n])
    tr5 = sorted([n for n in low if LIDX[ENTRY_LAYER[n]] == 2], key=lambda n: -ENTRY_Y[n])
    in5 = own5 + tr5
    y0, dy = BAND
    plan, k = {}, 0
    if in2[:2] == ["CK0_P", "CK0_N"]:
        plan["CK0_N"] = (1, y0, y0 + 3 * dy)
        plan["CK0_P"] = (1, y0 + dy, y0 + 2 * dy)
        in2 = in2[2:]
        k = 4
    while in2 or in5:
        for group in (in5, in2):
            if group:
                n = group.pop(0)
                plan[n] = (layer_of(n), round(y0 + k * dy, 3), round(y0 + (k + 1) * dy, 3))
                k += 2
    assert y0 + (k - 1) * dy <= LOW_MAX_Y - 1.5, "band rows run into the contacts"
    return plan


def subtract(ivs, holes):
    for c, w in holes:
        out = []
        for a, b in ivs:
            if c + w <= a or c - w >= b:
                out.append((a, b))
                continue
            if c - w > a:
                out.append((a, c - w))
            if c + w < b:
                out.append((c + w, b))
        ivs = out
    return ivs


def place_in(ivs, k):
    """k ordered points spread over a union of intervals, each in the middle
    of an equal share of the total length."""
    ivs = [(a, b) for a, b in ivs if b > a]
    total = sum(b - a for a, b in ivs)
    assert k == 0 or total > 0, "no room for lanes"
    pts = []
    for i in range(k):
        t = total * (i + 0.5) / k
        for a, b in ivs:
            if t <= b - a:
                pts.append(a + t)
                break
            t -= b - a
    return pts


def slots_in(ivs, step=1.0):
    """Candidate lane positions in a union of intervals, at least step apart."""
    out = []
    for a, b in ivs:
        if b <= a:
            continue
        k = int((b - a) / step)
        out += [a + (b - a) / 2] if k == 0 else [a + (b - a) * i / k for i in range(k + 1)]
    return sorted(out)


def assign(xs, slots):
    """Ordered assignment of points xs (sorted) to slots (sorted) that keeps
    the order and moves the points the least in total."""
    k, m = len(xs), len(slots)
    assert m >= k, "not enough lane slots"
    INF = float("inf")
    cost = [[INF] * (m + 1) for _ in range(k + 1)]
    cost[0] = [0.0] * (m + 1)
    for i in range(1, k + 1):
        for j in range(i, m + 1):
            cost[i][j] = min(cost[i][j - 1], cost[i - 1][j - 1] + abs(xs[i - 1] - slots[j - 1]))
    out, j = [], m
    for i in range(k, 0, -1):
        while cost[i][j] == cost[i][j - 1]:
            j -= 1
        out.append(slots[j - 1])
        j -= 1
    return out[::-1]


def plan_lanes(con, top, low, lows):
    """Lane x of every net. Low lanes climb straight from their contact (half a
    contact pitch aside where they would pass a lower low via of the other
    side); the top lanes of a side spread over the room between the low lanes
    of that side, clear of the low via columns of the other side, and the back
    lanes also clear of the front ones (their vias share the top strip)."""
    lanes = {}
    for zone, (z0, z1) in ZONES.items():
        inz = [n for n in top + low if (con[n][1] < TRUNK_X) == (zone == "L")]
        zl = [n for n in inz if n in lows]
        for n in zl:
            lanes[n] = con[n][1]
        for a in zl:
            for b in zl:
                if con[a][0] != con[b][0] and abs(con[a][1] - con[b][1]) < VIA_COL \
                        and lows[a][1] < lows[b][1]:
                    lanes[a] = con[a][1] + LOW_SHIFT
        for side in (0, 4):
            fixed = sorted([n for n in zl if con[n][0] == side], key=lambda n: con[n][1])
            holes = [(lanes[n], VIA_COL) for n in zl if con[n][0] != side]
            if side == 4:
                holes += [(lanes[n], TOP_GAP) for n in inz if n not in lows and con[n][0] == 0]
            mine = sorted([n for n in inz if n not in lows and con[n][0] == side], key=lambda n: con[n][1])
            edges = [None] + fixed + [None]
            for g in range(len(edges) - 1):
                lo_n, hi_n = edges[g], edges[g + 1]
                members = [n for n in mine if (lo_n is None or con[n][1] > con[lo_n][1])
                           and (hi_n is None or con[n][1] < con[hi_n][1])]
                lo = z0 if lo_n is None else lanes[lo_n] + VIA_COL
                hi = z1 if hi_n is None else lanes[hi_n] - VIA_COL
                if zone == "R" and g == 0 and hi - lo >= 3.5:
                    hi = min(hi, 73.8)
                ivs = subtract([(lo, hi)], holes)
                if side == 0:
                    xs = place_in(ivs, len(members))
                else:
                    # back lanes fit between the front ones: the slot nearest
                    # each contact, in order
                    xs = assign([con[n][1] for n in members], slots_in(ivs, step=0.7)) if members else []
                for n, x in zip(members, xs):
                    lanes[n] = round(x, 1)
    # Keep these lanes clear of U6 fan-out and its ZQ resistor.
    lanes.update(A13=79.6, A15_CAS_N=80.1, ODT0=80.5)
    return lanes


def top_plan(nets, lanes):
    """Via row and channel of every top-class net. Each inner layer gives its
    channels to its nets in the reverse order of their seam heights (the
    highest channel to the lowest seam, so the tracks nest where they turn
    down at the left end)."""
    plan = {}
    for li in (1, 2, 3):
        group = [n for n in nets if LIDX[ENTRY_LAYER[n]] == li]
        group.sort(key=lambda n: -ENTRY_Y[n])
        m = 0
        for n in group:
            # a via right of the VTT trunk must stay clear of its run along the top
            while lanes[n] > TRUNK_X and CHANNELS[m] < TRUNK_CLEAR_ROW:
                m += 1
            assert m < len(CHANNELS), f"layer {LNAME[li]}: out of channels"
            plan[n] = dict(layer=li, channel=CHANNELS[m],
                           row=CHANNELS[m] + 0.4 if m < len(CHANNELS) - 1 else CHANNELS[m] - 0.4)
            m += 1
    return plan


def lay_points(board, net, layer, pts):
    return [add_track(board, net, layer, a, b) for a, b in zip(pts, pts[1:])
            if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6]


def plength(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def meander(n, a, pitch, c):
    """Local points (across, along) of a centred meander climbing from (0, 0):
    a half leg out to +a, n climbs of one pitch at alternating sides joined by
    full legs, a half leg back to the axis. Bends are 45 degrees."""
    pts = [(0.0, 0.0), (c, c), (a - c, c)]
    side, u = 1, c
    for k in range(1, n + 1):
        pts += [(side * a, u + c), (side * a, u + pitch - c), (side * (a - c), u + pitch)]
        u += pitch
        if k < n:
            pts.append((-side * (a - c), u))
            side = -side
        else:
            pts += [(side * c, u), (0.0, u + c)]
    return pts


def chamfer_for(a):
    """45 degree chamfer of a meander of half-width a: the nominal one, smaller
    for the narrow meanders (down to SERP_CMIN) so their legs stay 0.05 mm long."""
    return max(min(SERP["chamfer"], (a - 0.05) / 2), SERP_CMIN)


def serp_extra(n, a):
    m = meander(n, a, SERP["pitch"], chamfer_for(a))
    return plength(m) - m[-1][1]


SERP_CMIN = 0.05
SERP_AMIN = 2 * SERP_CMIN + 0.05


def serpentine(x, y_bot, y_top, extra, amax):
    """Points of a vertical lane at x from y_bot up to y_top (y_top < y_bot)
    lengthened by extra mm: a meander of the smallest leg count that reaches it
    at half-width amax, its half-width then set (bisection) for the exact
    length; below the shortest meander a dog-leg. Returns (points, extra reached)."""
    pitch = SERP["pitch"]
    h = y_bot - y_top - 2 * SERP["margin"]
    if extra <= 1e-4 or h <= 0 or amax < SERP_AMIN:
        return [(x, y_bot), (x, y_top)], 0.0
    nmax = int((h - 2 * SERP_CMIN) / pitch)
    best = None
    for n in range(1, nmax + 1):
        if serp_extra(n, amax) >= extra:
            if serp_extra(n, SERP_AMIN) > extra:
                best = "dogleg" if n == 1 else (n - 1, amax)
                break
            lo, hi = SERP_AMIN, amax
            for _ in range(40):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if serp_extra(n, mid) < extra else (lo, mid)
            best = (n, lo)
            break
        best = (n, amax)
    if best == "dogleg" or best is None:
        # one side step: two 45 degree jogs out and back, d across
        d = min(extra / (2 * (math.sqrt(2) - 1)), amax)
        ym = (y_bot + y_top) / 2
        pts = [(x, y_bot), (x, ym + d + 0.2), (x + d, ym + 0.2), (x + d, ym - 0.2), (x, ym - d - 0.2), (x, y_top)]
        if ym + d + 0.2 > y_bot or ym - d - 0.2 < y_top:
            return [(x, y_bot), (x, y_top)], 0.0
        return pts, plength(pts) - (y_bot - y_top)
    n, a = best
    m = meander(n, a, pitch, chamfer_for(a))
    hm = m[-1][1]
    y0 = (y_bot + y_top + hm) / 2
    pts = [(x, y_bot)] + [(x + v, y0 - u) for v, u in m] + [(x, y_top)]
    return pts, plength(pts) - (y_bot - y_top)


class Lane:
    """Outer-layer part of a lead-in: contact, sideways jog, vertical run to
    the via. The vertical run may carry a serpentine."""

    def __init__(self, net, side, cx, top, lane, y_end, jog_y):
        self.net, self.side, self.x, self.y_end = net, side, lane, y_end
        y0 = top + STEP
        shift = lane - cx
        if abs(shift) < 1e-6:
            self.head = [(cx, y0)]
            self.y_run = y0
        else:
            self.head = [(cx, y0), (cx, jog_y), (lane, jog_y - abs(shift))]
            self.y_run = jog_y - abs(shift)
        assert self.y_run - y_end >= 0.3, f"{net}: lane too short"
        # a serpentine keeps a millimetre clear of the contacts
        self.y_serp = min(self.y_run, top - 1.0)
        self.items = []

    def lay(self, board, extra=0.0, room=None):
        """Lays the lane; the serpentine (if any) takes the window of room
        (half-width, lower y, upper y)."""
        got = 0.0
        if extra > 0 and room and room[1] - room[2] > 1.0 and room[0] >= SERP_AMIN:
            amax, lo, hi = room
            mid, got = serpentine(self.x, lo, hi, extra, amax)
            pts = self.head + ([(self.x, lo)] if lo < self.y_run else []) + mid[1:] \
                + ([(self.x, self.y_end)] if hi > self.y_end else [])
        else:
            pts = self.head + [(self.x, self.y_end)]
        self.items = lay_points(board, self.net, LAYERS[self.side], pts)
        self.got = got
        return self.items


def window_room(g, lanes, lane_objs, net, side, lo, hi):
    """Half-width a serpentine may take on a lane between y hi and lo: half
    the way to every other lane of the same layer running beside it there,
    and the free copper of the grid (vias, pads, other copper)."""
    L = lane_objs[net]
    a = SERP["amax"]
    for n, o in lane_objs.items():
        if n == net or o.side != side:
            continue
        if min(lo, o.y_serp) > max(hi, o.y_end):     # vertical runs overlap
            a = min(a, abs(lanes[n] - L.x) / 2 - SERP["margin"])
    code = LANE_CODES[net]
    own = g.own[side]
    j0, j1 = int(math.floor(hi / STEP)), int(math.ceil(lo / STEP))
    i = int(round(L.x / STEP))
    k = 0
    while k < int(SERP["amax"] / STEP) + 3:
        cols = own[j0:j1 + 1, max(0, i - k - 1):i + k + 2]
        if not ((cols == -1) | (cols == code)).all():
            break
        k += 1
    return min(a, k * STEP - 0.05)


def lane_room(g, lanes, lane_objs, net, side, need):
    """Serpentine window of a lane: (half-width, lower y, upper y). The whole
    run if it holds the length needed; otherwise the run above the vias of the
    shorter lanes beside it, if that holds more."""
    L = lane_objs[net]
    lo, hi = L.y_serp, max(L.y_end, SERP["ymin"])
    wins = [(lo, hi)]
    for n, o in lane_objs.items():
        if n != net and o.side == side and hi < o.y_end - 1.0 < lo:
            wins.append((o.y_end - 1.0, hi))
    best = None
    for w_lo, w_hi in sorted(set(wins), key=lambda w: -w[0]):
        a = window_room(g, lanes, lane_objs, net, side, w_lo, w_hi)
        cap = serpentine(L.x, w_lo, w_hi, 1e3, a)[1] if a >= SERP_AMIN else 0.0
        if best is None or (best[3] < need and cap > best[3]):
            best = (a, w_lo, w_hi, cap)
    return best[:3]


LANE_CODES = {}


class Trombone:
    """Inner-layer rows of a low-class net: out from the via to the right, a
    U-turn at xt, back to the left, a 45 degree drop at x_drop to its
    corridor under the packages, and along it up to CORR_END_X."""

    def __init__(self, net, li, x_via, y_out, y_back, xt, bulge, x_drop, y_corr):
        self.net, self.li, self.xv, self.yo, self.yb, self.xt, self.bulge = net, li, x_via, y_out, y_back, xt, bulge
        self.xd, self.yc = x_drop, y_corr

    def points(self):
        c = self.bulge
        d = self.yc - self.yb
        return [(self.xv, self.yo), (self.xt, self.yo), (self.xt + c, self.yo + c),
                (self.xt + c, self.yb - c), (self.xt, self.yb), (self.xd, self.yb),
                (self.xd - d, self.yc), (CORR_END_X, self.yc)]

    def lay(self, board):
        self.items = lay_points(board, self.net, LAYERS[self.li], self.points())
        return self.items


LEAD_ITEMS = []
ENTRIES0 = {}


def reset_lead_ins(bd):
    """Removes every lead-in item and restores the full U1 entries."""
    for t in LEAD_ITEMS:
        bd.b.Remove(t)
    _KEEP.extend(LEAD_ITEMS)
    LEAD_ITEMS.clear()
    for net, (li, ent0) in ENTRIES0.items():
        _, _, items = ENTRIES[net]
        for t in items:
            bd.b.Remove(t)
        _KEEP.extend(items)
        ENTRIES[net] = (li, ent0, lay_path(bd.b, net, LAYERS[li], ent0))
    bd.items = []
    bd.starts, bd.ends = {}, {}
    bd.g = R.Grid(bd.b)


def lead_in(bd, nets, tune):
    """Builds every contact-to-U1 lead-in with the tuning in tune
    ({net: {"xt": trombone turn x, "serp": extra mm on the lane}}).
    Returns the failed nets and the geometry for the tuning pass."""
    if not ENTRIES0:
        ENTRIES0.update({n: (li, list(ent)) for n, (li, ent, _) in ENTRIES.items()})
    con = contacts()
    top, low = split_classes(nets)
    lows = low_plan(low)
    lanes = plan_lanes(con, top, low, lows)
    tops = top_plan(top, lanes)
    X = np.arange(R.NX)[None, :] * STEP
    Y = np.arange(R.NY)[:, None] * STEP
    for n in nets:
        LANE_CODES[n] = bd.code(n)
    # outer lanes, straight first, so the serpentines see every lane and via
    objs = {}
    for n in nets:
        side, cx, ctop = con[n]
        if n in tops:
            objs[n] = Lane(n, side, cx, ctop, lanes[n], tops[n]["row"], JOG_Y[side])
        else:
            objs[n] = Lane(n, side, cx, ctop, lanes[n], lows[n][1], ctop - LOW_JOG)
    straight = {n: o.lay(bd.b) for n, o in objs.items()}
    vias = {}
    for n in nets:
        y = tops[n]["row"] if n in tops else lows[n][1]
        vias[n] = add_via(bd.b, n, (lanes[n], y))
    g = R.Grid(bd.b)
    room = {n: lane_room(g, lanes, objs, n, objs[n].side, tune.get(n, {}).get("serp", 0.0)) for n in nets}
    for n in nets:
        for t in straight[n]:
            bd.b.Remove(t)
        _KEEP.extend(straight[n])
        LEAD_ITEMS.extend(objs[n].lay(bd.b, tune.get(n, {}).get("serp", 0.0), room[n]))
        LEAD_ITEMS.append(vias[n])
        if os.environ.get("CA_DEBUG") and tune.get(n, {}).get("serp", 0) > 0:
            print(f"  {n}: serp asked {tune[n]['serp']:.2f} got {objs[n].got:.2f} room %.2f %.2f..%.2f" % room[n])
    # top class: channel to CH_END_X, then the router
    starts = {}
    for n in top:
        pl = tops[n]
        c = lambda v: int(round(v / STEP))
        lane, row, ch = c(lanes[n]), c(pl["row"]), c(pl["channel"])
        dy = -1 if ch < row else 1
        inner = cells_of([((-1, dy), abs(row - ch)), ((-1, 0), lane - abs(row - ch) - c(CH_END_X))], (lane, row))
        LEAD_ITEMS.extend(lay_path(bd.b, n, LAYERS[pl["layer"]], inner))
        starts[n] = (pl["layer"], inner[-1][0], inner[-1][1], DIRS.index((-1, 0)), MIN_RUN)
    # low class: trombones. On each layer the back rows take the corridors in
    # order; the top row drops furthest left so the drops run parallel
    trs = {}
    drops = {}
    for li in (1, 3):
        group = sorted([n for n in low if lows[n][0] == li], key=lambda n: lows[n][2])
        assert len(group) <= len(CORR_ROWS), f"{LNAME[li]}: more low nets than corridors"
        x = DROP_X
        for k, n in enumerate(group):
            if k:
                x += -(lows[n][2] - lows[group[k - 1]][2]) + DROP_GAP * math.sqrt(2)
            drops[n] = (round(x, 3), CORR_ROWS[k])
    for n in low:
        li, yo, yb = lows[n]
        xt = tune.get(n, {}).get("xt", lanes[n] + 1.0)
        bulge = 0.15 if abs(yb - yo) < 1.0 else 0.3
        trs[n] = Trombone(n, li, lanes[n], yo, yb, xt, bulge, *drops[n])
    if "CK0_P" in trs and "CK0_N" in trs:
        trs["CK0_N"].xt = max(trs["CK0_N"].xt, trs["CK0_P"].xt + XT_GAP)
    for n in low:
        trs[n].xt = min(max(trs[n].xt, lanes[n] + 0.6), XT_MAX)
        LEAD_ITEMS.extend(trs[n].lay(bd.b))
    bd.g = R.Grid(bd.b)
    bd.items = []
    # the rest of the top class: inner layers only, left of the channels' ends
    in_ok = (X <= CH_END_X + 0.2) & ((Y <= 6.4) | (X <= LEFT_END_X) & (Y <= 17.0))
    block = {li: ~in_ok for li in (1, 2, 3)}
    via_left = (X <= LEFT_END_X) & (Y <= 17.0)
    jobs = [(n, dict(starts=[starts[n]], targets=entry_targets(n), layers=(1, 2, 3), block=block,
                     via_region=via_left, via_cost=12.0, turn=1.0, margin=7.5)) for n in top]
    failed = bd.negotiate(jobs)
    print("  top class: failed", failed or "none")
    LEAD_ITEMS.extend(bd.items)
    for n in top:
        if n not in failed:
            trim_entry(bd.b, n, bd.ends[n])
    bd.g = R.Grid(bd.b)
    bd.items = []
    # the rest of the low class: from the band rows under the packages and up
    # into the entries; the In4 nets change layer in the pocket left of U1
    # under the packages the tracks keep below the ball fields
    low_in = (Y <= LOW_MAX_Y) & (((X <= CORR_END_X + 0.1) & (Y >= LOW_RUN_Y)) | (X <= LOW_LEFT_END_X))
    transits = sorted([n for n in low if LIDX[ENTRY_LAYER[n]] != lows[n][0]], key=lambda n: -lows[n][2])
    assert len(transits) <= len(POCKET_VIAS), "more In4 low nets than pocket vias"
    pocket = {}
    for n, (x0, y0, x1, y1) in zip(transits, POCKET_VIAS):
        pocket[n] = (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
    jobs = []
    for n in low:
        li, yo, yb = lows[n]
        c = lambda v: int(round(v / STEP))
        start = (li, c(CORR_END_X), c(trs[n].yc), DIRS.index((-1, 0)), MIN_RUN)
        layers = (li,) if LIDX[ENTRY_LAYER[n]] == li else (li, LIDX[ENTRY_LAYER[n]])
        blk = {k: ~low_in for k in (1, 2, 3)}
        # under the packages the track keeps to its corridor
        blk[li] = blk[li] | ((X >= CORR_FREE_X) & (X <= CORR_END_X + 0.1) & (np.abs(Y - trs[n].yc) > 0.05))
        jobs.append((n, dict(starts=[start], targets=entry_targets(n), layers=layers, block=blk,
                             via_region=pocket.get(n), via_cost=12.0, turn=1.0, margin=4.0)))
    # innermost first on each layer (the top back row), so each track hugs
    # the corner and leaves the outside to the next
    # (the In4 nets go first: their pocket vias are fixed)
    jobs.sort(key=lambda j: (j[0] not in transits, -lows[j[0]][2] if j[0] in transits else lows[j[0]][2]))
    f2 = bd.negotiate(jobs)
    if f2:
        # Keep the existing corridors and allow the remaining lead-ins to
        # change inner layer around the crowded left turn.
        retry = []
        via = (X <= LOW_LEFT_END_X) & (Y <= LOW_MAX_Y)
        for n, args in jobs:
            if n not in f2:
                continue
            args = dict(args, layers=(1, 2, 3), via_region=via, via_ignores_block=True,
                        via_cost=18.0, margin=6.0)
            if bd.route(n, **args) is None:
                retry.append(n)
        f2 = retry
    print("  low class: failed", f2 or "none")
    LEAD_ITEMS.extend(bd.items)
    for n in low:
        if n not in f2:
            trim_entry(bd.b, n, bd.ends[n])
    return failed + f2, dict(con=con, top=top, low=low, lanes=lanes, lows=lows, objs=objs, trs=trs)


def cells_of(steps, start):
    """[(dx, dy), n] steps from a start cell to the list of cells."""
    out = [start]
    for (dx, dy), n in steps:
        for _ in range(n):
            out.append((out[-1][0] + dx, out[-1][1] + dy))
    return out


# ------------------------------------------------------------------ VPP and VREFCA
# The supplies are routed last, around the finished bus, as trees grown from
# the edge contacts. First each decoupling capacitor joins the fan-out via of
# its own DRAM on B.Cu, so the decoupling loop stays under the package and no
# capacitor sits in series with the trunk; then the two VPP vias of each DRAM
# are joined; then every part still apart joins the nearest copper of the
# tree. The outer layers sit behind a ground plane (In1, In6) from the
# command/address striplines, so they are the cheap ones: VREFCA keeps off the
# inner layers unless it has to cross the bus there.
SUPPLY_COST = {"VPP": 0.2, "VREFCA": 1.5}    # extra cost per inner-layer cell
SUPPLY_REACH = 6.0                          # mm: tree copper this close to a part is a target
SUPPLY_VIA = 6.0                            # via cost of the supply router
PAD_INSET = 0.12                            # mm: supply tracks end this far inside a pad's box


def supply_terminals(bd, net):
    """Connection points of a supply net: [(name, (x, y), cells)], pads on
    their own layers, DRAM balls replaced by their fan-out via (all layers)."""
    code = bd.code(net)
    out = []
    for ref, f in sorted(_FP.items()):
        if ref in D.DRAMS:
            continue
        for p in f.Pads():
            if p.GetNetname().lstrip("/") != net:
                continue
            # the grid holds a pad as its bounding box: a track that ends in
            # a corner of the box can miss a rounded pad, so the ends stay inside
            bb = p.GetBoundingBox()
            x0, y0 = mm(bb.GetLeft()) - OX + PAD_INSET, mm(bb.GetTop()) - OY + PAD_INSET
            x1, y1 = mm(bb.GetRight()) - OX - PAD_INSET, mm(bb.GetBottom()) - OY - PAD_INSET
            cells = [(li, i, j) for li in range(len(LAYERS)) if p.IsOnLayer(LAYERS[li])
                     for i in range(int(math.ceil(x0 / STEP)), int(x1 / STEP) + 1)
                     for j in range(int(math.ceil(y0 / STEP)), int(y1 / STEP) + 1)
                     if bd.g.cu[li][j, i] == code]
            out.append((f"{ref}.{p.GetNumber()}", ((x0 + x1) / 2, (y0 + y1) / 2), cells))
    for ref in D.DRAMS:
        for ball, n in sorted(D.BY_REF[ref].pins.items()):
            if n != net:
                continue
            bx, by = D.ball_xy(ref, ball)
            ox, oy = G.fanout_offset(ball)
            x, y = bx + ox, by + oy
            i, j = int(round(x / STEP)), int(round(y / STEP))
            # not on F.Cu, where the dog-bone already holds the via: a via
            # with copper on one layer only is a dangling via
            out.append((f"{ref}.{ball}", (x, y), [(li, i, j) for li in range(1, len(LAYERS))]))
    return out


def path_cells(path):
    """Copper cells of a routed path; a layer change is a via on every layer."""
    out = set(path)
    for a, b in zip(path, path[1:]):
        if a[0] != b[0]:
            out |= {(li, a[1], a[2]) for li in range(len(LAYERS))}
    return out


def supply_tree(bd, net):
    terms = supply_terminals(bd, net)
    names = [t[0] for t in terms]
    pos = {t[0]: t[1] for t in terms}
    comp = {t[0]: {t[0]} for t in terms}          # name -> set of names it is joined to
    cells = {t[0]: set(t[2]) for t in terms}      # name -> copper cells of its component
    inner = np.full((R.NY, R.NX), SUPPLY_COST[net], np.float32)
    cost = {li: inner for li in (1, 2, 3)}
    # F.Cu: the termination block and its VTT strips; inner layers: nothing
    # under the edge contacts (no vias there either: a via needs every layer)
    low = np.zeros((R.NY, R.NX), bool)
    low[int(LOW_MAX_Y / STEP):, :] = True
    block = {0: mask(*VTT_ISLAND), 1: low, 2: low, 3: low}

    def join(a, b, layers, margin, reach=None):
        """Routes component a to component b (to the copper of b within reach
        mm of a's parts when reach is set). True when joined."""
        ca, cb = comp[a], comp[b]
        src = cells[a]
        dst = cells[b]
        if reach is not None:
            near = [pos[n] for n in ca]
            dst = {c for c in dst
                   if min(math.hypot(c[1] * STEP - x, c[2] * STEP - y) for x, y in near) <= reach}
            if not dst:
                return False
        path = bd.route(net, [(l, i, j, 8, 0) for l, i, j in src], [(l, i, j, -1) for l, i, j in dst],
                        layers, block=block, cost=cost, margin=margin, via_cost=SUPPLY_VIA)
        if path is None:
            return False
        merged = ca | cb
        copper = cells[a] | cells[b] | path_cells(path)
        for n in merged:
            comp[n] = merged
            cells[n] = copper
        return True

    every = tuple(range(len(LAYERS)))
    failed = []
    # 1. each decoupling capacitor to the nearest fan-out via of the net
    vias = [n for n in names if n.split(".")[0] in D.DRAMS]
    for n in names:
        ref = n.split(".")[0]
        if not ref.startswith("C") or ref == "C54":
            continue
        v = min(vias, key=lambda m: math.dist(pos[m], pos[n]))
        if not (join(n, v, (4,), 1.5) or join(n, v, every, 4.0)):
            failed.append(f"{n} to {v}")
    # 2. the two VPP balls of each DRAM
    for ref in D.DRAMS:
        mine = [n for n in vias if n.startswith(ref + ".")]
        for a, b in zip(mine, mine[1:]):
            if b not in comp[a] and not join(a, b, every, 2.5):
                failed.append(f"{a} to {b}")
    # 3. grow the tree from the edge contacts
    seed = next(n for n in names if n.startswith("J1."))
    while True:
        tree = comp[seed]
        rest = [n for n in names if n not in tree]
        if not rest:
            break
        tpos = [pos[n] for n in tree]
        reps = {}
        for n in rest:
            k = min(comp[n])
            d = min(math.dist(pos[n], p) for p in tpos)
            if k not in reps or d < reps[k][0]:
                reps[k] = (d, n)
        d, n = min(reps.values())
        if not (join(n, seed, every, 3.0, reach=d + SUPPLY_REACH)
                or join(n, seed, every, 6.0, reach=d + 3 * SUPPLY_REACH)):
            failed.append(f"{n} to the tree")
            # leave it out of the search
            names = [m for m in names if m not in comp[n]]
    return failed


# ------------------------------------------------------------------ delay tuning
def measure(board, tmp):
    """Delay (ps) of every fly-by section, read from a saved copy of the board
    with flyby_sections.py: {net: [J1-U1, U1-U2, ..., U9-term]}, and the runs
    of each section ([layer, mm] and ["via", 0], as in flyby-sections.json)."""
    import flyby_sections as FS
    P.SaveBoard(tmp, board)
    b = P.LoadBoard(tmp)
    vel = {LNAME[i]: v for i, v in VEL.items()}
    out, runs = {}, {}
    for net in D.CA_FLYBY:
        adj = FS.net_graph(b, net)
        nodes = FS.chain(net)
        fixed = []
        for k, nd in enumerate(nodes):
            if nd[0] == "via" and nd not in adj:
                pts = [u for u in adj if u[0] in FS.LAYERS.values() and u[1] == nd[1]]
                nd = pts[0] if pts else nd
            fixed.append(nd)
        secs, rs = [], []
        for k in range(len(fixed) - 1):
            banned = set(fixed) - {fixed[k], fixed[k + 1]}
            e = FS.shortest(adj, fixed[k], fixed[k + 1], banned)
            r = None if e is None else [list(x) for x in FS.runs_of(e)]
            rs.append(r)
            secs.append(None if r is None else sum(vel[l] * x for l, x in r if l != "via"))
        out[net] = secs
        runs[net] = rs
    _KEEP.append(b)
    return out, runs


def loaded_skew(runs):
    """CA to CK0 arrival skew (ps) at U1..U9 with the DRAM loading, from the
    fly-by model of si_flyby.py on the measured sections. Hops on In4 and In5
    are a little slower loaded than the clock hop on In2 (higher impedance),
    so this skew grows along the chain where the unloaded delay does not."""
    import si_flyby as S
    FB = S.FB
    drv = FB.Driver()

    def arr(net, **kw):
        return FB.arrivals(FB.FlyBy(sections=runs[net], layers=S.LAYERS, **kw), drv, 1.333e9)
    ck = [(a + b) / 2 for a, b in zip(arr("CK0_P", r_term=S.CK_RTERM), arr("CK0_N", r_term=S.CK_RTERM))]
    out = {}
    for n in runs:
        if n in CLOCKS or n in UNTERMINATED or any(r is None for r in runs[n]):
            continue
        t = arr(n)
        out[n] = [float((t[k] - ck[k]) * 1e12) for k in range(1, len(t) - 1)]
    return out


def targets(meas):
    """Lead-in delay each net needs: the clock lead-in (the longest the other
    nets allow) plus the offset that centres its hop residue over the eight
    DRAMs. Returns ({net: target ps}, {net: skew at each DRAM after tuning})."""
    ck = [(a + b) / 2 for a, b in zip(meas["CK0_P"], meas["CK0_N"])]
    off = {}
    for n, s in meas.items():
        if n in CLOCKS or n in UNTERMINATED:
            off[n] = 0.0
            continue
        r, acc = [0.0], 0.0
        for k in range(1, 8):
            acc += s[k] - ck[k]
            r.append(acc)
        off[n] = -(max(r) + min(r)) / 2
    t_ck = max(meas[n][0] - off[n] for n in meas if n not in UNTERMINATED)
    return {n: (t_ck + off[n] if n not in UNTERMINATED else None) for n in meas}, off


def skew_table(meas):
    ck = [(a + b) / 2 for a, b in zip(meas["CK0_P"], meas["CK0_N"])]
    out = {}
    for n, s in meas.items():
        if n in UNTERMINATED:
            continue
        acc_n, acc_c, row = 0.0, 0.0, []
        for k in range(8):
            acc_n += s[k]
            acc_c += ck[k]
            row.append(acc_n - acc_c)
        out[n] = row
    return out


def xt_min(geo, n):
    return geo["lanes"][n] + 0.6


def retune(tune, meas, tgt, geo):
    """Moves each trombone turn and lane serpentine by the delay still missing.
    The trombone takes it first (two legs of the band layer); what it cannot
    (turn limits) goes to the lane serpentine. The clock pair is solved as a
    pair: the outer U-turn (N) keeps XT_GAP outside the inner one (P), the
    lane of the shorter leg takes their length difference, the turn the rest.
    Returns the new tuning, the worst miss in units of the tolerance and the
    shortfall (ps): how much a net is still too long with nothing left to
    shorten, by which every target must rise."""
    new = {n: dict(v) for n, v in tune.items()}
    worst, short = 0.0, 0.0
    trs, objs = geo["trs"], geo["objs"]
    for n, t in tgt.items():
        if t is None:
            continue
        miss = t - meas[n][0]
        tol = MATCH_TOL["ck" if n in CLOCKS else "ca"] * VEL[1]
        worst = max(worst, abs(miss) / tol)
        if n in CLOCKS and "CK0_P" in trs and "CK0_N" in trs:
            continue
        e = new.setdefault(n, {})
        if n in trs:
            tr = trs[n]
            v = VEL[tr.li]
            lim = min(max(tr.xt + miss / (2 * v), xt_min(geo, n)), XT_MAX)
            e["xt"] = lim
            rest = miss - 2 * v * (lim - tr.xt)
        else:
            rest = miss
        s_new = objs[n].got + rest / VEL[objs[n].side]
        if s_new < 0 and (n not in trs or e["xt"] <= xt_min(geo, n) + 1e-6):
            short = max(short, -s_new * VEL[objs[n].side])
        e["serp"] = max(0.0, s_new)
    if "CK0_P" in trs and "CK0_N" in trs:
        p, q = trs["CK0_P"], trs["CK0_N"]
        v, v0 = VEL[p.li], VEL[objs["CK0_P"].side]
        # both legs at zero serpentine and the turns XT_GAP apart
        bare_p = meas["CK0_P"][0] - v0 * objs["CK0_P"].got
        bare_n = meas["CK0_N"][0] - v0 * objs["CK0_N"].got + 2 * v * (p.xt + XT_GAP - q.xt)
        d = bare_n - bare_p
        sp, sn = (d / v0, 0.0) if d > 0 else (0.0, -d / v0)
        t = tgt["CK0_P"]
        xt = p.xt + (t - bare_p - v0 * sp) / (2 * v)
        lo = max(xt_min(geo, "CK0_P"), xt_min(geo, "CK0_N") - XT_GAP)
        if xt < lo:
            short = max(short, 2 * v * (lo - xt))
        xt = min(max(xt, lo), XT_MAX - XT_GAP)
        new.setdefault("CK0_P", {}).update(xt=xt, serp=sp)
        new.setdefault("CK0_N", {}).update(xt=xt + XT_GAP, serp=sn)
    return new, worst, short


def connect_return_caps(board):
    """Connect each VDD return-path decoupling capacitor with two short vias
    along its axis (1.0 mm from the cap centre, clear on all 8 layers)."""
    for p in D.PARTS:
        if p.note != "VDD return":
            continue
        fp = footprint(board, p.ref)
        cx = mm(fp.GetPosition().x) - OX
        cy = mm(fp.GetPosition().y) - OY
        layer = P.B_Cu if fp.GetLayer() == P.B_Cu else P.F_Cu
        for pad in fp.Pads():
            px = mm(pad.GetPosition().x) - OX
            py = mm(pad.GetPosition().y) - OY
            dx, dy = px - cx, py - cy
            d = math.hypot(dx, dy)
            vx = round(cx + 1.0 * dx / d, 2)
            vy = round(cy + 1.0 * dy / d, 2)
            net = pad.GetNetname().lstrip("/")
            add_via(board, net, (vx, vy))
            add_track(board, net, layer, (px, py), (vx, vy), 0.25)


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else G.PCB_PATH
    dst = sys.argv[2] if len(sys.argv) > 2 else src
    board = P.LoadBoard(src)
    footprint(board, "J1")
    nets = set(D.CA_FLYBY)
    print("removed", rip(board, nets | {"VPP", "VREFCA"}), "command/address, VPP and VREFCA items")
    fanout(board, nets | {"VPP", "VREFCA"})
    with open(os.path.join(D.HERE, "ca-cell.json")) as f:
        cell = json.load(f)
    ports = place_template(board, cell)
    bridge(board, ports)
    vias = rebuild_term_block(board, ports)
    bd = Board(board)
    failed = terminate(bd, ports, vias)
    print("terminations: failed", failed or "none")
    log = [f"terminations: failed {' '.join(failed) or 'none'}"]
    tmp = dst + ".measure.kicad_pcb"
    tune, tgt, loaded = {}, None, {}
    for rnd in range(TUNE_ROUNDS):
        if rnd:
            reset_lead_ins(bd)
        failed, geo = lead_in(bd, sorted(nets), tune)
        print(f"lead-ins (pass {rnd}): failed", failed or "none")
        if failed:
            break
        meas, runs = measure(board, tmp)
        if tgt is None:
            tgt, off = targets(meas)
            print("  clock lead-in target %.1f ps" % tgt["CK0_P"])
        miss = {n: round(tgt[n] - meas[n][0], 1) for n in tgt if tgt[n] is not None}
        tune, worst, short = retune(tune, meas, tgt, geo)
        print(f"  pass {rnd}: worst miss {max(abs(v) for v in miss.values()):.1f} ps", miss)
        if worst <= 1.0:
            # the lead-ins meet their targets: each target then moves by what
            # centres the loaded skew of its net over U1..U9 (a lead-in runs
            # before the first DRAM, so it shifts every arrival alike)
            loaded = loaded_skew(runs)
            shift = {n: -(max(r) + min(r)) / 2 for n, r in loaded.items()}
            print("  loaded skew to CK0: worst %.1f ps, centring shift up to %.1f ps"
                  % (max(abs(x) for r in loaded.values() for x in r), max(abs(v) for v in shift.values())))
            if max(abs(v) for v in shift.values()) > LOAD_TOL:
                tgt = {n: (t + shift.get(n, 0.0) if t is not None else None) for n, t in tgt.items()}
                tune, worst, short = retune(tune, meas, tgt, geo)
                worst = max(worst, 2.0)
        if short > 0.5:
            # a net cannot be made short enough: every target rises with it
            tgt = {n: (t + short if t is not None else None) for n, t in tgt.items()}
            print(f"  targets raised by {short:.1f} ps")
            tune, worst, _ = retune(tune, meas, tgt, geo)
            worst = max(worst, 2.0)
        if worst <= 1.0:
            break
    if not failed:
        with open(os.path.join(D.HERE, "ca-tune.json"), "w") as f:
            json.dump({"targets_ps": tgt, "tune": tune}, f, indent=1, sort_keys=True)
        sk = skew_table(meas)
        worst = max(abs(x) for r in sk.values() for x in r)
        lw = max(abs(x) for r in loaded_skew(runs).values() for x in r)
        print("  skew to CK0 at U1..U9 (ps): worst %.1f unloaded, %.1f loaded" % (worst, lw))
        log.append(f"contact to U1 lead-ins: failed none, worst skew to CK0 at U1..U9 {lw:.1f} ps "
                   f"with the DRAM loading ({worst:.1f} ps unloaded)")
    else:
        log.append(f"contact to U1 lead-ins: failed {' '.join(failed)}")
    for net in ("VREFCA", "VPP"):
        left = supply_tree(bd, net)
        print(f"{net} tree: failed", left or "none")
        log.append(f"{net} tree: failed {', '.join(left) or 'none'}")
    connect_return_caps(board)
    # the router's log lists its own command/address failures; this rebuild
    # replaces all of that copper, so its outcome follows in the same file
    with open(os.path.join(D.HERE, "..", "docs", "routing-log.txt"), "a") as f:
        f.write("command/address rebuild (ca_bus.py) replaces the command/address, VPP and VREFCA copper above\n")
        f.write("".join(line + "\n" for line in log))
    # the measuring copy, and the project file KiCad writes next to it
    for f in (tmp,) + tuple(os.path.splitext(tmp)[0] + e for e in (".kicad_pro", ".kicad_prl")):
        if os.path.exists(f):
            os.remove(f)
    P.SaveBoard(dst, board)
    print("board written to", dst)


TUNE_ROUNDS = 10
LOAD_TOL = 1.0               # ps: loaded skew centring left after the last pass


if __name__ == "__main__":
    main()
