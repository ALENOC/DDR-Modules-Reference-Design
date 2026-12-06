"""Periodic command/address cell: one fly-by hop routed once, used at every DRAM.

The eight DRAMs sit in two groups of four with the same package, rotation and
fan-out, so the copper between two neighbouring packages can be the same at
every position. This script routes that copper once on a periodic cell (one
package pitch wide, the column at the middle of the gap between packages
wraps around to the other side) and writes it as a template that ca_bus.py
places at every package.

Each fly-by net becomes a loop that leaves its fan-out via, runs once around
the cell and comes back to the same via one pitch further: the hop from one
DRAM to the next. A hop stays on one of the three stripline layers (In2.Cu,
In4.Cu, In5.Cu), so the only vias on a fly-by chain are the DRAM fan-out vias
and equal length means equal delay on one layer. Between layers the velocity
differs slightly (6.95 ps/mm on In2, 7.0 on In4 and In5, ca_bus.VEL), and the
lead-ins of ca_bus.py tune the delay from the measured board.
Where the package pitch is 9.4 mm the hop is cut in the middle of the gap and
0.1 mm of track is added there. VPP and VREFCA are supply and reference nets,
branches are allowed there, and ca_bus.py routes them outside this cell.

Loops on one layer cannot cross, so they are stacked: each layer holds an
ordered set of loops, routed top to bottom with an octilinear A* that turns by
45 degrees per step only (no square or acute corners) and pays for every turn.

The layer, order and channel choice of every loop is searched once by
simulated annealing (--anneal) and kept in ca-assign.json.

usage: ca_cell.py [--anneal] [BOARD] [OUT_JSON]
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
from ddrgen import astar_oct as AO  # noqa: E402

O = 50.0                 # board origin offset of the generator (mm)
STEP = 0.1               # grid (mm)
PERIOD = round(D.DRAM_PITCH / STEP)
X0 = round(-(PERIOD // 2) * STEP, 2)   # column 0 relative to the package centre
Y0 = -13.6               # y of row 0 relative to the package centre (0.4 mm below the top edge)
NY = 192                 # rows: down to +5.5 (see YMAX)
YMAX = {"In2.Cu": 5.5, "In4.Cu": 1.7, "In5.Cu": 5.5}   # In4 carries DQ escapes below +1.8
VPP_KEEP_Y = 15.8        # VPP copper entirely below this board y is the data side bus, kept
W = 0.1                  # track width
CLR = 0.1                # clearance
EPS = 0.004
LAYERS = ["In2.Cu", "In4.Cu", "In5.Cu"]
RIPPED = set(D.CA_FLYBY) | {"VPP", "VREFCA"}
TT2 = 4.0                # other net track centres closer than sqrt(TT2) cells are blocked
TURN = 0.6
MIN_RUN = 3              # cells: two bends are at least 0.3 mm apart


def ripped(t):
    """Tracks and vias that the command/address rebuild replaces."""
    n = t.GetNetname()
    if n not in RIPPED:
        return False
    if n == "VPP":
        if t.GetClass() == "PCB_VIA":
            return mm(t.GetPosition().y) - O < VPP_KEEP_Y
        return min(mm(t.GetStart().y), mm(t.GetEnd().y)) - O < VPP_KEEP_Y
    return True


def lid(name):
    return {"F.Cu": P.F_Cu, "In2.Cu": P.In2_Cu, "In4.Cu": P.In4_Cu, "In5.Cu": P.In5_Cu, "B.Cu": P.B_Cu}[name]


def mm(v):
    return v / 1e6


def cell_xy():
    xs = X0 + STEP * np.arange(PERIOD)
    ys = Y0 + STEP * np.arange(NY)
    return np.meshgrid(xs, ys)


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    ll = dx * dx + dy * dy
    if ll == 0:
        return np.hypot(px - ax, py - ay)
    t = np.clip(((px - ax) * dx + (py - ay) * dy) / ll, 0, 1)
    return np.hypot(ax + t * dx - px, ay + t * dy - py)


def fanout_vias():
    """{net: [(x, y) relative to the package centre]} for the fan-out vias of every ball."""
    ref = "U2"
    cx, cy = D.dram_center(ref)
    out = {}
    for ball, net in D.BY_REF[ref].pins.items():
        if not net:
            continue
        bx, by = D.ball_xy(ref, ball)
        ox, oy = G.fanout_offset(ball)
        out.setdefault(net, []).append((round(bx + ox - cx, 3), round(by + oy - cy, 3)))
    return out


def obstacles(board):
    """Per layer, a list of obstacle shapes relative to the package centre, the
    union over all eight packages: ("via", x, y, r), ("seg", ax, ay, bx, by, hw),
    ("rect", x, y, hx, hy). The fan-out vias of the rerouted nets come from the
    generator, the rest from the board."""
    obs = {L: [] for L in LAYERS}
    keep = set()
    centres = [D.dram_center(r) for r in D.FLYBY_ORDER]
    x_min, x_max = (X0 - 0.3, X0 + (PERIOD - 1) * STEP + 0.3) if D.WIDE else (-4.9, 4.9)

    def near(x, y):
        res = []
        for cx, cy in centres:
            rx, ry = x - cx, y - cy
            if x_min <= rx <= x_max and Y0 - 0.5 <= ry <= Y0 + NY * STEP + 0.5:
                res.append((rx, ry))
        return res
    for t in board.GetTracks():
        n = t.GetNetname()
        if t.GetClass() == "PCB_VIA":
            if ripped(t):
                continue
            p = t.GetPosition()
            for rx, ry in near(mm(p.x) - O, mm(p.y) - O):
                for L in LAYERS:
                    obs[L].append(("via", rx, ry, mm(t.GetWidth(P.F_Cu)) / 2))
            continue
        if ripped(t):
            continue
        ln = board.GetLayerName(t.GetLayer())
        ln = {"SIG2": "In2.Cu", "SIG4": "In4.Cu", "SIG5": "In5.Cu"}.get(ln, ln)
        if ln not in obs:
            continue
        a, b = t.GetStart(), t.GetEnd()
        ax, ay, bx, by = mm(a.x) - O, mm(a.y) - O, mm(b.x) - O, mm(b.y) - O
        for cx, cy in centres:
            if max(ax, bx) - cx < x_min or min(ax, bx) - cx > x_max:
                continue
            obs[ln].append(("seg", ax - cx, ay - cy, bx - cx, by - cy, mm(t.GetWidth()) / 2))
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            for L in LAYERS:
                if not pad.IsOnLayer(lid(L)):
                    continue
                bb = pad.GetBoundingBox()
                hx, hy = mm(bb.GetWidth()) / 2, mm(bb.GetHeight()) / 2
                px, py = mm(bb.GetCenter().x) - O, mm(bb.GetCenter().y) - O
                for rx, ry in near(px, py):
                    obs[L].append(("rect", rx, ry, hx, hy, pad.GetNetname(), fp.GetReference()))
    for net, vs in fanout_vias().items():
        if net not in RIPPED:
            continue
        for vx, vy in vs:
            for L in LAYERS:
                obs[L].append(("fvia", vx, vy, 0.2, net))
    return obs


def free_mask(obs, layer, own_net=None):
    """Cells of the periodic cell where a 0.1 mm track centre keeps clearance
    to every obstacle (own net vias and pads excepted)."""
    X, Y = cell_xy()
    ok = Y <= YMAX[layer] + 1e-6
    need_t = CLR + W / 2 + EPS
    for o in obs[layer]:
        for shift in (-PERIOD * STEP, 0.0, PERIOD * STEP):
            if o[0] in ("via", "fvia"):
                if o[0] == "fvia" and o[4] == own_net:
                    continue
                x, y, r = o[1] + shift, o[2], o[3]
                if x < X0 - 1 or x > X0 + PERIOD * STEP + 1:
                    continue
                ok &= np.hypot(X - x, Y - y) >= r + need_t
            elif o[0] == "seg":
                ax, ay, bx, by, hw = o[1] + shift, o[2], o[3] + shift, o[4], o[5]
                if max(ax, bx) < X0 - 1 or min(ax, bx) > X0 + PERIOD * STEP + 1:
                    continue
                ok &= seg_dist(X, Y, ax, ay, bx, by) >= hw + need_t
            else:
                x, y, hx, hy, net = o[1] + shift, o[2], o[3], o[4], o[5]
                if net == own_net and own_net is not None:
                    continue
                if x < X0 - 1 or x > X0 + PERIOD * STEP + 1:
                    continue
                dx = np.maximum(np.abs(X - x) - hx, 0)
                dy = np.maximum(np.abs(Y - y) - hy, 0)
                ok &= np.hypot(dx, dy) >= need_t
    return ok


def cell_of(x, y):
    return int(round((x - X0) / STEP)), int(round((y - Y0) / STEP))


class Loop:
    def __init__(self, net, layers, points):
        self.net = net
        self.layers = layers        # allowed layers
        self.points = points        # [(x, y) rel] waypoints: first is the anchor via
        self.layer = None
        self.cells = None           # unrolled path cells (u, j) with u = periodic x + k * PERIOD
        self.fp = None


DISC = [(dx, dy) for dx in range(-3, 4) for dy in range(-3, 4) if dx * dx + dy * dy <= TT2]


def footprint(cells):
    s = set()
    for u, j in cells:
        for dx, dy in DISC:
            jj = j + dy
            if 0 <= jj < NY:
                s.add(((u + dx) % PERIOD, jj))
    return s


def route_loop(lp, L, ok_periodic, cost_periodic, turn=None):
    """Route one loop on layer L through its waypoints on the unrolled cell.
    Returns the unrolled cells or None."""
    anchor = cell_of(*lp.points[0])
    u0 = anchor[0]
    cols = [(u0 + k) % PERIOD for k in range(PERIOD + 1)]
    ok = ok_periodic[:, cols].copy()
    cost = cost_periodic[:, cols].copy()
    # the first and last column only hold the anchor via itself
    ok[:, 0] = False
    ok[:, -1] = False
    ok[anchor[1], 0] = True
    ok[anchor[1], -1] = True
    us = [k for k, c in enumerate(cols) if c == PERIOD - 1]
    seam = (us[0], us[0] + 2) if us and us[0] + 1 < len(cols) else None
    wps = [(0, anchor[1])]
    for (x, y) in lp.points[1:]:
        i, j = cell_of(x, y)
        wps.append(((i - u0) % PERIOD, j))
    wps.sort()
    wps.append((PERIOD, anchor[1]))
    cells = []
    for (a, b) in zip(wps, wps[1:]):
        okl = ok.copy()
        okl[b[1], b[0]] = True
        okl[a[1], a[0]] = True
        path = AO.astar(okl, cost, [a], [b], turn=TURN if turn is None else turn, min_run=MIN_RUN)
        if path is None:
            return None
        cells += path[1:] if cells else path
    return [(u0 + u, j) for u, j in cells]


def column_slots(ok, i, j):
    """Tracks (at 0.3 mm pitch) that fit in column i above and below row j."""
    col = ok[:, i].copy()
    col[j] = False
    runs, s0 = [], None
    for jj, v in enumerate(col):
        if v and s0 is None:
            s0 = jj
        if not v and s0 is not None:
            runs.append((s0, jj - 1))
            s0 = None
    if s0 is not None:
        runs.append((s0, len(col) - 1))
    above = sum((b - a) // 3 + 1 for a, b in runs if b < j)
    below = sum((b - a) // 3 + 1 for a, b in runs if a > j)
    return above, below


ROW0 = -5.2             # y of the top command via row (N), rows every 0.8 mm down to F
NROWS = 8
SIDES = {"left": (-3.95, -1.65), "right": (1.65, 3.95)}
LEN_W = 1.0              # annealing weight of the estimated hop length spread (per mm)
GAP_SHIFT = 1.7          # mm: lane change in the gap between two packages (outer via
                         # columns 2.1 mm apart, a 45 degree track 0.35 mm from both
                         # columns has about 1.9 mm of travel)
LANES = {}               # (layer, side) -> {"strip": [y...], "wide": [y...]} measured in main()


def measure_lanes(obs):
    """Stacked lanes per layer and side: rows that are free across the whole
    side (all three via columns), 0.3 mm apart, upwards from the strip line
    above the top via row and downwards from the line below the last command
    row."""
    X, Y = cell_xy()
    for L in LAYERS:
        ok = free_mask(obs, L, None)
        for side, (a, b) in SIDES.items():
            cols = (X[0] >= a) & (X[0] <= b)
            free_row = ok[:, cols].all(axis=1)
            ys = Y[:, 0]
            strip, wide = [], []
            y = channel_y(0)
            while y >= Y0 - 1e-6:
                j = int(round((y - Y0) / STEP))
                if free_row[j] and (not strip or strip[-1] - y >= 0.3 - 1e-6):
                    strip.append(round(y, 2))
                y -= STEP
            y = channel_y(NROWS)
            while y <= YMAX[L] + 1e-6:
                j = int(round((y - Y0) / STEP))
                if j < NY and free_row[j] and (not wide or y - wide[-1] >= 0.3 - 1e-6):
                    wide.append(round(y, 2))
                y += STEP
            LANES[(L, side)] = {"strip": strip, "wide": wide}


def via_row(y):
    return int(round((y - ROW0) / 0.8))


def side_of(x):
    for s, (a, b) in SIDES.items():
        if a <= x <= b:
            return s
    return None


def channel_y(k):
    """Centre line of channel k: 0 is the strip above the via rows, 1 to 7 run
    between via rows, 8 is below the last command row."""
    return ROW0 - 0.4 + 0.8 * k


def side_channels(order):
    """Lane of every loop of one layer (top to bottom order) across the via
    columns on both sides of the package: {side: [(channel, y) or None]}.
    Inside the via columns a channel between two via rows holds one track and
    a loop cannot change channel, so the channels follow the order of the
    loops, a loop sits next to its own via row (above it or below it, lp.vbit),
    below the vias of the loops ranked above it and above the vias of the loops
    ranked below it. On the side without its via a loop takes the channel
    lp.off channels from the one on the via side, clamped to what is free. The
    strip above the vias and the channel below them hold stacked lanes."""
    vias = {sd: [] for sd in SIDES}
    for k, lp in enumerate(order):
        vias[side_of(lp.points[0][0])].append((k, via_row(lp.points[0][1])))
    chans = {sd: [] for sd in SIDES}
    prev = {sd: -1 for sd in SIDES}

    def bounds(sd, k):
        p = prev[sd]
        lb = 0 if p < 0 else (p + 1 if 1 <= p <= NROWS - 1 else p)
        ub = NROWS
        own = None
        for m, r in vias[sd]:
            if m < k:
                lb = max(lb, r + 1)
            elif m > k:
                ub = min(ub, r)
            else:
                own = r
        return lb, ub, own

    for k, lp in enumerate(order):
        vs = side_of(lp.points[0][0])
        os_ = "left" if vs == "right" else "right"
        lb, ub, own = bounds(vs, k)
        first = own + getattr(lp, "vbit", 0)
        cv = next((c for c in (first, 2 * own + 1 - first) if lb <= c <= ub), None)
        lbo, ubo, _ = bounds(os_, k)
        co = None
        if cv is not None and lbo <= ubo:
            co = min(max(cv + getattr(lp, "off", 0), lbo), ubo)
        for sd, c in ((vs, cv), (os_, co)):
            chans[sd].append(c)
            if c is not None:
                prev[sd] = c
    out = {}
    for sd in SIDES:
        lanes = LANES[(order[0].layer, sd)] if order else None
        ch = chans[sd]
        res = [None] * len(order)
        strip = [k for k, c in enumerate(ch) if c == 0]
        wide = [k for k, c in enumerate(ch) if c == NROWS]
        for k, c in enumerate(ch):
            if c is None:
                continue
            if c == 0:
                m = len([q for q in strip if q > k])
                if m < len(lanes["strip"]):
                    res[k] = (0, lanes["strip"][m])
            elif c == NROWS:
                m = len([q for q in wide if q < k])
                if m < len(lanes["wide"]) - 1:      # keep one lane of margin
                    res[k] = (NROWS, lanes["wide"][m])
            else:
                res[k] = (c, channel_y(c))
        out[sd] = res
    return out


def est_lengths(order):
    """Estimated hop length of every loop of one layer from its channels: one
    pitch plus the 45 degree detours, 0.414 mm per mm of vertical travel (to
    its channel and back at the via, and across the corridor and the gap).
    None for loops without a channel pair."""
    ch = side_channels(order)
    out = []
    for lp, a, b in zip(order, ch["left"], ch["right"]):
        if a is None or b is None:
            out.append(None)
            continue
        vy = lp.points[0][1]
        own = a if side_of(lp.points[0][0]) == "left" else b
        out.append(PERIOD * STEP + (math.sqrt(2) - 1) * (2 * abs(vy - own[1]) + 2 * abs(a[1] - b[1])))
    return out


def spread_of(est):
    """Length objective: sum of the deviations of the estimated hop lengths
    from their median (mm)."""
    if not est:
        return 0.0
    v = sorted(est.values())
    med = v[len(v) // 2]
    return sum(abs(e - med) for e in v)


def channel_fails(order):
    ch = side_channels(order)
    return [lp for lp, a, b in zip(order, ch["left"], ch["right"])
            if a is None or b is None or abs(a[1] - b[1]) > GAP_SHIFT + 1e-6]


ANNEAL_STEPS = 300000
SEEDS = 16


def assign_layers(loops, seed=1, steps=ANNEAL_STEPS):
    """Layer, top to bottom order and channel choices of the loops, searched
    by simulated annealing in two phases: first until every loop has a channel
    on both sides of the package, then, keeping that, for equal estimated hop
    lengths (spread_of)."""
    import random
    rnd = random.Random(seed)
    lay = {lp.net: (lp.layers[0] if len(lp.layers) == 1 else rnd.choice(lp.layers[:2])) for lp in loops}
    pri = {lp.net: rnd.random() for lp in loops}

    def order_of(L):
        mem = [lp for lp in loops if lay[lp.net] == L]
        return sorted(mem, key=lambda lp: (via_row(lp.points[0][1]), pri[lp.net]))

    def evaluate():
        fails = 0
        est = {}
        for L in LAYERS:
            order = order_of(L)
            for lp in order:
                lp.layer = L
            fails += len(channel_fails(order))
            est.update({lp.net: e for lp, e in zip(order, est_lengths(order)) if e is not None})
        return fails, spread_of(est)

    def snap():
        return dict(lay), dict(pri), {lp.net: (lp.vbit, lp.off) for lp in loops}

    def move():
        lp = rnd.choice(loops)
        old = (lp, lay[lp.net], pri[lp.net], lp.vbit, lp.off)
        u = rnd.random()
        if len(lp.layers) > 1 and u < 0.35:
            lay[lp.net] = rnd.choice([L for L in lp.layers if L != lay[lp.net]])
        elif u < 0.65:
            pri[lp.net] = rnd.random()
        elif u < 0.8:
            lp.vbit = 1 - lp.vbit
        else:
            lp.off = rnd.choice([o for o in (-2, -1, 0, 1, 2) if o != lp.off])
        return old

    def undo(old):
        lp, lay[lp.net], pri[lp.net], lp.vbit, lp.off = old

    for lp in loops:
        lp.vbit, lp.off = rnd.randint(0, 1), 0
    # phase 1: channels for every loop
    fails, spread = evaluate()
    T = 1.5
    n1 = steps // 3
    for step in range(n1):
        if fails == 0:
            break
        old = move()
        f, sp = evaluate()
        if f <= fails or rnd.random() < math.exp((fails - f) / T):
            fails, spread = f, sp
        else:
            undo(old)
        T = max(0.05, T * 0.9998)
    # phase 2: equal hop lengths, never losing a channel
    best = (fails, spread, snap())
    T = 0.6
    cool = (0.01 / 0.6) ** (1.0 / (0.8 * (steps - n1)))
    for step in range(steps - n1):
        old = move()
        f, sp = evaluate()
        if f <= fails and (sp <= spread or rnd.random() < math.exp((spread - sp) / T)):
            fails, spread = f, sp
            if (fails, spread) < best[:2]:
                best = (fails, spread, snap())
        else:
            undo(old)
        T = max(0.01, T * cool)
    lay, pri, bits = best[2]
    for lp in loops:
        lp.layer = lay[lp.net]
        lp.pri = pri[lp.net]
        lp.vbit, lp.off = bits[lp.net]
    return assign_fix(loops)


def assign_fix(loops):
    """Channels of the current assignment on every loop; returns the number of
    loops without a channel pair and the estimated length spread (sum over the
    loops of the longest estimate minus their own, mm)."""
    fails = 0
    est = {}
    for L in LAYERS:
        order = sorted([lp for lp in loops if lp.layer == L], key=lambda lp: (via_row(lp.points[0][1]), lp.pri))
        ch = side_channels(order)
        for k, lp in enumerate(order):
            lp.chan = {sd: ch[sd][k] for sd in SIDES}
        fails += len(channel_fails(order))
        est.update({lp.net: e for lp, e in zip(order, est_lengths(order)) if e is not None})
    return fails, round(spread_of(est), 2)


def route_layer(loops, ok_layer, layer):
    """Route the loops of one layer top to bottom. A ray from every other via of
    the layer keeps the order: a loop may not cross the column of a shallower
    via above it nor the column of a deeper via below it."""
    order = sorted([lp for lp in loops if lp.layer == layer],
                   key=lambda lp: (via_row(lp.points[0][1]), lp.pri))
    taken = np.zeros((NY, PERIOD), bool)
    X, Y = cell_xy()
    depth = 0.002 * (Y - Y0) / STEP
    failed = []
    for k, lp in enumerate(order):
        ok = ok_layer[(lp.net, layer)] & ~taken
        for m, other in enumerate(order):
            if other is lp:
                continue
            for p in other.points:
                i, j = cell_of(*p)
                if m < k:
                    ok[:j + 1, i] = False
                else:
                    ok[j:, i] = False
        # inside the via columns the loop keeps to its channel (near its own via
        # it may leave the channel to reach the via)
        vx, vy = lp.points[0]
        for side, (a, b) in SIDES.items():
            c = lp.chan.get(side)
            if c is None:
                continue
            yc = c[1]
            band = np.abs(Y - yc) < 0.05
            inside = (X >= a) & (X <= b)
            near_own = (np.abs(X - vx) <= 0.45) & (Y >= min(vy, yc) - 0.05) & (Y <= max(vy, yc) + 0.05)
            ok &= ~inside | band | near_own
        cells = route_loop(lp, layer, ok, depth)
        if cells is None:
            failed.append(lp.net)
            continue
        lp.cells = cells
        lp.fp = footprint(cells)
        for (i, j) in lp.fp:
            taken[j, i] = True
    return order, failed

TUNE_TOL = 0.04          # mm: hop length tolerance after tuning
OUT_TOL = 0.1            # mm: hops further than this from their loaded target get bumps
def loaded_ratio(layer, clock_mm, ref="In2.Cu"):
    """Hop length on layer whose delay with the DRAM load at its end equals
    that of a clock hop of clock_mm on ref, as a share of clock_mm. A loaded
    hop takes sqrt(L (C + c_dram)); the striplines differ in impedance (KiSI,
    si_flyby.LAYERS), so equal loaded delay is not equal length."""
    import si_flyby as S
    fb = S.FB.FlyBy(sections=[], layers=S.LAYERS)
    c_dram = fb.c_in_pf + fb.c_node_pf     # pF: DRAM input, pad and fan-out at the end of a hop

    def lc(name):
        lay = S.LAYERS[name]
        tpd = math.sqrt(lay.er_eff) / 0.299792458          # ps/mm
        return lay.z0 * tpd, tpd / lay.z0                  # pH/mm, pF/mm
    lr, cr = lc(ref)
    t2 = lr * clock_mm * (cr * clock_mm + c_dram)
    lx, cx = lc(layer)
    a, b = lx * cx, lx * c_dram
    return (-b + math.sqrt(b * b + 4 * a * t2)) / (2 * a) / clock_mm
DISC3 = [(dx, dy) for dx in range(-3, 4) for dy in range(-3, 4) if dx * dx + dy * dy <= 8]


def footprint3(cells):
    """Cells closer than 0.3 mm to the path: a tuning bump keeps 0.3 mm pitch
    (0.2 mm gap) to every other loop."""
    s = set()
    for u, j in cells:
        for dx, dy in DISC3:
            jj = j + dy
            if 0 <= jj < NY:
                s.add(((u + dx) % PERIOD, jj))
    return s


def smooth_layer(order, ok_layer, layer, turn=2.5, band=3):
    """Re-route every loop of the layer near its own path with a high price
    per turn, so that small jogs left by the first pass disappear."""
    X, Y = cell_xy()
    depth = 0.002 * (Y - Y0) / STEP
    for lp in order:
        if not lp.cells:
            continue
        others = set()
        for o in order:
            if o is not lp and o.cells:
                others |= footprint(o.cells)
        near = np.zeros((NY, PERIOD), bool)
        for u, j in lp.cells:
            for dx in range(-band, band + 1):
                for dy in range(-band, band + 1):
                    if 0 <= j + dy < NY:
                        near[j + dy, (u + dx) % PERIOD] = True
        ok = ok_layer[(lp.net, layer)] & near
        for (i, j) in others:
            ok[j, i] = False
        cells = route_loop(lp, layer, ok, depth, turn=turn)
        if cells is not None and length_mm(cells) <= length_mm(lp.cells) + 0.3:
            lp.cells = cells


def bends(cells):
    n = 0
    for a, b, c in zip(cells, cells[1:], cells[2:]):
        if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1]):
            n += 1
    return n


DIRS8 = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]


def bump_shapes(v):
    """Trapezoid bumps on a straight run of direction v: d steps turned 45
    degrees to one side, p steps along v, d steps turned 45 degrees to the
    other side. Returns (steps, d, p, span in run steps, extra length mm)."""
    k = DIRS8.index(v)
    out = []
    for side in (1, -1):
        w1 = DIRS8[(k + side) % 8]
        w2 = DIRS8[(k - side) % 8]
        for d in range(MIN_RUN, 9):
            for p in range(MIN_RUN, 30):
                st = [w1] * d + [v] * p + [w2] * d
                diag = v[0] != 0 and v[1] != 0
                span = d + p if diag else 2 * d + p
                extra = STEP * (d * (2 - math.sqrt(2)) if diag else 2 * d * (math.sqrt(2) - 1))
                out.append((st, d, p, span, extra))
    return out


BUMPS = {v: bump_shapes(v) for v in DIRS8}


def bump_candidates(lp, okn, others, deficit):
    """Trapezoid bumps on the straight runs of lp.cells, at least MIN_RUN
    cells away from the bends of the run, that stay on free cells of the net
    and keep 0.3 mm from the rest of the loop. others: cells taken by other
    loops (None: ignore them). Yields (a, span, new cells, extra, d, p,
    margin)."""
    cells = lp.cells
    n = len(cells)
    k = 1
    while k < n:
        v = (cells[k][0] - cells[k - 1][0], cells[k][1] - cells[k - 1][1])
        e = k
        while e + 1 < n and (cells[e + 1][0] - cells[e][0], cells[e + 1][1] - cells[e][1]) == v:
            e += 1
        run = (k - 1, e)       # cells[k-1] .. cells[e] on one straight line
        for st, d, p, span, extra in BUMPS[v]:
            if extra > deficit + TUNE_TOL:
                continue
            for a in range(run[0] + MIN_RUN, run[1] - span - MIN_RUN + 1):
                u, j = cells[a]
                new = []
                ok = True
                for sx_, sy_ in st:
                    u += sx_
                    j += sy_
                    if not (0 <= j < NY) or not okn[j, u % PERIOD] or \
                            (others is not None and (u % PERIOD, j) in others):
                        ok = False
                        break
                    new.append((u, j))
                if not ok or new[-1] != cells[a + span]:
                    continue
                own = set()
                for c in cells[:max(0, a - 3)] + cells[a + span + 4:]:
                    for ddx, ddy in DISC3:
                        own.add(((c[0] + ddx) % PERIOD, c[1] + ddy))
                if any((c[0] % PERIOD, c[1]) in own for c in new):
                    continue
                margin = min(a - run[0], run[1] - (a + span))
                yield a, span, new, extra, d, p, margin
        k = e + 1


def bump_score(deficit, extra, d, p, margin):
    return (round(abs(deficit - extra) / 0.02), 0 if margin >= 6 else 1, d, -p)


def tune_layer(order, ok_layer, layer, target, tol=TUNE_TOL, nets=None):
    """Length tuning of one layer: trapezoid bumps (45 degree sides) on
    straight horizontal runs until every loop is within TUNE_TOL of the
    target hop length. A loop with no free room beside it first pushes its
    neighbour (the neighbour is routed again around the bump, and only when
    it needs at least that much length itself)."""
    X, Y = cell_xy()
    depth = 0.002 * (Y - Y0) / STEP

    def fp_of(skip):
        s = set()
        for o in order:
            if o.cells and o not in skip:
                s |= footprint3(o.cells)
        return s

    def deficit(lp):
        return target - length_mm(lp.cells)

    def individual(lp):
        best = None
        others = fp_of([lp])
        for a, span, new, extra, d, p, margin in bump_candidates(lp, ok_layer[(lp.net, layer)], others, deficit(lp)):
            sc = bump_score(deficit(lp), extra, d, p, margin)
            if best is None or sc < best[0]:
                best = (sc, a, span, new)
        return best

    def apply(lp, a, span, new):
        lp.cells = lp.cells[:a + 1] + new[:-1] + lp.cells[a + span:]

    live = [lp for lp in order if lp.cells]
    todo = [lp for lp in live if nets is None or lp.net in nets]
    stuck = [lp for lp in todo if deficit(lp) > tol and individual(lp) is None]
    for lp in sorted(stuck, key=lambda l: -deficit(l)):
        for _ in range(6):
            dx_ = deficit(lp)
            if dx_ <= tol:
                break
            best = None
            for a, span, new, extra, d, p, margin in bump_candidates(lp, ok_layer[(lp.net, layer)], None, dx_):
                if extra < 0.15:
                    continue
                nper = {(c[0] % PERIOD, c[1]) for c in new}
                hit = [o for o in live if o is not lp and nper & footprint3(o.cells)]
                if len(hit) != 1 or deficit(hit[0]) < extra - TUNE_TOL:
                    continue
                y = hit[0]
                trial = lp.cells[:a + 1] + new[:-1] + lp.cells[a + span:]
                blocked = set()
                for o in live:
                    if o is not lp and o is not y:
                        blocked |= footprint(o.cells)
                blocked |= footprint3(trial)
                win = np.zeros((NY, PERIOD), bool)
                rad = d + 5
                for u, j in y.cells:
                    win[max(0, j - rad):min(NY, j + rad + 1), [(u + q) % PERIOD for q in range(-rad, rad + 1)]] = True
                oky = ok_layer[(y.net, layer)] & win
                for (i, j) in blocked:
                    oky[j, i] = False
                ycells = route_loop(y, layer, oky, depth, turn=2.5)
                if ycells is None:
                    continue
                ey = length_mm(ycells) - length_mm(y.cells)
                if ey < -1e-6 or ey > deficit(y) + TUNE_TOL:
                    continue
                sc = bump_score(dx_, extra, d, p, margin)
                if best is None or sc < best[0]:
                    best = (sc, a, span, new, y, ycells)
            if best is None:
                break
            _, a, span, new, y, ycells = best
            apply(lp, a, span, new)
            y.cells = ycells
    for _ in range(3):
        for lp in sorted(todo, key=lambda l: length_mm(l.cells)):
            for _ in range(12):
                if deficit(lp) <= tol:
                    break
                best = individual(lp)
                if best is None:
                    break
                apply(lp, *best[1:])
    return [(lp.net, round(length_mm(lp.cells), 3)) for lp in order if lp.cells]

def length_mm(cells):
    return STEP * sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(cells, cells[1:]))


_LOOPS = None


def _anneal(seed):
    fails, spread = assign_layers(_LOOPS, seed)
    return fails, spread, {lp.net: (lp.layer, lp.pri, lp.vbit, lp.off) for lp in _LOOPS}


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    board_path = args[0] if args else G.PCB_PATH
    out = args[1] if len(args) > 1 else os.path.join(D.HERE, "ca-cell.json")
    board = P.LoadBoard(board_path)
    obs = obstacles(board)
    fv = fanout_vias()
    loops = []
    for net in D.CA_FLYBY:
        lay = list(LAYERS)
        if net == "CK0_P":
            lay = ["In2.Cu"]
        if net == "CK0_N":
            lay = ["In2.Cu"]
        loops.append(Loop(net, lay, [fv[net][0]]))
    measure_lanes(obs)
    print("stacked lanes (strip, wide):", {f"{L[:3]} {sd}": (len(v["strip"]), len(v["wide"])) for (L, sd), v in LANES.items()})
    ok_layer = {}
    for lp in loops:
        for L in lp.layers:
            ok_layer[(lp.net, L)] = free_mask(obs, L, lp.net)
    assign_path = os.path.join(D.HERE, "ca-assign.json")
    if os.path.exists(assign_path) and "--anneal" not in sys.argv:
        with open(assign_path) as f:
            saved = json.load(f)
        for lp in loops:
            lp.layer, lp.pri, lp.vbit, lp.off = saved[lp.net]
        print("layer assignment from", os.path.basename(assign_path), assign_fix(loops))
    else:
        global _LOOPS
        _LOOPS = loops
        import multiprocessing as mp
        with mp.get_context("fork").Pool(min(SEEDS, os.cpu_count() or 1)) as pool:
            runs = pool.map(_anneal, range(1, SEEDS + 1))
        best = None
        for seed, (fails, spread, snap) in enumerate(runs, 1):
            print(f"seed {seed}: {fails} loops without a channel, estimated spread {spread} mm", flush=True)
            if best is None or (fails, spread) < best[0]:
                best = ((fails, spread), snap)
        for lp in loops:
            lp.layer, lp.pri, lp.vbit, lp.off = best[1][lp.net]
        print("layer assignment:", assign_fix(loops))
        with open(assign_path, "w") as f:
            json.dump({lp.net: [lp.layer, lp.pri, lp.vbit, lp.off] for lp in loops}, f, indent=1)
    print({L: sum(1 for lp in loops if lp.layer == L) for L in LAYERS})
    failed = []
    for L in LAYERS:
        order, f = route_layer(loops, ok_layer, L)
        failed += f
        print(L, "top to bottom:", " ".join(f"{lp.net}[{(lp.chan.get('left') or ('x',))[0]},{(lp.chan.get('right') or ('x',))[0]}]" for lp in order),
              "| failed:", " ".join(f) or "none")
    for L in LAYERS:
        order = [lp for lp in loops if lp.layer == L]
        before = sum(bends(lp.cells) for lp in order if lp.cells)
        smooth_layer(order, ok_layer, L)
        print(L, "bends before/after smoothing:", before, sum(bends(lp.cells) for lp in order if lp.cells))
    for L in LAYERS:
        order = sorted([lp for lp in loops if lp.layer == L], key=lambda lp: (via_row(lp.points[0][1]), lp.pri))
        print("est/natural", L, " ".join(f"{lp.net}={e:.2f}/{length_mm(lp.cells):.2f}" for lp, e in zip(order, est_lengths(order)) if lp.cells and e))
    print("natural:", " ".join(f"{lp.net}={length_mm(lp.cells):.2f}" for lp in sorted(loops, key=lambda l: -length_mm(l.cells) if l.cells else 0) if lp.cells))
    # Hop length matching. What counts is the delay of every hop with the
    # DRAM load at its end against the clock hop: the clock pair is matched to
    # 0.05 mm, and the command/address loops further than OUT_TOL from their
    # loaded target (the clock hop on In2, 0.968 of it on In4 and In5, see
    # loaded_ratio) get bumps. The clock hop target is swept in 0.06 mm steps
    # and the best result kept (pair match first, then the worst hop, then
    # the number of bends). What is left is centred by the contact to U1
    # runs (ca_bus.py).
    snap = {lp.net: list(lp.cells) for lp in loops if lp.cells}
    pn = [lp for lp in loops if lp.net in ("CK0_P", "CK0_N")]
    t0 = max(length_mm(lp.cells) for lp in pn)
    best = None
    for k in range(10):
        target = t0 + 0.06 * k
        for lp in loops:
            if lp.net in snap:
                lp.cells = list(snap[lp.net])
        tune_layer([lp for lp in loops if lp.layer == "In2.Cu"], ok_layer, "In2.Cu", target,
                   tol=0.03, nets={"CK0_P", "CK0_N"})
        ck = sum(length_mm(lp.cells) for lp in pn) / 2
        goal = {L: ck * loaded_ratio(L, ck) for L in LAYERS}
        for L in LAYERS:
            tune_layer([lp for lp in loops if lp.layer == L], ok_layer, L, goal[L], tol=OUT_TOL,
                       nets={lp.net for lp in loops if lp.net not in ("CK0_P", "CK0_N")})
        dpn = abs(length_mm(pn[0].cells) - length_mm(pn[1].cells))
        worst = max(abs(length_mm(lp.cells) - goal[lp.layer]) for lp in loops if lp.cells)
        nb = sum(bends(lp.cells) for lp in loops if lp.cells)
        print(f"  target {target:.3f}: clock {ck:.3f} pair {dpn:.3f} worst {worst:.3f} bends {nb}")
        key = (dpn > 0.05 + 1e-9, round(worst, 2), nb)
        if best is None or key < best[0]:
            best = (key, {lp.net: list(lp.cells) for lp in loops if lp.cells}, ck)
        if D.WIDE and dpn <= 0.05 and worst <= 0.25:
            break
    for lp in loops:
        if lp.net in best[1]:
            lp.cells = best[1][lp.net]
    ck = best[2]
    goal = {L: ck * loaded_ratio(L, ck) for L in LAYERS}
    print(f"hop lengths against their loaded target (clock {ck:.3f} mm, "
          + ", ".join(f"{L} {g:.3f}" for L, g in goal.items()) + "):",
          " ".join(f"{lp.net}={length_mm(lp.cells) - goal[lp.layer]:+.2f}" for lp in loops if lp.cells))
    res = {"period": PERIOD, "step": STEP, "x0": X0, "y0": Y0, "clock_hop_mm": round(ck, 3),
           "loops": {lp.net: {"layer": lp.layer,
                              "cells": lp.cells,
                              "length_mm": round(length_mm(lp.cells), 3)} for lp in loops if lp.cells}}
    with open(out, "w") as f:
        json.dump(res, f)
    for lp in sorted(loops, key=lambda l: -length_mm(l.cells) if l.cells else 0):
        if lp.cells:
            print(f"  {lp.net:10s} {lp.layer:7s} {length_mm(lp.cells):6.2f} mm")


if __name__ == "__main__":
    main()
