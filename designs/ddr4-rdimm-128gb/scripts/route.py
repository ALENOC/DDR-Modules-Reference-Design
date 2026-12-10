"""Grid router for the DDR4 RDIMM 128GB board.

A deterministic A* router on a 0.05 mm grid over the eight signal layers of
the 12 copper stackup (F.Cu, In2.Cu, In3.Cu, In5.Cu, In6.Cu, In8.Cu, In9.Cu,
B.Cu; In1/In7 GND and In4/In10 VDD are planes). Written for this card, not as
a general autorouter:

  * the register U1 sits in the central bay and drives the command/address
    fly-by nets under the RDIMM dual-branch topology: each CA net is a pair
    of symmetric branches out of U1 (one through the chip columns left of
    the bay, one through the columns right), each ordered fly-by from the
    register outward, one segment at a time, and a segment may not touch
    earlier segments of the same net, so no T branches;
  * the DRAM-only nets (bank bits and die address without a register ball)
    and the per rank nets (CK, CS) are chains over their chips the same way;
  * the byte lane data nets are point to point trees between the four
    fan-out vias of one lane column (both package ranks share the bus);
  * the SPD bus and VDDSPD are small trees between U1 and the EEPROM U15;
  * the U15 ground pad lands on the GND planes through a via on the pad;
  * clearance is checked against real copper geometry (pads, tracks, vias,
    board edge) so the result passes KiCad DRC with the project rules.

The chains run on the six inner signal layers only: the outer copper stays
free for the fan-out dog-bones and for hand tuning. The result is a first
routing pass; length matching is tuned by hand afterwards.
"""

import heapq
import math
import os
import sys
import time

import numpy as np
import pcbnew as P

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
import gen_pcb  # noqa: E402
import project  # noqa: E402

GRID = 0.05
OX, OY = gen_pcb.OX, gen_pcb.OY
# twelve layer card: In1/In7 GND and In4/In10 VDD are planes; the eight signal
# layers below carry the routing. LAYERS holds them in stack order; the
# indices below refer to this list, not to the KiCad layer enum.
LAYERS = [P.F_Cu, P.In2_Cu, P.In3_Cu, P.In5_Cu, P.In6_Cu, P.In8_Cu, P.In9_Cu,
          P.B_Cu]
INNER = [1, 2, 3, 4, 5, 6]       # the chains live on the inner signal layers
CLR = 0.10                       # copper clearance (net classes)
TW = 0.10                        # routed track width
# keep-out around foreign copper for a track centre. The 0.05 mm grid is fine
# enough that the fan-out vias (0.4 mm, 0.8 mm staggered pitch) leave a
# 0.05 mm threading gap at the lane midpoints, which is exactly the copper
# clearance: no extra margin fits, so none is added.
INFL = CLR + TW / 2              # 0.15 mm
# slack on every keep-out stamp: the grid quantisation lets a track centre sit
# up to one cell outside the disc, so the stamps carry extra radius. It must
# stay at or below 0.04: the fan-out via field threads at a 0.40 mm midpoint
# (0.8 mm staggered pitch), and a stamp above that closes the last threading
# gap on every lane. Residual mask leaks are not a DRC risk any more: every
# commit goes through the exact copper check and is rejected instead.
STAMP = 0.04
VIA_COST = 12.0
EDGE_CLR = 0.25
# contact band: the pour/via keep-out over the gold fingers. No via may be
# placed inside it (KiCad rule area), so a track leaves a finger pad upwards
# and reaches a via only below this line.
BAND_TOP = D.CONTACT_TOP_Y - 0.25          # 28.40 mm, keep-out zone top
VIA_BAND_Y = BAND_TOP - 0.30               # via centres stay below this
RELEASE_PAD = 1.6                          # endpoint release radius for pad
                                           # endpoints (covers the finger pad
                                           # keep-out box half diagonal)
REQ_SLACK = 0.0                            # margin on the emit-time check; 0
# keeps the exact check at true clearance, so a track landing exactly on the
# 0.10 mm boundary is accepted (KiCad flags gap < clearance, not <=) instead of
# being thrown away as an open. Anything below true clearance is still rejected.
CHECK_EPS = 1e-7                           # mm; float-noise absorption on the
# emit-time check, 1000x below KiCad's 1 nm resolution, so it never lets a real
# shortfall through but accepts a track sitting exactly on the boundary.
# direction cost factors per layer: (horizontal, vertical, diagonal). Adjacent
# inner layers are made orthogonal (one prefers horizontal, the next vertical)
# so a pair of layers routing the same net at a via change runs H then V instead
# of two parallel runs stacking crosstalk: In2/In3, In5/In6, In8/In9. The outer
# copper keeps its factors for completeness.
DIRCOST = [(1.0, 1.0, 1.0),        # F.Cu
           (1.0, 1.2, 1.1),        # In2 horizontal
           (1.2, 1.0, 1.1),        # In3 vertical
           (1.0, 1.2, 1.1),        # In5 horizontal
           (1.2, 1.0, 1.1),        # In6 vertical
           (1.0, 1.2, 1.1),        # In8 horizontal
           (1.2, 1.0, 1.1),        # In9 vertical
           (1.15, 1.0, 1.1)]       # B.Cu

NX = int(math.ceil(D.CARD_W / GRID)) + 1
NY = int(math.ceil(D.CARD_H / GRID)) + 1

E = gen_pcb.EDGE

# 8-connected grid moves: (dy, dx)
MOVES = [(0, 1), (0, -1), (1, 0), (-1, 0),
         (1, 1), (1, -1), (-1, 1), (-1, -1)]


def c2mm(i):
    """Board mm of a grid cell centre."""
    return OX + i * GRID


def mm2c(v):
    """Grid cell of a board mm coordinate."""
    return int(round((v - OX) / GRID))


def disk(r_cells):
    out = []
    R = int(math.ceil(r_cells))
    for dy in range(-R, R + 1):
        for dx in range(-R, R + 1):
            if dx * dx + dy * dy <= r_cells * r_cells + 1e-9:
                out.append((dy, dx))
    return out


def erode(mask, offsets):
    out = mask.copy()
    H, W = mask.shape
    for dy, dx in offsets:
        if dy == 0 and dx == 0:
            continue
        sh = np.zeros_like(mask)
        ys = slice(max(0, -dy), H - max(0, dy))
        yd = slice(max(0, dy), H - max(0, -dy))
        xs = slice(max(0, -dx), W - max(0, dx))
        xd = slice(max(0, dx), W - max(0, -dx))
        sh[ys, xs] = mask[yd, xd]
        out &= sh
    return out


class Board:
    """The generated board as seen by the router: existing copper per layer
    (fan-out dog-bones, vias, pads) rasterised into keep-out masks, plus the
    net code of every item so foreign copper can be told from our own."""

    def __init__(self, path):
        self.b = P.LoadBoard(path)
        self.nets = {}
        nl = self.b.GetNetInfo()
        for i in range(nl.GetNetCount()):
            ni = nl.GetNetItem(i)
            self.nets[ni.GetNetname()] = ni
        self.occ = [np.zeros((NY, NX), dtype=bool) for _ in LAYERS]
        self.net_of = [np.zeros((NY, NX), dtype=np.int16) for _ in LAYERS]
        # wider keep-out discs for the A* via test (see _add)
        self.via_keep = [np.zeros((NY, NX), dtype=bool) for _ in LAYERS]
        self._rasterise()

    def _window(self, x0, x1, y0, y1):
        """Cell-centre coordinate grids for a cell window, clipped to the board."""
        x0 = max(0, x0)
        y0 = max(0, y0)
        x1 = min(NX - 1, x1)
        y1 = min(NY - 1, y1)
        if x1 < x0 or y1 < y0:
            return None, None, None, None
        xs = (np.arange(x0, x1 + 1) * GRID + OX)[None, :]
        ys = (np.arange(y0, y1 + 1) * GRID + OY)[:, None]
        return xs, ys, x0, y0

    def _apply(self, li, x0, y0, m, netcode, via):
        if via:
            self.via_keep[li][y0:y0 + m.shape[0], x0:x0 + m.shape[1]] |= m
        else:
            reg = self.occ[li][y0:y0 + m.shape[0], x0:x0 + m.shape[1]]
            reg |= m
            if netcode is not None:
                nreg = self.net_of[li][y0:y0 + m.shape[0], x0:x0 + m.shape[1]]
                nreg[:] = np.where(m, netcode, nreg)

    def _add(self, li, pts_mm, width, netcode):
        # Exact sub-cell keep-out: every cell is tested against the true item
        # geometry, not a disc snapped to the grid. Off-grid copper (fan-out
        # vias at arbitrary mm positions) would otherwise get a mask centre up
        # to half a cell diagonal (0.035 mm) away from the real item, which is
        # enough to leak the emit-time clearance check by a few microns.
        r = INFL + width / 2 + STAMP
        # A new via is a disc of radius VIA_D/2, not a track centre: its keep-out
        # against this item is wider (via radius + clearance + item half width).
        # occ/blocked stay track sized for track routing; via_keep carries the
        # wider disc so the A* via test does not drop a via onto foreign copper.
        rv = VIA_D / 2 + CLR + width / 2 + STAMP
        for a, c in zip(pts_mm, pts_mm[1:]):
            for rad, via in ((r, False), (rv, True)):
                R = int(math.ceil(rad / GRID))
                x0, x1, y0, y1 = (min(mm2c(a[0]), mm2c(c[0])) - R,
                                  max(mm2c(a[0]), mm2c(c[0])) + R,
                                  min(mm2c(a[1]), mm2c(c[1])) - R,
                                  max(mm2c(a[1]), mm2c(c[1])) + R)
                xs, ys, x0, y0 = self._window(x0, x1, y0, y1)
                if xs is None:
                    continue
                dx, dy = c[0] - a[0], c[1] - a[1]
                ll = dx * dx + dy * dy
                if ll == 0:
                    d2 = (xs - a[0]) ** 2 + (ys - a[1]) ** 2
                else:
                    t = ((xs - a[0]) * dx + (ys - a[1]) * dy) / ll
                    t = np.clip(t, 0.0, 1.0)
                    d2 = (xs - (a[0] + t * dx)) ** 2 + (ys - (a[1] + t * dy)) ** 2
                self._apply(li, x0, y0, d2 <= rad * rad + 1e-12,
                            netcode, via)

    def _add_rect(self, li, cx, cy, hx, hy, netcode):
        """Keep-out of a rectangular pad: exact distance from each cell centre
        to the pad rectangle, so off-grid pad centres (the edge connector
        fingers) get a mask that hugs the true copper instead of a snapped
        box."""
        rt = INFL + STAMP
        rv = VIA_D / 2 + CLR + STAMP
        for rad, via in ((rt, False), (rv, True)):
            R = int(math.ceil(rad / GRID))
            x0, x1, y0, y1 = (mm2c(cx - hx) - R, mm2c(cx + hx) + R,
                              mm2c(cy - hy) - R, mm2c(cy + hy) + R)
            xs, ys, x0, y0 = self._window(x0, x1, y0, y1)
            if xs is None:
                continue
            dx = np.maximum(np.abs(xs - cx) - hx, 0.0)
            dy = np.maximum(np.abs(ys - cy) - hy, 0.0)
            self._apply(li, x0, y0, dx * dx + dy * dy <= rad * rad + 1e-12,
                        netcode, via)

    def _rasterise(self):
        # Tracks() also yields the vias: they are PCB_VIA, a track subclass.
        # A through via barrel is copper on every layer it spans, so its
        # keep-out is stamped on all eight signal layers, not just F/B.
        for t in self.b.Tracks():
            if t.Type() == P.PCB_VIA_T:
                p = t.GetStart()
                pt_mm = [(p.x / 1e6, p.y / 1e6)] * 2
                w = t.GetWidth(P.F_Cu) / 1e6
                for li in range(len(LAYERS)):
                    self._add(li, pt_mm, w, t.GetNetCode())
            elif t.GetLayer() in LAYERS:
                self._add(LAYERS.index(t.GetLayer()),
                          [(t.GetStart().x / 1e6, t.GetStart().y / 1e6),
                           (t.GetEnd().x / 1e6, t.GetEnd().y / 1e6)],
                          t.GetWidth() / 1e6, t.GetNetCode())
        for fp in self.b.Footprints():
            for pad in fp.Pads():
                # GetLayer() reports the footprint layer for every pad; ask
                # per copper instead, or the back-rank and back-finger pads
                # land on the wrong keep-out layer
                li = next((i for i in range(len(LAYERS)) if pad.IsOnLayer(LAYERS[i])), None)
                if li is None:
                    continue
                p = pad.GetPosition()
                s = pad.GetSize()
                # rectangular keep-out from the real pad extent; a round pad
                # comes back with equal sizes and its square of the radius
                # covers the circle everywhere (conservative at corners)
                self._add_rect(li, p.x / 1e6, p.y / 1e6,
                               s.x / 1e6 / 2, s.y / 1e6 / 2,
                               pad.GetNetCode())


def _sample_arc(a, m, b, n=16):
    """Sample the circular arc through points a, m, b into n+1 points, walking
    the direction that actually passes through m."""
    ax, ay = a
    mx, my = m
    bx, by = b
    d = 2.0 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my))
    if abs(d) < 1e-12:
        return [a, m, b]
    ux = ((ax * ax + ay * ay) * (my - by) + (mx * mx + my * my) * (by - ay)
          + (bx * bx + by * by) * (ay - my)) / d
    uy = ((ax * ax + ay * ay) * (bx - mx) + (mx * mx + my * my) * (ax - bx)
          + (bx * bx + by * by) * (mx - ax)) / d
    rad = math.hypot(ax - ux, ay - uy)
    a0 = math.atan2(ay - uy, ax - ux)
    am = math.atan2(my - uy, mx - ux)
    ab = math.atan2(by - uy, bx - ux)
    two_pi = 2.0 * math.pi
    ccw = (ab - a0) % two_pi
    if (am - a0) % two_pi <= ccw:
        return [(ux + rad * math.cos(a0 + ccw * i / n),
                 uy + rad * math.sin(a0 + ccw * i / n)) for i in range(n + 1)]
    cw = (a0 - ab) % two_pi
    return [(ux + rad * math.cos(a0 - cw * i / n),
             uy + rad * math.sin(a0 - cw * i / n)) for i in range(n + 1)]


def card_outline():
    """The MO-309 card outline as a dense ordered polygon in board mm. It
    mirrors gen_pcb.Builder.outline() but samples every arc, so the curved
    contact profile (latch notches, key notch, ramps) is captured exactly.
    KiCad 10 Drawings() drops the gr_arc items, so tracing them would leave the
    notch openings inside the keep-out mask and let copper sit on the arc."""
    W, H = D.CARD_W, D.CARD_H
    c, r, nd = 1.25, 0.75, 1.5
    rise = E.EDGE_RISE
    notches = [(H - 17.6, H - 14.6), (H - 11.0, H - 8.0)]
    k0 = E.KEY_CENTER_X - E.KEY_WIDTH / 2
    k1 = E.KEY_CENTER_X + E.KEY_WIDTH / 2
    ktop = H - E.KEY_DEPTH
    s45 = math.sin(math.pi / 4)
    c45 = math.cos(math.pi / 4)
    path = [("L", (0, c)), ("L", (c, 0)), ("L", (W - c, 0)), ("L", (W, c))]
    for y0, y1 in notches:
        path += [("L", (W, y0)), ("L", (W - nd + r, y0)),
                 ("A", (W - nd + r - r * s45, y0 + r - r * c45), (W - nd, y0 + r)),
                 ("L", (W - nd, y1 - r)),
                 ("A", (W - nd + r - r * s45, y1 - r + r * c45), (W - nd + r, y1)),
                 ("L", (W, y1))]
    path += [("L", (W, H - rise)), ("L", (E.RAMP_RIGHT[1], H - rise)),
             ("L", (E.RAMP_RIGHT[0], H)), ("L", (k1, H)), ("L", (k1, ktop + r)),
             ("A", (E.KEY_CENTER_X, ktop), (k0, ktop + r)),
             ("L", (k0, H)), ("L", (E.RAMP_LEFT[1], H)),
             ("L", (E.RAMP_LEFT[0], H - rise)), ("L", (0, H - rise))]
    for y0, y1 in reversed(notches):
        path += [("L", (0, y1)), ("L", (nd - r, y1)),
                 ("A", (nd - r + r * s45, y1 - r + r * c45), (nd, y1 - r)),
                 ("L", (nd, y0 + r)),
                 ("A", (nd - r + r * s45, y0 + r - r * c45), (nd - r, y0)),
                 ("L", (0, y0))]
    path += [("L", (0, c))]
    pts = [path[0][1]]
    cur = path[0][1]
    for step in path[1:]:
        if step[0] == "L":
            if step[1] != cur:
                pts.append(step[1])
            cur = step[1]
        else:
            pts.extend(_sample_arc(cur, step[1], step[2])[1:])
            cur = step[2]
    return [(OX + x, OY + y) for x, y in pts]


def edge_free(board):
    """Cells that are inside the card and at least EDGE_CLR away from the
    edge cuts. The outline is rebuilt analytically from the MO-309 geometry
    with every arc sampled (card_outline), then the inside mask is eroded by
    EDGE_CLR."""
    pts = card_outline()
    # vectorised ray-cast point in polygon over the whole grid
    xs = (np.arange(NX) * GRID + OX)[None, :]
    ys = (np.arange(NY) * GRID + OY)[:, None]
    inside = np.zeros((NY, NX), dtype=bool)
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        cond = (ys >= min(y0, y1)) & (ys < max(y0, y1)) & (y1 != y0)
        if not cond.any():
            continue
        t = (ys - y0) / (y1 - y0)
        xcross = x0 + t * (x1 - x0)
        inside ^= cond & (xs < xcross)
    return erode(inside, disk(EDGE_CLR / GRID))


def _seg_seg_dist(a1, b1, a2, b2):
    """Minimum distance between segments a1-b1 and a2-b2."""
    return min(_pt_seg_dist(a1, a2, b2), _pt_seg_dist(b1, a2, b2),
               _pt_seg_dist(a2, a1, b1), _pt_seg_dist(b2, a1, b1))


def _pt_seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    ll = dx * dx + dy * dy
    if ll == 0:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / ll))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


class CopperIndex:
    """Every piece of copper on the board as exact geometry, bucketised for
    fast bbox queries. The router commits a segment only after this index
    confirms copper clearance against all foreign copper, so the emitted
    board cannot contain a clearance or shorting violation even when the
    rasterised keep-out masks leak under congestion."""

    BUCKET = 2.0

    def __init__(self):
        self.items = [[] for _ in LAYERS]     # (x0,y0,x1,y1,half,code,kind)
        self.buckets = [dict() for _ in LAYERS]

    def add_seg(self, li, a, b, half, code, kind):
        # the true endpoints are kept, not their min/max corners: a "\" diagonal
        # item would come back as the mirrored "/" segment and the check would
        # measure the wrong geometry (false rejects on every diagonal stub)
        it = (a[0], a[1], b[0], b[1], half, code, kind)
        self.items[li].append(it)
        bk = self.buckets[li]
        h = half + 0.01
        x0, x1 = min(a[0], b[0]), max(a[0], b[0])
        y0, y1 = min(a[1], b[1]), max(a[1], b[1])
        for gy in range(int(math.floor((y0 - h) / self.BUCKET)),
                        int(math.floor((y1 + h) / self.BUCKET)) + 1):
            for gx in range(int(math.floor((x0 - h) / self.BUCKET)),
                            int(math.floor((x1 + h) / self.BUCKET)) + 1):
                bk.setdefault((gx, gy), []).append(it)

    def add_pad(self, li, cx, cy, hx, hy, code):
        # the four edges of the pad rectangle as zero-length segments
        for a, b in (((cx - hx, cy - hy), (cx + hx, cy - hy)),
                     ((cx - hx, cy + hy), (cx + hx, cy + hy)),
                     ((cx - hx, cy - hy), (cx - hx, cy + hy)),
                     ((cx + hx, cy - hy), (cx + hx, cy + hy))):
            self.add_seg(li, a, b, 0.0, code, 0)

    def query(self, li, x0, y0, x1, y1):
        bk = self.buckets[li]
        out = {}
        for gy in range(int(math.floor(y0 / self.BUCKET)),
                        int(math.floor(y1 / self.BUCKET)) + 1):
            for gx in range(int(math.floor(x0 / self.BUCKET)),
                            int(math.floor(x1 / self.BUCKET)) + 1):
                for it in bk.get((gx, gy), ()):
                    out[id(it)] = it
        return list(out.values())

    def verify(self, li, pts, code, width):
        """(worst margin, worst item) of a polyline run to foreign copper.
        The margin is distance minus the required copper clearance; negative
        means a violation. kind 0 items are track segments and pad edges (the
        item half width joins the requirement), kind 1 items are via barrels
        of the hole-rule radius (drill/2 + 0.20 clearance)."""
        worst = (1e9, None)
        x0 = min(p[0] for p in pts) - 1.0
        x1 = max(p[0] for p in pts) + 1.0
        y0 = min(p[1] for p in pts) - 1.0
        y1 = max(p[1] for p in pts) + 1.0
        for it in self.query(li, x0, y0, x1, y1):
            ax, ay, bx, by, ihalf, icode, kind = it
            if icode == code:
                continue
            # kind 1 (via barrel) carries the hole-clearance rule inside its
            # radius already, so no extra clearance is added on top of it
            req = width / 2 + ihalf + (0.0 if kind == 1 else CLR) + REQ_SLACK
            ix0, ix1 = min(ax, bx), max(ax, bx)
            iy0, iy1 = min(ay, by), max(ay, by)
            for a, b in zip(pts, pts[1:]):
                # cheap bbox rejection before the exact distance
                if (max(a[0], b[0]) + req < ix0
                        or ix1 + req < min(a[0], b[0])
                        or max(a[1], b[1]) + req < iy0
                        or iy1 + req < min(a[1], b[1])):
                    continue
                if kind == 1:
                    d = _pt_seg_dist((ax, ay), a, b)
                else:
                    d = _seg_seg_dist(a, b, (ax, ay), (bx, by))
                if d - req < worst[0]:
                    worst = (d - req, it)
        return worst

    def add_run(self, li, pts, code, width):
        for a, b in zip(pts, pts[1:]):
            self.add_seg(li, a, b, width / 2, code, 0)

    def add_via(self, li, p, code):
        # The board hole-clearance rule (0.20 mm from the drill edge) is the
        # binding one for foreign copper: drill radius + 0.20 exceeds the pad
        # radius, so a via barrel is indexed at that radius and the clearance
        # term is folded into it (see verify, kind 1).
        for l2 in range(len(LAYERS)):
            self.add_seg(l2, p, p, VIA_DRILL / 2 + 0.20, code, 1)


class Router:
    """A* segment router over the six inner signal layers.

    Foreign copper (pads, fan-out dog-bones, existing vias, board edge) is
    pre-rasterised per layer into keep-out masks. A segment may change layer
    only through a new via, which must clear every layer at its site. Copper
    already routed for the same net is blocked too, except within the endpoint
    radius, so chain segments never T-branch onto each other; reference nets
    in RELAX_NETS lift that rule for their own copper."""

    def __init__(self, board, fanout):
        self.b = board.b
        self.board = board
        self.fanout = fanout                 # (ref, ball) -> (x, y) mm
        self.edge = edge_free(board)
        # edge keep-out blocks track centres on every layer
        self.blocked = [board.occ[li] | ~self.edge for li in range(len(LAYERS))]
        # a new via needs the same margin on all eight signal layers
        self.via_block = [self.blocked[li] for li in range(len(LAYERS))]
        self.routes = []                     # (layer, [(x_cell, y_cell),...], net)
        self.vias = []                       # ((x_cell, y_cell), net)
        self.commit_log = []                 # (net, path) in commit order, for rip-up
        self.own = [np.zeros((NY, NX), dtype=bool) for _ in LAYERS]
        # Combined keep-out for the via clearance test: a new via is allowed at
        # a cell only when no signal layer carries foreign or own copper within
        # the wider via disc (VIA_D/2 + clearance + item half width). OR-ing the
        # per-layer masks once lets the A* test a cell with two array lookups
        # instead of one per layer per candidate. via_any is the static foreign
        # keep-out (Board.via_keep); own_any is the router's own copper at the
        # same wider radius, kept in step with stamp().
        self.via_any = np.zeros((NY, NX), dtype=bool)
        for li in range(len(LAYERS)):
            self.via_any |= board.via_keep[li]
        self.own_any = np.zeros((NY, NX), dtype=bool)
        # exact-geometry copper index for the emit-time clearance check
        self.copper = CopperIndex()
        self._index_board(board)

    def _index_board(self, board):
        """Rasterise every board item into the copper index: tracks, via
        barrels on all signal layers, and pads as their rectangle edges."""
        for t in board.b.Tracks():
            if t.Type() == P.PCB_VIA_T:
                p = (t.GetStart().x / 1e6, t.GetStart().y / 1e6)
                self.copper.add_via(0, p, t.GetNetCode())
            elif t.GetLayer() in LAYERS:
                a = (t.GetStart().x / 1e6, t.GetStart().y / 1e6)
                b = (t.GetEnd().x / 1e6, t.GetEnd().y / 1e6)
                self.copper.add_seg(LAYERS.index(t.GetLayer()), a, b,
                                    t.GetWidth() / 1e6 / 2, t.GetNetCode(), 0)
        for fp in board.b.Footprints():
            for pad in fp.Pads():
                li = next((i for i in range(len(LAYERS)) if pad.IsOnLayer(LAYERS[i])), None)
                if li is None:
                    continue
                p = pad.GetPosition()
                s = pad.GetSize()
                # exact pad rectangle for the check; a round pad comes back
                # with equal sizes, and its square of the radius covers the
                # circle everywhere (conservative at the corners)
                self.copper.add_pad(li, p.x / 1e6, p.y / 1e6,
                                    s.x / 1e6 / 2, s.y / 1e6 / 2,
                                    pad.GetNetCode())

    def netcode(self, name):
        return self.board.nets[name].GetNetCode()

    def _endpoint_cells(self, pt_mm):
        return mm2c(pt_mm[0]), mm2c(pt_mm[1])

    def route_segment(self, net, a_mm, b_mm, radius=0.45, layers=INNER,
                      relax=False, pad_x=6.0, pad_y=4.0, max_expand=None,
                      start_layer=None, end_layer=None,
                      radius_a=None, radius_b=None):
        """One net segment from a to b (board mm). Returns the path as a list
        of (layer_index, x_cell, y_cell) or None when no path exists.
        `layers` restricts the search to a subset of LAYERS; the SPD bus runs
        straight on F.Cu because the EEPROM pads carry no fan-out vias.
        `relax` lets the segment cross copper the router already placed for
        the same net: reference nets such as VREFCA are not fly-by timing
        critical, so T branches onto their own earlier segments are fine and
        a long chain cannot box itself in. Foreign copper still blocks.
        `pad_x`/`pad_y` set the search-box padding around the endpoints; the
        retry pass widens them so a long run can detour around a full package
        field. `max_expand` caps the A* pop count so a hopeless segment in a
        congested box cannot spin for minutes. `start_layer`/`end_layer` pin
        the segment to one signal layer at that endpoint (an edge connector
        finger pad lives on F.Cu or B.Cu and has no via of its own).
        `radius_a`/`radius_b` override the endpoint release disc per end; a
        finger pad needs the wider RELEASE_PAD disc to climb out of its own
        keep-out box."""
        lset = list(layers)
        ax, ay = self._endpoint_cells(a_mm)
        bx, by = self._endpoint_cells(b_mm)
        rad_a = int(math.ceil((radius if radius_a is None else radius_a) / GRID))
        rad_b = int(math.ceil((radius if radius_b is None else radius_b) / GRID))
        band_y = mm2c(OY + VIA_BAND_Y)      # card-local line, board-mm grid
        # bounding box of the search, padded so detours around obstacles fit
        x0 = max(0, min(ax, bx) - int(pad_x / GRID))
        x1 = min(NX - 1, max(ax, bx) + int(pad_x / GRID))
        y0 = max(0, min(ay, by) - int(pad_y / GRID))
        y1 = min(NY - 1, max(ay, by) + int(pad_y / GRID))
        h, w = y1 - y0 + 1, x1 - x0 + 1
        code = self.netcode(net)
        # free cells inside the search box only: no foreign copper, inside
        # the edge margin, and not own copper (own copper of this net is
        # passable when relax). The endpoint release opens a disc around each
        # endpoint so the segment can land on its fan-out via or pad, but it
        # must not open a *different* net's copper: in a dense fan-out field
        # that disc would otherwise reach neighbouring vias and let the track
        # short them. Cells carrying another net's code stay blocked.
        free = []
        for li in lset:
            noc = self.board.net_of[li][y0:y1 + 1, x0:x1 + 1]
            own = self.own[li][y0:y1 + 1, x0:x1 + 1]
            if relax:
                own = own & (noc != code)
            othernet = (noc != 0) & (noc != code)
            fr = ~(self.blocked[li][y0:y1 + 1, x0:x1 + 1] | own)
            for (ex, ey, rr) in ((ax, ay, rad_a), (bx, by, rad_b)):
                for dy, dx in disk(rr):
                    yy, xx = ey + dy - y0, ex + dx - x0
                    if 0 <= yy < h and 0 <= xx < w and not othernet[yy, xx]:
                        fr[yy, xx] = True
            free.append(fr)
        INF = float("inf")
        g = np.full((len(lset), h, w), INF)
        came = {}
        heap = []
        for k in range(len(lset)):
            if start_layer is not None and lset[k] != start_layer:
                continue
            if free[k][ay - y0, ax - x0]:
                g[k, ay - y0, ax - x0] = 0.0
                heapq.heappush(heap, (GRID * (abs(ay - by) + abs(ax - bx)), k, ay, ax))
        found = None
        closed = set()
        n_exp = 0
        while heap:
            if max_expand is not None and n_exp >= max_expand:
                break
            n_exp += 1
            f, k, y, x = heapq.heappop(heap)
            key = (k, y, x)
            if key in closed:
                continue
            closed.add(key)
            if (y, x) == (by, bx) and (end_layer is None or lset[k] == end_layer):
                found = key
                break
            for dy, dx in MOVES:
                ny, nx = y + dy, x + dx
                if not (y0 <= ny <= y1 and x0 <= nx <= x1):
                    continue
                if not free[k][ny - y0, nx - x0]:
                    continue
                diag = dx != 0 and dy != 0
                step = (math.sqrt(2.0) if diag else 1.0) * GRID \
                    * DIRCOST[lset[k]][2 if diag else (1 if dy else 0)]
                ng = g[k, y - y0, x - x0] + step
                if ng < g[k, ny - y0, nx - x0] - 1e-9:
                    g[k, ny - y0, nx - x0] = ng
                    came[(k, ny, nx)] = (k, y, x)
                    heapq.heappush(heap, (ng + GRID * (abs(ny - by) + abs(nx - bx)), k, ny, nx))
            # layer change through a new via: the site must clear every layer,
            # including copper the router itself already placed. The combined
            # keep-out masks make this one test per cell instead of one per
            # layer per candidate layer. No via inside the contact band: the
            # rule area over the gold fingers forbids them.
            if y >= band_y:
                continue
            if not (self.via_any[y, x] or self.own_any[y, x]):
                base = g[k, y - y0, x - x0] + VIA_COST
                for k2 in range(len(lset)):
                    if k2 == k:
                        continue
                    if base < g[k2, y - y0, x - x0] - 1e-9:
                        g[k2, y - y0, x - x0] = base
                        came[(k2, y, x)] = ("via", k2, k, y, x)
                        heapq.heappush(heap, (base + GRID * (abs(y - by) + abs(x - bx)), k2, y, x))
        if found is None:
            return None
        # walk back to the start, collecting cells per layer
        path = []
        node = found
        while node is not None:
            if isinstance(node[0], str):        # via hop marker
                _, _k_new, k_old, py, px = node
                path.append((lset[k_old], py, px))
                node = came.get((k_old, py, px))
                continue
            k, y, x = node
            path.append((lset[k], y, x))
            node = came.get(node)
            if node is None and (y, x) != (ay, ax):
                return None
        path.reverse()
        return path

    def stamp(self, path, net):
        """Mark the cells of a routed segment as own copper, inflated by the
        keep-out ring, so later segments of other nets keep clearance and
        segments of the same net cannot T-branch onto it (except inside the
        endpoint radius, where the connection is meant). A layer change in the
        path is a through via: its barrel is copper on every signal layer, so
        the via keep-out is stamped on all of them."""
        code = self.netcode(net)
        # 0.2 mm centre distance to any later track of another net: copper
        # clearance 0.1 plus both track half widths, plus the stamp slack
        cells = disk((INFL + TW / 2 + STAMP) / GRID)
        # the same track copper as a new via disc sees it: via radius + clearance
        # + track half width, wider than the track-vs-track ring above
        vcells_t = disk((VIA_D / 2 + CLR + TW / 2 + STAMP) / GRID)
        for li, y, x in path:
            for dy, dx in cells:
                yy, xx = y + dy, x + dx
                if 0 <= yy < NY and 0 <= xx < NX:
                    self.own[li][yy, xx] = True
                    self.board.net_of[li][yy, xx] = code
            for dy, dx in vcells_t:
                yy, xx = y + dy, x + dx
                if 0 <= yy < NY and 0 <= xx < NX:
                    self.own_any[yy, xx] = True
        # a layer change is a through via: barrel copper on every signal layer
        via_cells = disk((INFL + VIA_D / 2 + STAMP) / GRID)
        vcells_v = disk((VIA_D / 2 + CLR + VIA_D / 2 + STAMP) / GRID)
        for i in range(1, len(path)):
            if path[i][0] != path[i - 1][0]:
                _li, y, x = path[i]
                for dy, dx in via_cells:
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < NY and 0 <= xx < NX:
                        for l2 in range(len(LAYERS)):
                            self.own[l2][yy, xx] = True
                            self.board.net_of[l2][yy, xx] = code
                for dy, dx in vcells_v:
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < NY and 0 <= xx < NX:
                        self.own_any[yy, xx] = True

    def simplify(self, path):
        """Drop collinear cells, keep corners and layer changes."""
        out = [path[0]]
        for i in range(1, len(path) - 1):
            pl, py, px = path[i - 1]
            cl, cy, cx = path[i]
            nl, ny, nx = path[i + 1]
            if (cl, cy, cx) != (nl, ny, nx):
                out.append(path[i])          # layer change: keep
            elif (cy - py, cx - px) != (ny - cy, nx - cx):
                out.append(path[i])          # corner: keep
        out.append(path[-1])
        return out

    def commit(self, net, path):
        """Turn a cell path into tracks and vias on the board and stamp own
        copper. Layer changes become new through vias at the change cell."""
        pts = [(c2mm(x), c2mm(y)) for _l, y, x in path]
        layers = [LAYERS[li] for li, _y, _x in path]
        run = [pts[0]]
        run_layer = layers[0]
        for i in range(1, len(path)):
            if layers[i] != layers[i - 1]:
                if len(run) >= 2:
                    self.routes.append((run_layer, self.simplify_pts(run), net))
                self.vias.append((path[i][1], path[i][2], net))
                run = [pts[i]]
                run_layer = layers[i]
            else:
                run.append(pts[i])
        if len(run) >= 2:
            self.routes.append((run_layer, self.simplify_pts(run), net))

    def commit_checked(self, net, path, seg_idx=None):
        """Verify a cell path against the exact copper index, then commit,
        stamp, and index it. Returns (ok, worst_margin, worst_item). A path
        that fails the check is not committed, so the emitted board cannot
        carry a clearance or shorting violation even where the rasterised
        keep-out masks leak under congestion."""
        code = self.netcode(net)
        pts = [(c2mm(x), c2mm(y)) for _l, y, x in path]
        layers = [LAYERS[li] for li, _y, _x in path]
        runs = []
        run = [pts[0]]
        run_layer = layers[0]
        via_cells = []
        for i in range(1, len(path)):
            if layers[i] != layers[i - 1]:
                if len(run) >= 2:
                    runs.append((run_layer, self.simplify_pts(run)))
                via_cells.append((path[i][1], path[i][2]))
                run = [pts[i]]
                run_layer = layers[i]
            else:
                run.append(pts[i])
        if len(run) >= 2:
            runs.append((run_layer, self.simplify_pts(run)))
        worst = (1e9, None)
        for li_l, rp in runs:
            m, it = self.copper.verify(LAYERS.index(li_l), rp, code, TW)
            if m < worst[0]:
                worst = (m, it)
        for yc, xc in via_cells:
            p = (c2mm(xc), c2mm(yc))
            for li in range(len(LAYERS)):
                m, it = self.copper.verify(li, [p, p], code, VIA_D)
                if m < worst[0]:
                    worst = (m, it)
        # CHECK_EPS is far below KiCad's 1 nm resolution, so it only absorbs
        # float noise on a track that lands exactly on the clearance boundary
        # (true gap 0.10 mm, which KiCad passes); a genuine shortfall of a
        # nanometre or more is still rejected.
        if worst[0] < -CHECK_EPS:
            return False, worst[0], worst[1]
        self.commit(net, path)
        self.stamp(path, net)
        for li_l, rp in runs:
            self.copper.add_run(LAYERS.index(li_l), rp, code, TW)
        for yc, xc in via_cells:
            self.copper.add_via(0, (c2mm(xc), c2mm(yc)), code)
        self.commit_log.append((net, path, seg_idx))
        return True, worst[0], worst[1]

    def commit_unchecked(self, net, path, seg_idx=None):
        """Commit a previously verified path without re-checking: used to replay
        kept segments into a rebuilt router during a rip-up round."""
        code = self.netcode(net)
        pts = [(c2mm(x), c2mm(y)) for _l, y, x in path]
        layers = [LAYERS[li] for li, _y, _x in path]
        runs = []
        run = [pts[0]]
        run_layer = layers[0]
        via_cells = []
        for i in range(1, len(path)):
            if layers[i] != layers[i - 1]:
                if len(run) >= 2:
                    runs.append((run_layer, self.simplify_pts(run)))
                via_cells.append((path[i][1], path[i][2]))
                run = [pts[i]]
                run_layer = layers[i]
            else:
                run.append(pts[i])
        if len(run) >= 2:
            runs.append((run_layer, self.simplify_pts(run)))
        self.commit(net, path)
        self.stamp(path, net)
        for li_l, rp in runs:
            self.copper.add_run(LAYERS.index(li_l), rp, code, TW)
        for yc, xc in via_cells:
            self.copper.add_via(0, (c2mm(xc), c2mm(yc)), code)
        self.commit_log.append((net, path, seg_idx))

    @staticmethod
    def simplify_pts(pts):
        """Merge collinear runs. The deltas are compared after rounding to
        1 nm: c2mm(i) = OX + i * GRID leaves last-bit float noise in the mm
        coordinates, so exact tuple comparison sees every collinear cell as a
        corner and no run ever merges. True steps are multiples of the 0.05 mm
        grid (or sqrt(2) times it for diagonals), far above the noise."""
        out = [pts[0]]
        for i in range(1, len(pts) - 1):
            (x0, y0), (x1, y1), (x2, y2) = pts[i - 1], pts[i], pts[i + 1]
            d1 = (round(x1 - x0, 6), round(y1 - y0, 6))
            d2 = (round(x2 - x1, 6), round(y2 - y1, 6))
            if d1 != d2:
                out.append(pts[i])
        out.append(pts[-1])
        return out


# ---------------------------------------------------------------- net plan

POWER_SKIP = {"GND", "VDD", "VTT"}   # planes carry these
# reference nets are not fly-by timing critical: their chains may cross their
# own earlier copper instead of snaking around it (VREFCA alone, 36 segments)
RELAX_NETS = {"VREFCA"}
SINGLE_REF_SKIP = True                          # nets on one part need no track


def endpoint_site(fanout, ref, pin):
    """Fan-out via site of a (ref, pin) in board mm, or None."""
    return fanout.get((ref, pin))


def net_order(net, pins):
    """Chain order for a non-CA net: the edge connector first (it is the
    controller side source), then U1, then package rank 0 chips, then rank 1
    chips, each in reference order; one endpoint per part. CA nets do not use
    this: they run the dual-branch chains out of U1 (see plan_nets)."""
    by_ref = {}
    for ref, pin in pins:
        by_ref.setdefault(ref, (ref, pin))
    refs = [r for r in by_ref if r not in ("J1", "U1")]
    refs.sort(key=lambda r: (D.rank_of(r) if r in D.DRAMS else 0, r))
    head = [r for r in ("J1", "U1") if r in by_ref]
    return [by_ref[r] for r in head + refs]


def j1_pad_sites(board):
    """Pad centres of the edge connector: pin number -> (x, y, layer index),
    in board mm. Front fingers (1-144) live on F.Cu, back fingers (145-288)
    on B.Cu, pin 145 directly behind pin 1."""
    out = {}
    for fp in board.b.Footprints():
        if fp.GetReference() != "J1":
            continue
        for pad in fp.Pads():
            li = next((i for i in range(len(LAYERS)) if pad.IsOnLayer(LAYERS[i])), None)
            if li is None:
                continue
            p = pad.GetPosition()
            out[pad.GetPadName()] = (p.x / 1e6, p.y / 1e6, li)
    return out


def _chain_pts(refs, fanout, pads):
    """Endpoint list of one chain, (x, y, layer) per endpoint: layer None for
    a fan-out via, reachable on any signal layer, or an index into LAYERS for
    a pad that lives on one copper (an edge connector finger). None when an
    endpoint has no site."""
    pts = []
    for ref, pin in refs:
        if ref == "J1":
            site = pads.get(pin)
            if site is None:
                return None
            pts.append(site)
        else:
            site = fanout.get((ref, pin))
            if site is None:
                return None
            pts.append((site[0], site[1], None))
    return pts


def plan_nets(fanout, pads):
    """(net, [chain, ...]) for every net the router handles, each chain an
    ordered endpoint list. A CA net carries the dual-branch topology: the
    J1 -> U1 controller lead-in folded onto the left branch (when the net has
    a J1 pin) and the symmetric right branch out of the same U1 site, so no
    chain crosses the field between the bay halves. Other nets carry one
    chain in net_order."""
    nets = D.net_pins()
    out = []
    for net in sorted(nets):
        if net in POWER_SKIP:
            continue
        pins = nets[net]
        refs = {r for r, _ in pins}
        if len(refs) < 2:
            continue
        if net in D.CA_FLYBY:
            chains = []
            j1 = next(((r, p) for r, p in pins if r == "J1"), None)
            for side in ("L", "R"):
                chain = D.ca_branches(net)[side]
                pts = _chain_pts(chain, fanout, pads)
                if pts is None:
                    pts = None
                    break
                chains.append(pts)
            if chains and j1 is not None:
                lead = _chain_pts([j1], fanout, pads)
                if lead is None:
                    continue    # no finger landing: the lead-in is skipped
                chains[0] = lead + chains[0][1:]
            if all(c and len(c) >= 2 for c in chains):
                out.append((net, chains))
            continue
        pts = _chain_pts(net_order(net, pins), fanout, pads)
        if pts and len(pts) >= 2:
            out.append((net, [pts]))
    return out


# ---------------------------------------------------------------- output

VIA_D, VIA_DRILL = gen_pcb.VIA_D, gen_pcb.VIA_DRILL
SPD_NETS = {"SA0", "SA1", "SA2", "SCL", "SDA", "VDDSPD"}


def load_fanout(hw):
    """The fan-out via sites written by gen_pcb: "ref|ball" -> (x, y) in board
    mm. The registry stores card-local mm, so the board offset is added here;
    everything else in the router works in board mm."""
    import json
    with open(os.path.join(hw, "fanout.json")) as f:
        raw = json.load(f)
    return {tuple(k.split("|")): (v[0] + OX, v[1] + OY) for k, v in raw.items()}


def u15_pad_sites(board):
    """Pad centres of the SPD EEPROM, in board mm, by pad name."""
    out = {}
    for fp in board.b.Footprints():
        if fp.GetReference() != "U15":
            continue
        for pad in fp.Pads():
            p = pad.GetPosition()
            out[pad.GetPadName()] = (p.x / 1e6, p.y / 1e6)
    return out


def add_via(b, ni, p_mm):
    v = P.PCB_VIA(b)
    v.SetPosition(P.VECTOR2I(int(p_mm[0] * 1e6), int(p_mm[1] * 1e6)))
    v.SetLayerPair(P.F_Cu, P.B_Cu)
    v.SetWidth(int(VIA_D * 1e6))
    v.SetDrill(int(VIA_DRILL * 1e6))
    v.SetNet(ni)
    b.Add(v)


def emit(board, router):
    """Write the routed tracks and new vias into the board as KiCad items."""
    b = board.b
    n_tracks = 0
    for layer, pts, net in router.routes:
        ni = board.nets[net]
        for a, c in zip(pts, pts[1:]):
            t = P.PCB_TRACK(b)
            t.SetStart(P.VECTOR2I(int(a[0] * 1e6), int(a[1] * 1e6)))
            t.SetEnd(P.VECTOR2I(int(c[0] * 1e6), int(c[1] * 1e6)))
            t.SetLayer(layer)
            t.SetWidth(int(TW * 1e6))
            t.SetNet(ni)
            b.Add(t)
            n_tracks += 1
    n_vias = 0
    for y_cell, x_cell, net in router.vias:
        add_via(b, board.nets[net], (c2mm(x_cell), c2mm(y_cell)))
        n_vias += 1
    return n_tracks, n_vias


ALL_SIG = list(range(len(LAYERS)))

# Byte-lane data bus grouping. The DQ/DQS/DM/DBI nets are routed as ordered
# bundles, lane by lane, each lane pinned to one orthogonal inner layer pair
# (In2/In3, In5/In6, In8/In9; DIRCOST makes the two layers of a pair run H then
# V). Routing the data bus before the sparse command/address traces keeps the
# inter-column corridors coherent for the lane that needs them.
DQ_PREFIXES = ("DQ", "DQS", "DM", "DBI")
DQ_PAIRS = [[1, 2], [3, 4], [5, 6]]   # In2/In3, In5/In6, In8/In9 (H/V pairs)


def dq_lane(net):
    """Lane index of a byte-lane data net (DQ0.., DQS0.., DM0.., DBI0..), or
    None for a command/address/control/power net. The alpha prefix is split
    off, then the first digit run is the lane number, so DQ0_4, DQS0_P and
    DM0_n all map to lane 0."""
    j = 0
    while j < len(net) and net[j].isalpha():
        j += 1
    if net[:j] not in DQ_PREFIXES:
        return None
    i = j
    while i < len(net) and net[i].isdigit():
        i += 1
    if i == j:
        return None
    return int(net[j:i])


def dq_layers(lane):
    """The dedicated orthogonal layer pair a DQ lane is pinned to."""
    return DQ_PAIRS[lane % len(DQ_PAIRS)]


def j1_power_landings(board, pads):
    """Land the plane-net finger pads (GND/VDD/VTT) and tie the J1-only nets
    (VPP/VTT) together. The contact-band rule area forbids vias inside it, so
    each plane finger gets a short straight track up out of the band and a
    via below the keep-out line whose barrel reaches the GND/VDD pours. Nets
    that exist only on the connector are chained pad to pad on their own
    copper, bridging front to back through one via."""
    nets = D.net_pins()
    by_net = {}
    for pin, (x, y, li) in pads.items():
        n = D.edge_net(D.EDGE.PINS[int(pin)])
        if n:
            by_net.setdefault(n, []).append((int(pin), pin, x, y, li))
    n_tracks = n_vias = 0
    vy_card = VIA_BAND_Y - 0.35
    # a front finger and the back finger directly behind it share an x, so both
    # would drop a landing via at the same point: one through via lands both,
    # the second is a co-located hole (DRC holes_co_located). Track the spots
    # already used and place each landing via only once.
    via_spots = set()
    for net, plist in sorted(by_net.items()):
        plist.sort()
        code = board.nets[net].GetNetCode()
        if net in POWER_SKIP:
            for _pin, _pn, x, y, li in plist:
                layer = LAYERS[li]
                t = P.PCB_TRACK(board.b)
                t.SetStart(P.VECTOR2I(int(x * 1e6), int(y * 1e6)))
                t.SetEnd(P.VECTOR2I(int(x * 1e6), int((OY + vy_card) * 1e6)))
                t.SetLayer(layer)
                t.SetWidth(int(TW * 1e6))
                t.SetNet(board.nets[net])
                board.b.Add(t)
                n_tracks += 1
                spot = (mm2c(x), mm2c(OY + vy_card), code)
                if spot not in via_spots:
                    via_spots.add(spot)
                    add_via(board.b, board.nets[net], (x, OY + vy_card))
                    n_vias += 1
            continue
        refs = {r for r, _ in nets.get(net, [])}
        if len(refs) != 1 or "J1" not in refs:
            continue
        # connector-only net: tie the fingers together. A front finger and the
        # back finger directly behind it (pin + 144) share an x, so they bridge
        # through one via at that x; pairing by x instead of by sort order avoids
        # the front-to-back x mismatch that left a dangling track. The remaining
        # same-layer fingers are chained pad to pad on their own copper.
        front = [r for r in plist if r[4] == 0]
        back = [r for r in plist if r[4] == 7]
        back_by_pin = {r[0]: r for r in back}
        vyb = OY + vy_card
        code = board.nets[net].GetNetCode()
        for (p0, pn0, x0, y0, _l0) in front:
            b = back_by_pin.get(p0 + 144)
            if b is None:
                continue
            x1, y1 = b[2], b[3]
            t = P.PCB_TRACK(board.b)
            t.SetStart(P.VECTOR2I(int(x0 * 1e6), int(y0 * 1e6)))
            t.SetEnd(P.VECTOR2I(int(x0 * 1e6), int(vyb * 1e6)))
            t.SetLayer(LAYERS[0])
            t.SetWidth(int(TW * 1e6))
            t.SetNet(board.nets[net])
            board.b.Add(t)
            spot = (mm2c(x0), mm2c(vyb), code)
            if spot not in via_spots:
                via_spots.add(spot)
                add_via(board.b, board.nets[net], (x0, vyb))
                n_vias += 1
            t = P.PCB_TRACK(board.b)
            t.SetStart(P.VECTOR2I(int(x1 * 1e6), int(y1 * 1e6)))
            t.SetEnd(P.VECTOR2I(int(x1 * 1e6), int(vyb * 1e6)))
            t.SetLayer(LAYERS[7])
            t.SetWidth(int(TW * 1e6))
            t.SetNet(board.nets[net])
            board.b.Add(t)
            n_tracks += 2
        for grp, li in ((front, 0), (back, 7)):
            layer = LAYERS[li]
            for (p0, pn0, x0, y0, _l0), (p1, pn1, x1, y1, _l1) in zip(grp, grp[1:]):
                t = P.PCB_TRACK(board.b)
                t.SetStart(P.VECTOR2I(int(x0 * 1e6), int(y0 * 1e6)))
                t.SetEnd(P.VECTOR2I(int(x1 * 1e6), int(y1 * 1e6)))
                t.SetLayer(layer)
                t.SetWidth(int(TW * 1e6))
                t.SetNet(board.nets[net])
                board.b.Add(t)
                n_tracks += 1
    print("J1 power landings: %d tracks, %d vias" % (n_tracks, n_vias), flush=True)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    hw = os.path.normpath(os.path.join(here, "..", "hardware"))
    path = os.path.join(hw, "ddr4-rdimm-128gb.kicad_pcb")
    fanout = load_fanout(hw)
    t0 = time.time()
    board = Board(path)
    pads = j1_pad_sites(board)
    # the finger landings go on before the router rasterises, so its keep-out
    # masks and copper index see them
    j1_power_landings(board, pads)
    board._rasterise()
    router = Router(board, fanout)
    stats = {"routed": 0, "open": 0, "rejected": 0}

    # expand the net plan into segments; a finger pad endpoint pins the
    # segment to its copper and releases with the wider pad disc. seg_side
    # records the branch chain each CA segment belongs to ("lead-in" marks
    # the J1 -> U1 controller lead folded onto the left branch).
    segs = []
    seg_side = []
    for net, chains in plan_nets(fanout, pads):
        for side, pts in enumerate(chains):
            for a, c in zip(pts, pts[1:]):
                ra = RELEASE_PAD if a[2] is not None else None
                rc = RELEASE_PAD if c[2] is not None else None
                segs.append((net, a, c, a[2], c[2], ra, rc))
                seg_side.append((net, side))

    def attempt(seg, layers, relax, pad_x, pad_y, max_expand, seg_idx=None):
        net, a, c, sa, sc, ra, rc = seg
        cells = router.route_segment(net, (a[0], a[1]), (c[0], c[1]),
                                     layers=layers,
                                     relax=relax or net in RELAX_NETS,
                                     pad_x=pad_x, pad_y=pad_y,
                                     max_expand=max_expand,
                                     start_layer=sa, end_layer=sc,
                                     radius_a=ra, radius_b=rc)
        if cells is None:
            stats["open"] += 1
            return False
        ok, margin, item = router.commit_checked(net, cells, seg_idx)
        if not ok:
            stats["rejected"] += 1
            print("reject %s: margin %.4f %s" % (net, margin, item), flush=True)
            return False
        stats["routed"] += 1
        return True

    # Main pass: longest segments first, so the long cross-board runs keep
    # clear corridors before the short ones fill the board. Own-net crossing is
    # allowed from the start: a chain hop may pass over its own earlier copper
    # (same net, so no clearance violation and no stub penalty that matters
    # here), which stops the chains from boxing themselves in. Foreign copper
    # and the board edge still block, and every commit goes through the exact
    # copper check, so the board stays violation-free.
    order = sorted(range(len(segs)),
                   key=lambda i: -math.hypot(segs[i][1][0] - segs[i][2][0],
                                             segs[i][1][1] - segs[i][2][1]))
    # Dedicated edge-comb pass first, in pin order: a segment that ends on an
    # edge connector finger pad is pinned to that finger's copper (F.Cu or B.Cu)
    # and has no fan-out via of its own, so it cannot seed from the inner-layer
    # set. Route those segments on all eight signal layers before the internal
    # chains run, sweeping the comb along the J1 edge in pin order so the escape
    # corridors fill in sequence and early runs do not cut across the paths of
    # later fingers. Everything else keeps the inner-layer main pass, longest
    # first.
    def _finger_x(i):
        s = segs[i]
        for ep in (s[1], s[2]):
            if ep[2] is not None:
                return ep[0]
        return 0.0
    finger_ids = [i for i in range(len(segs))
                  if segs[i][3] is not None or segs[i][4] is not None]
    finger = sorted(finger_ids, key=_finger_x)
    body = [i for i in order
            if segs[i][3] is None and segs[i][4] is None]
    open_idx = []
    for n, i in enumerate(finger):
        # the finger runs are long cross-board hops (up to ~64 mm); a low pop
        # cap strands them as opens even though a path exists, so the comb pass
        # runs with a high cap on the still-clean board (measured: 39 -> 78 of
        # 124 finger segments route at 300k vs 60k)
        if not attempt(segs[i], ALL_SIG, True, 6.0, 4.0, 300000, i):
            open_idx.append(i)
        if (n + 1) % 100 == 0:
            print("comb %d/%d routed=%d open=%d %.0fs"
                  % (n + 1, len(finger), stats["routed"], len(open_idx),
                     time.time() - t0), flush=True)
    print("comb pass done: %d finger segments, routed=%d open=%d %.0fs"
          % (len(finger), stats["routed"], len(open_idx), time.time() - t0),
          flush=True)
    # DQ bus-grouping pass: the byte-lane data nets (DQ/DQS/DM/DBI) are routed
    # as ordered bundles, lane by lane, each lane pinned to its own orthogonal
    # inner layer pair, in geometric order from the J1 edge inward toward the
    # DRAM columns. Doing this before the sparse command/address traces run
    # keeps the inter-column corridors coherent for the lane that needs them;
    # a segment whose pair is full falls through to the negotiated retry rounds
    # with all layers, so no dedicated-pair segment is lost.
    dq_body = [i for i in body if dq_lane(segs[i][0]) is not None]
    sparse_body = [i for i in body if dq_lane(segs[i][0]) is None]
    lanes = {}
    for i in dq_body:
        lanes.setdefault(dq_lane(segs[i][0]), []).append(i)
    dq_open0 = len(open_idx)
    dq_routed0 = stats["routed"]
    for lane in sorted(lanes):
        layers = dq_layers(lane)
        # geometric order: the J1 edge sits at high board y and the DRAM
        # columns inward at lower y, so sweep each lane from the J1 side in
        idxs = sorted(lanes[lane],
                      key=lambda i: -(segs[i][1][1] + segs[i][2][1]))
        for i in idxs:
            if not attempt(segs[i], layers, True, 6.0, 4.0, 200000, i):
                open_idx.append(i)
        print("dq lane %d: %d segments on layers %s routed=%d open=%d %.0fs"
              % (lane, len(idxs), layers, stats["routed"], len(open_idx),
                 time.time() - t0), flush=True)
    print("dq bus pass done: %d segments, routed=%d open=%d %.0fs"
          % (len(dq_body), stats["routed"] - dq_routed0,
             len(open_idx) - dq_open0, time.time() - t0), flush=True)
    # CA chain bus-grouping pass: the register-driven command/address chains
    # and the remaining per-rank chains are routed net by net in fly-by order
    # (hop by hop from the register outward), not globally longest-first.
    # Chain order keeps a net's corridors coherent hop to hop and lets each
    # chain complete prefix by prefix; the DIRCOST factors keep the orthogonal
    # inner-layer pairs (In2/In3, In5/In6, In8/In9) preferred per hop, the same
    # dedicated-pair discipline the DQ buses run under. Under the dual-branch
    # topology every CA branch hop stays within its half of the field (the
    # register reaches its nearest column first), so the column hops keep the
    # tight box and cap and no cross-board wrap remains.
    by_net = {}
    for i in sparse_body:
        by_net.setdefault(segs[i][0], []).append(i)
    def long_hop(i):
        a, c = segs[i][1], segs[i][2]
        return math.hypot(a[0] - c[0], a[1] - c[1]) > 25.0

    # CA chain priority pass: the register-driven command/address chains run
    # first, net by net in fly-by order. Each hop is negotiated on the spot:
    # a long hop that the inner-layer attempt strands gets one immediate
    # wide-box all-layer retry, and a hop that still fails breaks the chain,
    # so the rest of that net goes to the retry rounds instead of consuming
    # corridors a live chain needs.
    ca_ids = sorted(n for n in by_net if n in D.CA_FLYBY)
    ca_routed0 = stats["routed"]
    ca_open0 = len(open_idx)
    # Traversal pre-pass: every long hop (>= 25 mm) is routed before any short
    # CA hop. Under the dual-branch topology the CA branches carry no hop above
    # ~12 mm (the register reaches its nearest column first), so this pre-pass
    # finds nothing on CA nets and is a no-op; it stays for any long hop the
    # per-rank reference chains may still carry.
    trav_done = set()
    trav_try = 0
    for net in ca_ids:
        for i in sorted(by_net[net]):
            if long_hop(i):
                trav_try += 1
                if attempt(segs[i], INNER, True, 14.0, 10.0, 500000, i):
                    trav_done.add(i)
    # failures are not recorded here: the per-net loop below retries them and
    # records the final state, so open_idx stays free of stale entries
    print("traversal pre-pass done: %d/%d long hops, routed=%d %.0fs"
          % (len(trav_done), trav_try, stats["routed"] - ca_routed0,
             time.time() - t0), flush=True)
    n_alive = 0
    for net in ca_ids:
        n_ok = 0
        for i in sorted(by_net[net]):
            if i in trav_done:
                n_ok += 1
                continue
            if long_hop(i):
                # already tried in the pre-pass on a cleaner board; a retry
                # here would only face more copper. Record and move on; the
                # retry/rip-up/repair passes escalate on it later.
                ok = False
                a, c = segs[i][1], segs[i][2]
                print("hop open %s %d len %.1f (%.2f,%.2f)->(%.2f,%.2f)"
                      % (net, i, math.hypot(a[0] - c[0], a[1] - c[1]),
                         a[0], a[1], c[0], c[1]), flush=True)
            else:
                ok = attempt(segs[i], INNER, True, 6.0, 4.0, 120000, i)
                if not ok:
                    # a stranded short hop (the RCD-crossing runs and the
                    # column-gap threads) gets one immediate all-layer retry
                    ok = attempt(segs[i], ALL_SIG, True, 14.0, 10.0, 200000, i)
            if not ok:
                open_idx.append(i)
                a, c = segs[i][1], segs[i][2]
                print("hop open %s %d len %.1f (%.2f,%.2f)->(%.2f,%.2f)"
                      % (net, i, math.hypot(a[0] - c[0], a[1] - c[1]),
                         a[0], a[1], c[0], c[1]), flush=True)
            else:
                n_ok += 1
        n_alive += (n_ok == len(by_net[net]))
        print("ca chain %-8s %d/%d %.0fs"
              % (net, n_ok, len(by_net[net]), time.time() - t0), flush=True)
    print("ca chain pass done: %d/%d chains intact, routed=%d open=%d %.0fs"
          % (n_alive, len(ca_ids), stats["routed"] - ca_routed0,
             len(open_idx) - ca_open0, time.time() - t0), flush=True)
    # Remaining chains (per-rank CK/CS and the reference nets) run the same
    # chain-order, length-capped pass without negotiation.
    net_ids = sorted(n for n in by_net if n not in D.CA_FLYBY)
    for n, net in enumerate(net_ids):
        # segs were built hop by hop along each chain, so the segment indices
        # inside a net are already in fly-by order
        for i in sorted(by_net[net]):
            if long_hop(i):
                ok = attempt(segs[i], INNER, True, 14.0, 10.0, 300000, i)
            else:
                ok = attempt(segs[i], INNER, True, 6.0, 4.0, 120000, i)
            if not ok:
                open_idx.append(i)
        if (n + 1) % 8 == 0:
            print("other chain %d/%d routed=%d open=%d %.0fs"
                  % (n + 1, len(net_ids), stats["routed"], len(open_idx),
                     time.time() - t0), flush=True)
    print("other chains pass done: %d nets, routed=%d open=%d %.0fs"
          % (len(net_ids), stats["routed"], len(open_idx), time.time() - t0),
          flush=True)

    # Negotiated retry over the opens: progressively wider boxes and pop caps,
    # then all eight signal layers. Every commit goes through the exact copper
    # check, so no retry can introduce a violation.
    rounds = [
        ("inner wide", INNER, True, 12.0, 8.0, 120000),
        ("all layers", ALL_SIG, True, 14.0, 10.0, 200000),
        ("all layers wide", ALL_SIG, True, 18.0, 14.0, 300000),
    ]
    # Each round only works a bounded batch of the opens (the head of the list
    # carries over), so a large open set cannot turn the retry into a multi-hour
    # sweep; the remaining opens are reported rather than chased forever.
    RETRY_BUDGET = 250
    for name, layers, relax, px, py, mx in rounds:
        if not open_idx:
            break
        batch = open_idx[:RETRY_BUDGET]
        rest = open_idx[RETRY_BUDGET:]
        still = []
        rec = 0
        for n, i in enumerate(batch):
            if attempt(segs[i], layers, relax, px, py, mx, i):
                rec += 1
            else:
                still.append(i)
            if (n + 1) % 100 == 0:
                print("retry %s %d/%d recovered=%d open=%d %.0fs"
                      % (name, n + 1, len(batch), rec, len(still),
                         time.time() - t0), flush=True)
        open_idx = still + rest
        print("retry %s done: recovered=%d open=%d %.0fs"
              % (name, rec, len(open_idx), time.time() - t0), flush=True)
    # Rip-up/negotiation pass over the remaining opens. For each open, the
    # foreign copper sitting on its escape corridor is torn up; the kept commits
    # are replayed into a freshly rebuilt router (the board file stays untouched
    # until emit), the open is re-routed into the cleared corridor, and the
    # torn-up segments are re-routed around the new copper. Bounded to two
    # rounds; every commit still passes the exact copper check, so the board
    # stays violation-free.
    hw_path = os.path.join(hw, "ddr4-rdimm-128gb.kicad_pcb")
    RIP_BUDGET = 200
    for rip_round in range(1):
        if not open_idx:
            break
        batch = open_idx[:RIP_BUDGET]
        rest = open_idx[RIP_BUDGET:]
        cbbox = []
        for (bnet, bpath, bidx) in router.commit_log:
            xs = [p[2] for p in bpath]
            ys = [p[1] for p in bpath]
            cbbox.append((min(xs), min(ys), max(xs), max(ys)))
        Rc = int(math.ceil(1.2 / GRID))
        rip = set()
        for i in batch:
            net, a, c = segs[i][0], segs[i][1], segs[i][2]
            code = router.netcode(net)
            for (ex, ey) in ((a[0], a[1]), (c[0], c[1])):
                xc, yc = mm2c(ex), mm2c(ey)
                hits = []
                for j, (bx0, by0, bx1, by1) in enumerate(cbbox):
                    if j in rip:
                        continue
                    bnet, bpath, bidx = router.commit_log[j]
                    if bidx is None or router.netcode(bnet) == code:
                        continue
                    # the CA chains and the DQ buses are protected: tearing
                    # their copper to free a corridor breaks a fly-by chain or
                    # a routed data bus, which costs more than the corridor
                    if bnet in D.CA_FLYBY or bnet.startswith(DQ_PREFIXES):
                        continue
                    if (bx0 <= xc + Rc and bx1 >= xc - Rc
                            and by0 <= yc + Rc and by1 >= yc - Rc):
                        d = (min(abs(bx0 - xc), abs(bx1 - xc))
                             + min(abs(by0 - yc), abs(by1 - yc)))
                        hits.append((d, j))
                hits.sort()
                for d, j in hits[:24]:
                    rip.add(j)
        if not rip:
            break
        print("rip-up round %d: tearing up %d segments, %d opens"
              % (rip_round, len(rip), len(open_idx)), flush=True)
        old_log = router.commit_log
        nboard = Board(hw_path)
        j1_power_landings(nboard, pads)
        nboard._rasterise()
        router = Router(nboard, fanout)
        for j, (bnet, bpath, bidx) in enumerate(old_log):
            if j not in rip:
                router.commit_unchecked(bnet, bpath, bidx)
        rec = 0
        still = []
        for i in batch:
            if attempt(segs[i], ALL_SIG, True, 14.0, 10.0, 150000, i):
                rec += 1
            else:
                still.append(i)
        torn_open = []
        for j in sorted(rip)[:300]:
            bidx = old_log[j][2]
            if bidx is None or bidx >= len(segs):
                continue
            if attempt(segs[bidx], ALL_SIG, True, 14.0, 10.0, 150000, bidx):
                rec += 1
            else:
                torn_open.append(bidx)
        open_idx = sorted(set(still) | set(torn_open)) + rest
        print("rip-up round %d done: recovered=%d open=%d %.0fs"
              % (rip_round, rec, len(open_idx), time.time() - t0), flush=True)

    # Chain repair: the fly-by chains that lost only a few hops get their open
    # segments one more time with escalated caps, on the rip-up board whose
    # torn corridors open the escapes the first pass could not reach. Only the
    # near-complete chains are worth the escalated search, and a hop budget
    # keeps the pass bounded. The CA chains are protected from rip-up above,
    # so their committed copper is still on the board here.
    REPAIR_NET_MAX_OPEN = 15
    REPAIR_HOP_BUDGET = 140
    open_by_net = {}
    for i in open_idx:
        if segs[i][0] in D.CA_FLYBY:
            open_by_net.setdefault(segs[i][0], []).append(i)
    repair = []
    for net in sorted(open_by_net, key=lambda n: (len(open_by_net[n]), n)):
        if len(open_by_net[net]) <= REPAIR_NET_MAX_OPEN:
            repair += open_by_net[net]
    repair = repair[:REPAIR_HOP_BUDGET]
    rec = 0
    fixed = set()
    for n, i in enumerate(repair):
        if attempt(segs[i], INNER, True, 18.0, 14.0, 600000, i):
            rec += 1
            fixed.add(i)
        elif attempt(segs[i], ALL_SIG, True, 18.0, 14.0, 1000000, i):
            rec += 1
            fixed.add(i)
        if (n + 1) % 20 == 0:
            print("chain repair %d/%d recovered=%d %.0fs"
                  % (n + 1, len(repair), rec, time.time() - t0), flush=True)
    open_idx = [j for j in open_idx if j not in fixed]
    print("chain repair done: %d hops repaired, %d opens left, %.0fs"
          % (rec, len(open_idx), time.time() - t0), flush=True)

    # Finish pass: chains within a few hops of completion get one more
    # escalated attempt each, on the final board state. The bounded repair
    # pass above spends its budget on the longest repair lists first and
    # misses the last hops of the nearest chains (measured: the CKE0 64 mm
    # rank-boundary traversal only commits here, closing the chain).
    FINISH_NET_MAX_OPEN = 7
    open2 = {}
    for i in open_idx:
        if segs[i][0] in D.CA_FLYBY:
            open2.setdefault(segs[i][0], []).append(i)
    fin = []
    for net in sorted(open2, key=lambda n: (len(open2[n]), n)):
        if len(open2[net]) <= FINISH_NET_MAX_OPEN:
            fin += open2[net]
    rec2 = 0
    fixed2 = set()
    for n, i in enumerate(fin):
        if attempt(segs[i], INNER, True, 18.0, 14.0, 600000, i):
            rec2 += 1
            fixed2.add(i)
        elif attempt(segs[i], ALL_SIG, True, 18.0, 14.0, 1200000, i):
            rec2 += 1
            fixed2.add(i)
        if (n + 1) % 20 == 0:
            print("chain finish %d/%d recovered=%d %.0fs"
                  % (n + 1, len(fin), rec2, time.time() - t0), flush=True)
    open_idx = [j for j in open_idx if j not in fixed2]
    print("chain finish pass: %d hops repaired on %d near-complete chains, "
          "%d opens left, %.0fs"
          % (rec2, sum(1 for n in open2 if len(open2[n]) <= FINISH_NET_MAX_OPEN),
             len(open_idx), time.time() - t0), flush=True)

    for i in open_idx:
        net, a, c = segs[i][0], segs[i][1], segs[i][2]
        print("open: %s (%.2f, %.2f) -> (%.2f, %.2f)"
              % (net, a[0], a[1], c[0], c[1]))

    # SPD bus: U1 fan-out sites straight to the U15 pads on F.Cu, the EEPROM
    # carries no fan-out vias of its own. VDDSPD also runs through the net
    # plan with its J1 endpoint; the extra F.Cu link is a harmless second
    # connection of the same net.
    u15 = u15_pad_sites(board)
    nets = D.net_pins()
    for net in sorted(SPD_NETS):
        pins = nets.get(net, [])
        u1 = next(((r, p) for r, p in pins if r == "U1"), None)
        p15 = next(((r, p) for r, p in pins if r == "U15"), None)
        if u1 is None or p15 is None:
            continue
        site = fanout.get((u1[0], u1[1]))
        pad = u15.get(p15[1])
        if site is None or pad is None:
            print("no endpoint: %s" % net)
            continue
        attempt((net, (site[0], site[1], None), (pad[0], pad[1], None),
                 None, None, None, None),
                [LAYERS.index(P.F_Cu)], False, 6.0, 4.0, None)

    # the U15 ground pad lands on the GND planes through a via on the pad
    gnd = u15.get("4")
    if gnd is not None and "GND" in board.nets:
        add_via(board.b, board.nets["GND"], gnd)

    n_tracks, n_vias = emit(board, router)
    board.b.Save(path)
    open_set = set(open_idx)
    chain_segs = {}
    for i, (net, side) in enumerate(seg_side):
        if net in D.CA_FLYBY:
            chain_segs.setdefault((net, side), []).append(i)
    intact = sum(1 for idxs in chain_segs.values() if not open_set.intersection(idxs))
    print("routing done in %.1fs: %d segments routed, %d tracks, %d new vias, "
          "%d segments without a path, %d rejected at the copper check, "
          "%d/%d fly-by branch chains intact"
          % (time.time() - t0, stats["routed"], n_tracks, n_vias,
             len(open_idx), stats["rejected"], intact, len(chain_segs)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
