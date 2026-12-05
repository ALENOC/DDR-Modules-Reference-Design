"""Grid router for the DDR4 UDIMM board.

A deterministic A* router on a 0.1 mm grid over the four signal layers
(F.Cu, In2.Cu, In4.Cu, In5.Cu, B.Cu). It is written for this card, not as a general
autorouter:

  * fly-by nets (clock, command, address, control) are routed as a chain
    contact > U1 > U2 > U3 > U4 > U6 > U7 > U8 > U9 > termination, and every
    segment may not touch earlier segments of the same net, so no T branches;
  * byte lane nets are point to point, contact to the DRAM fan-out via;
  * supply pads that belong to a plane get a short stub and a via;
  * clearance is checked against real copper geometry (pads, tracks, vias,
    board edge) so the result passes KiCad DRC with the project rules.

The result is a first routing pass. Length matching (byte lanes, CK vs. DQS,
fly-by segments) is reported by report.py and still has to be tuned by hand.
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
from ddrgen.pinouts import ddr4_x8_fbga78 as X8  # noqa: E402

GRID = 0.1
OX, OY = gen_pcb.OX, gen_pcb.OY
# eight layer card: In1 GND, In3 VDD, In6 GND are planes
LAYERS = [P.F_Cu, P.In2_Cu, P.In4_Cu, P.In5_Cu, P.B_Cu]
LNAME = ["F.Cu", "In2.Cu", "In4.Cu", "In5.Cu", "B.Cu"]
CLR = 0.10                    # copper clearance (net classes)
TW = 0.10                     # routed track width
MARGIN = 0.025                # grid safety margin
INFL = CLR + TW / 2 + MARGIN  # keep-out around foreign copper for a track centre
VIA_R = 0.20
VIA_COST = 12.0
EDGE_CLR = 0.25
R_TW_MIN = 0.1001
# direction cost factors per layer: (horizontal, vertical, diagonal)
DIRCOST = [(1.0, 1.0, 1.0), (1.0, 1.6, 1.3), (1.6, 1.0, 1.3), (1.0, 1.6, 1.3), (1.15, 1.0, 1.1)]

NX = int(math.ceil(D.CARD_W / GRID)) + 1
NY = int(math.ceil(D.CARD_H / GRID)) + 1


def c2mm(i):
    return i * GRID


FENCE_NET = -7                # temporary owner that blocks a region for one net


def mm2c(v):
    return int(round(v / GRID))


class Grid:
    def __init__(self, board):
        self.board = board
        self.own = [np.full((NY, NX), -1, np.int32) for _ in LAYERS]
        self.cu = [np.full((NY, NX), -1, np.int32) for _ in LAYERS]
        self.no_via = np.zeros((NY, NX), bool)
        ys, xs = np.mgrid[0:NY, 0:NX]
        self.X = xs * GRID
        self.Y = ys * GRID
        self._edge()
        self._load()

    # ------------------------------------------------------------ geometry
    def _edge(self):
        """Block everything outside the card or closer than the edge clearance."""
        E = D.EDGE
        X, Y = self.X, self.Y
        inside = (X >= 0) & (X <= D.CARD_W) & (Y >= 0) & (Y <= D.CARD_H)
        rise = np.vectorize(E.edge_rise)(X[0])[None, :]
        inside &= Y <= D.CARD_H - rise
        # key notch
        inside &= ~((np.abs(X - E.KEY_CENTER_X) <= E.KEY_WIDTH / 2) & (Y >= D.CARD_H - E.KEY_DEPTH))
        # side latch notches (1.5 mm deep)
        for y0, y1 in ((D.CARD_H - 17.6, D.CARD_H - 14.6), (D.CARD_H - 11.0, D.CARD_H - 8.0)):
            band = (Y >= y0) & (Y <= y1)
            inside &= ~(band & ((X <= 1.5) | (X >= D.CARD_W - 1.5)))
        # chamfers
        inside &= ~((X + Y) < 1.25)
        inside &= ~(((D.CARD_W - X) + Y) < 1.25)
        # erode by the edge clearance plus half a track (outside the array is outside)
        ok = erode(inside, disk((EDGE_CLR + TW / 2 + MARGIN) / GRID))
        for L in self.own:
            L[~ok] = -2
        # vias: outside the contact rule area and further from the edge
        self.no_via |= Y >= D.CONTACT_TOP_Y - 0.25 - VIA_R - 0.05
        self.no_via |= ~erode(inside, disk((EDGE_CLR + VIA_R + MARGIN) / GRID))

    def mark(self, li, net, kind, geo, infl=INFL):
        """Rasterise one copper primitive of net on layer index li."""
        if kind == "circle":
            cx, cy, r = geo
            x0, y0, x1, y1 = cx - r, cy - r, cx + r, cy + r
        elif kind == "rect":
            x0, y0, x1, y1 = geo
        else:  # seg
            ax, ay, bx, by, hw = geo
            x0, y0, x1, y1 = min(ax, bx) - hw, min(ay, by) - hw, max(ax, bx) + hw, max(ay, by) + hw
        i0 = max(0, int(math.floor((x0 - infl) / GRID)))
        i1 = min(NX - 1, int(math.ceil((x1 + infl) / GRID)))
        j0 = max(0, int(math.floor((y0 - infl) / GRID)))
        j1 = min(NY - 1, int(math.ceil((y1 + infl) / GRID)))
        if i1 < i0 or j1 < j0:
            return
        X = self.X[j0:j1 + 1, i0:i1 + 1]
        Y = self.Y[j0:j1 + 1, i0:i1 + 1]
        if kind == "circle":
            d = np.hypot(X - cx, Y - cy) - r
        elif kind == "rect":
            dx = np.maximum(np.maximum(x0 - X, X - x1), 0)
            dy = np.maximum(np.maximum(y0 - Y, Y - y1), 0)
            d = np.hypot(dx, dy)
            inside = (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
            d = np.where(inside, -1.0, d)
        else:
            vx, vy = bx - ax, by - ay
            ll = vx * vx + vy * vy
            if ll < 1e-12:
                t = np.zeros_like(X)
            else:
                t = np.clip(((X - ax) * vx + (Y - ay) * vy) / ll, 0, 1)
            d = np.hypot(X - (ax + t * vx), Y - (ay + t * vy)) - hw
        own = self.own[li][j0:j1 + 1, i0:i1 + 1]
        m = d <= infl + 1e-9
        free = own == -1
        own[m & free] = net
        own[m & ~free & (own != net)] = -2
        cu = self.cu[li][j0:j1 + 1, i0:i1 + 1]
        cu[(d <= 1e-9) & ((cu == -1) | (cu == net))] = net

    def _load(self):
        b = self.board
        for fp in b.GetFootprints():
            for pad in fp.Pads():
                net = pad.GetNetCode() if pad.GetNetCode() > 0 else -3
                pos = pad.GetPosition()
                cx, cy = P.ToMM(pos.x) - OX, P.ToMM(pos.y) - OY
                for li, L in enumerate(LAYERS):
                    if not pad.IsOnLayer(L):
                        continue
                    if pad.GetShape(L) == P.PAD_SHAPE_CIRCLE:
                        r = P.ToMM(pad.GetSize(L).x) / 2
                        self.mark(li, net, "circle", (cx, cy, r))
                    else:
                        bb = pad.GetBoundingBox()
                        self.mark(li, net, "rect", (P.ToMM(bb.GetLeft()) - OX, P.ToMM(bb.GetTop()) - OY,
                                                    P.ToMM(bb.GetRight()) - OX, P.ToMM(bb.GetBottom()) - OY))
        for t in b.GetTracks():
            self.add_item(t)

    def add_item(self, t):
        net = t.GetNetCode()
        if t.GetClass() == "PCB_VIA":
            p = t.GetPosition()
            cx, cy = P.ToMM(p.x) - OX, P.ToMM(p.y) - OY
            try:
                r = P.ToMM(t.GetWidth(P.F_Cu)) / 2
            except TypeError:
                r = P.ToMM(t.GetWidth()) / 2
            for li in range(len(LAYERS)):
                self.mark(li, net, "circle", (cx, cy, r))
            self.mark_via_keepout(cx, cy, r)
        else:
            li = LAYERS.index(t.GetLayer()) if t.GetLayer() in LAYERS else None
            if li is None:
                return
            a, e = t.GetStart(), t.GetEnd()
            self.mark(li, net, "seg", (P.ToMM(a.x) - OX, P.ToMM(a.y) - OY, P.ToMM(e.x) - OX,
                                       P.ToMM(e.y) - OY, P.ToMM(t.GetWidth()) / 2))

    def mark_via_keepout(self, cx, cy, r):
        """Hole to hole spacing: no new via centre closer than 0.6 mm."""
        rr = 0.6
        i0, i1 = max(0, mm2c(cx - rr)), min(NX - 1, mm2c(cx + rr))
        j0, j1 = max(0, mm2c(cy - rr)), min(NY - 1, mm2c(cy + rr))
        X = self.X[j0:j1 + 1, i0:i1 + 1]
        Y = self.Y[j0:j1 + 1, i0:i1 + 1]
        self.no_via[j0:j1 + 1, i0:i1 + 1] |= np.hypot(X - cx, Y - cy) < rr - 1e-9


def disk(r_cells):
    out = []
    R = int(math.ceil(r_cells))
    for dy in range(-R, R + 1):
        for dx in range(-R, R + 1):
            if dx * dx + dy * dy <= r_cells * r_cells + 1e-9:
                out.append((dy, dx))
    return out


VIA_DISK = disk(2.0)  # cells; guarantees via ring and hole clearance on the 0.1 mm grid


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


# ---------------------------------------------------------------- router
class Router:
    def __init__(self, board):
        self.b = board
        self.g = Grid(board)
        self.added = []
        self.failed = []
        self.netcode = {n: board.FindNet(n).GetNetCode() for n in D.all_nets()}
        self.vias = {}
        for t in board.GetTracks():
            if t.GetClass() == "PCB_VIA":
                p = t.GetPosition()
                self.vias.setdefault(t.GetNetCode(), []).append(
                    (mm2c(P.ToMM(p.x) - OX), mm2c(P.ToMM(p.y) - OY)))
        self.chip_mask = {}
        for ref in D.DRAMS:
            cx, cy = D.dram_center(ref)
            m = np.zeros((NY, NX), bool)
            m[mm2c(cy - 5.75):mm2c(cy + 5.75) + 1, mm2c(cx - 4.0):mm2c(cx + 4.0) + 1] = True
            self.chip_mask[ref] = m
        self.chain_items = {}

    # ----------------------------------------------------------- objects
    def pad_cells(self, ref, pad_num, net):
        fp = self.b.FindFootprintByReference(ref)
        pad = [p for p in fp.Pads() if p.GetNumber() == pad_num][0]
        cells = []
        for li, L in enumerate(LAYERS):
            if pad.IsOnLayer(L):
                bb = pad.GetBoundingBox()
                x0, x1 = P.ToMM(bb.GetLeft()) - OX, P.ToMM(bb.GetRight()) - OX
                y0, y1 = P.ToMM(bb.GetTop()) - OY, P.ToMM(bb.GetBottom()) - OY
                for j in range(mm2c(y0), mm2c(y1) + 1):
                    for i in range(mm2c(x0), mm2c(x1) + 1):
                        if 0 <= i < NX and 0 <= j < NY and self.g.cu[li][j, i] == net:
                            cells.append((li, i, j))
        if not cells:
            raise RuntimeError(f"no cells for {ref}.{pad_num}")
        return cells

    def via_cells(self, x, y, net):
        i, j = mm2c(x), mm2c(y)
        return [(li, i, j) for li in range(len(LAYERS)) if self.g.cu[li][j, i] == net]

    def fanout_via(self, ref, ball):
        return gen_pcb.fanout_via(ref, ball)

    # ----------------------------------------------------------- A*
    def astar(self, net, starts, targets=None, target_net_copper=False, drop_via=False,
              via_region=None, extra_block=None, margin=4.0, layers=None, wide=False,
              tgt_exclude=None, tgt_only=None):
        """Search from start cells to target cells (or to any copper of the net,
        or to any spot where a via to a plane can be dropped)."""
        pts = [(i, j) for (_, i, j) in starts] + [(i, j) for (_, i, j) in (targets or [])]
        i0 = max(0, min(p[0] for p in pts) - mm2c(margin))
        i1 = min(NX - 1, max(p[0] for p in pts) + mm2c(margin))
        j0 = max(0, min(p[1] for p in pts) - mm2c(margin))
        j1 = min(NY - 1, max(p[1] for p in pts) + mm2c(margin))
        wx, wy = i1 - i0 + 1, j1 - j0 + 1
        nl = len(LAYERS)
        use = layers if layers is not None else list(range(nl))
        allowed = []
        for li in range(nl):
            o = self.g.own[li][j0:j1 + 1, i0:i1 + 1]
            a = (o == -1) | (o == net)
            if extra_block is not None:
                a &= ~extra_block[li][j0:j1 + 1, i0:i1 + 1]
            if li not in use:
                a[:] = False
            if wide:
                a = erode(a, disk(1.0))
            allowed.append(a)
        via_ok = ~self.g.no_via[j0:j1 + 1, i0:i1 + 1]
        for li in range(nl):
            o = self.g.own[li][j0:j1 + 1, i0:i1 + 1]
            a = (o == -1) | (o == net)
            if extra_block is not None:
                a &= ~extra_block[li][j0:j1 + 1, i0:i1 + 1]
            via_ok &= erode(a, VIA_DISK)
        if via_region is not None:
            via_ok &= via_region[j0:j1 + 1, i0:i1 + 1]
        N = wx * wy
        A = np.concatenate([a.ravel() for a in allowed]).tolist()
        V = via_ok.ravel().tolist()
        tgt = set()
        if targets:
            for (li, i, j) in targets:
                if i0 <= i <= i1 and j0 <= j <= j1:
                    tgt.add(li * N + (j - j0) * wx + (i - i0))
        if target_net_copper:
            for li in range(nl):
                cu = self.g.cu[li][j0:j1 + 1, i0:i1 + 1] == net
                if extra_block is not None:
                    cu &= ~extra_block[li][j0:j1 + 1, i0:i1 + 1]
                for k in np.flatnonzero(cu):
                    tgt.add(li * N + int(k))
        src = set()
        for (li, i, j) in starts:
            src.add(li * N + (j - j0) * wx + (i - i0))
        tgt -= src
        for (li, i, j) in (tgt_exclude or ()):
            if i0 <= i <= i1 and j0 <= j <= j1:
                tgt.discard(li * N + (j - j0) * wx + (i - i0))
        if tgt_only is not None:
            keep = set()
            for (li, i, j) in tgt_only:
                if i0 <= i <= i1 and j0 <= j <= j1:
                    keep.add(li * N + (j - j0) * wx + (i - i0))
            tgt &= keep
        if not tgt and not drop_via:
            return None
        if tgt:
            tj = [((k % N) // wx, (k % N) % wx) for k in tgt]
            ty0, ty1 = min(t[0] for t in tj), max(t[0] for t in tj)
            tx0, tx1 = min(t[1] for t in tj), max(t[1] for t in tj)
        else:
            ty0 = ty1 = tx0 = tx1 = None

        def h(x, y):
            if ty0 is None:
                return 0.0
            dx = tx0 - x if x < tx0 else (x - tx1 if x > tx1 else 0)
            dy = ty0 - y if y < ty0 else (y - ty1 if y > ty1 else 0)
            return max(dx, dy) + 0.4142 * min(dx, dy)

        INF = float("inf")
        g = {}
        came = {}
        heap = []
        for s in src:
            g[s] = 0.0
            r = s % N
            heapq.heappush(heap, (h(r % wx, r // wx), 0.0, s))
        dirs = [(1, 0, 1.0, 0), (-1, 0, 1.0, 0), (0, 1, 1.0, 1), (0, -1, 1.0, 1),
                (1, 1, 1.4142, 2), (1, -1, 1.4142, 2), (-1, 1, 1.4142, 2), (-1, -1, 1.4142, 2)]
        GOAL = -1
        best_goal = None
        expanded = 0
        limit = 2_000_000
        while heap:
            f, gc, node = heapq.heappop(heap)
            if node == GOAL:
                break
            if node < 0:
                continue
            if gc > g.get(node, INF):
                continue
            if node in tgt:
                best_goal = node
                break
            expanded += 1
            if expanded > limit:
                break
            li, r = divmod(node, N)
            y, x = divmod(r, wx)
            dc = DIRCOST[li]
            if drop_via and V[r] and node not in src:
                ng = gc + VIA_COST
                if ng < g.get(("goal",), INF):
                    g[("goal",)] = ng
                    came[("goal",)] = node
                    heapq.heappush(heap, (ng, ng, GOAL))
            for ddx, ddy, base, kind in dirs:
                nx, ny = x + ddx, y + ddy
                if nx < 0 or ny < 0 or nx >= wx or ny >= wy:
                    continue
                nr = ny * wx + nx
                nn = li * N + nr
                if not A[nn]:
                    continue
                if kind == 2 and not (A[li * N + y * wx + nx] and A[li * N + ny * wx + x]):
                    continue
                ng = gc + base * dc[kind]
                if ng < g.get(nn, INF):
                    g[nn] = ng
                    came[nn] = node
                    heapq.heappush(heap, (ng + h(nx, ny), ng, nn))
            if V[r]:
                for l2 in use:
                    if l2 == li:
                        continue
                    nn = l2 * N + r
                    if not A[nn]:
                        continue
                    ng = gc + VIA_COST
                    if ng < g.get(nn, INF):
                        g[nn] = ng
                        came[nn] = node
                        heapq.heappush(heap, (ng + h(x, y), ng, nn))
        end_via = False
        if best_goal is None:
            if ("goal",) in came:
                best_goal = came[("goal",)]
                end_via = True
            else:
                return None
        path = []
        n = best_goal
        while True:
            li, r = divmod(n, N)
            y, x = divmod(r, wx)
            path.append((li, x + i0, y + j0))
            if n in src:
                break
            n = came[n]
        path.reverse()
        return path, end_via

    # ----------------------------------------------------------- commit
    def commit(self, net, path, end_via=False, width=TW):
        """Turn a cell path into tracks and vias on the board and the grid."""
        items = []
        if len(path) >= 2:
            seg_start = path[0]
            prev = path[0]
            prev_dir = None
            for cur in path[1:]:
                if cur[0] != prev[0]:
                    if seg_start != prev:
                        items.append(("t", seg_start, prev))
                    items.append(("v", prev))
                    seg_start = cur
                    prev_dir = None
                    prev = cur
                    continue
                d = (cur[1] - prev[1], cur[2] - prev[2])
                if prev_dir is not None and d != prev_dir:
                    items.append(("t", seg_start, prev))
                    seg_start = prev
                prev_dir = d
                prev = cur
            if seg_start != prev:
                items.append(("t", seg_start, prev))
        if end_via:
            items.append(("v", path[-1]))
        ni = self.b.FindNet(net)
        for it in items:
            if it[0] == "t":
                (la, ia, ja), (lb, ib, jb) = it[1], it[2]
                t = P.PCB_TRACK(self.b)
                t.SetStart(P.VECTOR2I(P.FromMM(OX + c2mm(ia)), P.FromMM(OY + c2mm(ja))))
                t.SetEnd(P.VECTOR2I(P.FromMM(OX + c2mm(ib)), P.FromMM(OY + c2mm(jb))))
                t.SetLayer(LAYERS[la])
                t.SetWidth(P.FromMM(width))
                t.SetNet(ni)
            else:
                (_, i, j) = it[1]
                t = P.PCB_VIA(self.b)
                t.SetPosition(P.VECTOR2I(P.FromMM(OX + c2mm(i)), P.FromMM(OY + c2mm(j))))
                t.SetLayerPair(P.F_Cu, P.B_Cu)
                t.SetWidth(P.FromMM(2 * VIA_R))
                t.SetDrill(P.FromMM(0.2))
                t.SetNet(ni)
                self.vias.setdefault(net, []).append((i, j))
            self.b.Add(t)
            self.g.add_item(t)
            self.added.append(t)
        return items

    def segment_mask(self, items):
        """Cells around committed items, used to keep later chain segments away."""
        m = [np.zeros((NY, NX), bool) for _ in LAYERS]
        for it in items:
            if it[0] == "t":
                (la, ia, ja), (lb, ib, jb) = it[1], it[2]
                self._mask_seg(m[la], c2mm(ia), c2mm(ja), c2mm(ib), c2mm(jb), 0.25)
            else:
                (_, i, j) = it[1]
                for L in m:
                    self._mask_seg(L, c2mm(i), c2mm(j), c2mm(i), c2mm(j), 0.45)
        return m

    def _mask_seg(self, L, ax, ay, bx, by, r):
        i0, i1 = max(0, mm2c(min(ax, bx) - r)), min(NX - 1, mm2c(max(ax, bx) + r))
        j0, j1 = max(0, mm2c(min(ay, by) - r)), min(NY - 1, mm2c(max(ay, by) + r))
        X = self.g.X[j0:j1 + 1, i0:i1 + 1]
        Y = self.g.Y[j0:j1 + 1, i0:i1 + 1]
        vx, vy = bx - ax, by - ay
        ll = vx * vx + vy * vy
        t = np.zeros_like(X) if ll < 1e-12 else np.clip(((X - ax) * vx + (Y - ay) * vy) / ll, 0, 1)
        L[j0:j1 + 1, i0:i1 + 1] |= np.hypot(X - (ax + t * vx), Y - (ay + t * vy)) <= r

    # ----------------------------------------------------------- jobs
    def connect(self, name, net, starts, targets, **kw):
        for margin in (kw.pop("margin", 4.0), 12.0, 40.0, 140.0):
            res = self.astar(net, starts, targets, margin=margin, **kw)
            if res:
                return res
        return None

    def route_segment(self, netname, nodes, k, chips, relax=False):
        """Route fly-by segment k (nodes[k] > nodes[k+1]) without touching earlier
        segments of the same net, and (unless relax) outside the packages that
        are not part of this segment."""
        net = self.netcode[netname]
        items = self.chain_items.setdefault(netname, [])
        block = self.segment_mask(items) if items else [np.zeros((NY, NX), bool) for _ in LAYERS]
        a, b = nodes[k], nodes[k + 1]
        if not relax:
            others = np.zeros((NY, NX), bool)
            for ref, m in self.chip_mask.items():
                if ref not in chips:
                    others |= m
            for L in block:
                L |= others
        for (li, i, j) in a + b:
            for L in block:
                L[max(0, j - 4):j + 5, max(0, i - 4):i + 5] = False
        global VIA_COST
        saved = VIA_COST
        if relax:
            VIA_COST = 6.0
        try:
            res = self.connect(netname, net, a, b, extra_block=block, margin=3.0)
        finally:
            VIA_COST = saved
        if not res:
            return False
        path, ev = res
        items.extend(self.commit(net, path, ev))
        return True

    def route_tree(self, netname, terminals, wide=False, layers=None):
        """Connect a list of terminals (cell lists) into one tree, nearest first."""
        net = self.netcode[netname]
        done = [terminals[0]]
        rest = terminals[1:]
        tree = self.flood(net, terminals[0])
        while rest:
            # nearest remaining terminal to anything already connected
            def dist(t):
                return min(abs(t[0][1] - d[0][1]) + abs(t[0][2] - d[0][2]) for d in done)
            rest.sort(key=dist)
            t = rest.pop(0)
            # only copper already joined to the tree is a target: a via rim or a
            # dog-bone next to the terminal itself, or another terminal still to
            # connect, would leave islands
            tf = self.flood(net, t)
            if tf & tree:
                tree |= tf
                done.append(t)
                continue
            res = None
            if layers is not None:
                # outer layers first: the inner ones are the fly-by's
                res = self.connect(netname, net, t, None, target_net_copper=True, wide=wide, margin=3.0,
                                   tgt_only=tree, layers=layers)
            if not res:
                res = self.connect(netname, net, t, None, target_net_copper=True, wide=wide, margin=3.0,
                                   tgt_only=tree)
            if not res:
                self.failed.append(f"{netname} terminal {t[0]}")
                continue
            path, ev = res
            self.commit(net, path, ev, width=0.2 if wide else TW)
            done.append(t)
            tree = self.flood(net, list(tree) + list(t) + list(path))

    def flood(self, net, cells, limit=400_000):
        """Grid copper of the net connected to the given cells. Layers join only
        where the net has copper on every routing layer (a through via)."""
        nl = len(LAYERS)
        cu = self.g.cu
        seen = set()
        stack = []
        for c in cells:
            if c not in seen:
                seen.add(c)
                stack.append(c)
        while stack and len(seen) < limit:
            l, i, j = stack.pop()
            nb = [(l, i + 1, j), (l, i - 1, j), (l, i, j + 1), (l, i, j - 1)]
            if all(cu[m][j, i] == net for m in range(nl)):
                nb += [(m, i, j) for m in range(nl) if m != l]
            for (l2, i2, j2) in nb:
                if (l2, i2, j2) in seen or not (0 <= i2 < NX and 0 <= j2 < NY):
                    continue
                if cu[l2][j2, i2] == net:
                    seen.add((l2, i2, j2))
                    stack.append((l2, i2, j2))
        return seen

    def plane_stub(self, netname, ref, pad_num, region=None):
        net = self.netcode[netname]
        cells = self.pad_cells(ref, pad_num, net)
        if ref == "J1":
            # contact stubs go straight up above their own finger, so the signal
            # contacts next to them keep a free exit
            # the via sits half a contact pitch to the side: straight above the
            # contact it would block the signal contact on the other card side
            xs = [i for (_, i, _) in cells]
            cx = (min(xs) + max(xs)) / 2 * GRID
            band = np.zeros((NY, NX), bool)
            for side in (-1, 1):
                xm = cx + side * D.EDGE.PITCH / 2
                # only cells whose centre is within 0.06 mm of the half pitch line:
                # one cell closer to a contact blocks that contact's exit
                for i in range(max(0, mm2c(xm) - 2), min(NX, mm2c(xm) + 3)):
                    if abs(i * GRID - xm) <= 0.06 + 1e-9:
                        band[:, i] = True
            band[:mm2c(D.CONTACT_TOP_Y - 2.0), :] = False
            region = band if region is None else (region & band)
        li = cells[0][0]
        ci, cj = cells[len(cells) // 2][1], cells[len(cells) // 2][2]
        near = [(li, i, j) for (i, j) in self.vias.get(net, [])
                if abs(i - ci) <= 25 and abs(j - cj) <= 25
                and (region is None or region[j, i])]
        for margin in (2.5, 5.0):
            res = self.astar(net, cells, near or None, drop_via=True, via_region=region,
                             margin=margin, layers=[li])
            if res:
                path, ev = res
                self.commit(net, path, ev, width=0.2)
                return True
        self.failed.append(f"{netname} plane stub {ref}.{pad_num}")
        return False


# ---------------------------------------------------------------- job list
def chain_nodes(r, netname, with_refs=False):
    """J1 contact, then per fly-by position the fan-out vias of the net on the
    front and back package (one via when a mirrored pair shares it, two when
    not, the nearer one first), then the termination resistor."""
    code = r.netcode[netname]
    nodes, refs = [], []
    edge_pins = [p for p, n in D.BY_REF["J1"].pins.items() if n == netname]
    nodes.append(r.pad_cells("J1", edge_pins[0], code))
    refs.append(["J1"])
    prev = None
    for ref in D.FLYBY_ORDER:
        vias = {}
        for rr in (ref, D.PARTNER[ref]):
            for b, n in D.BY_REF[rr].pins.items():
                if n == netname:
                    vias.setdefault(tuple(r.fanout_via(rr, b)), []).append(rr)
        items = list(vias.items())
        if prev is not None and len(items) > 1:
            items.sort(key=lambda kv: abs(kv[0][0] - prev[0]) + abs(kv[0][1] - prev[1]))
        for (x, y), rr in items:
            nodes.append(r.via_cells(x, y, code))
            refs.append(rr)
            prev = (x, y)
    term = [p for p in D.PARTS if p.ref.startswith("R") and netname in p.pins.values()
            and any(v == "VTT" or (v or "").endswith("_TERM") for v in p.pins.values())]
    if term:
        pn = [k for k, v in term[0].pins.items() if v == netname][0]
        nodes.append(r.pad_cells(term[0].ref, pn, code))
        refs.append(["term"])
    return (nodes, refs) if with_refs else nodes


def position_refs(refs):
    out = []
    for rr in refs:
        if rr in D.DRAMS:
            out += [rr, D.PARTNER[rr]]
    return sorted(set(out))


def supply_chain(r, netname):
    """Terminals of a supply net in nearest neighbour order from the leftmost
    one, as consecutive pairs (a chain is a valid tree for a supply)."""
    ts = terminals_of(r, netname)

    def centre(t):
        return (sum(c[1] for c in t) / len(t), sum(c[2] for c in t) / len(t))
    # start at the leftmost terminal
    rest = sorted(ts, key=lambda t: centre(t)[0])
    order = [rest.pop(0)]
    while rest:
        cx, cy = centre(order[-1])
        rest.sort(key=lambda t: abs(centre(t)[0] - cx) + abs(centre(t)[1] - cy))
        order.append(rest.pop(0))
    # terminals sharing a via (front and back ball of one net) collapse
    out = []
    for a, b in zip(order, order[1:]):
        if set(a) & set(b):
            continue
        out.append((a, b))
    return out


def terminals_of(r, netname, skip_refs=()):
    """Every connection point of a net: pads, but DRAM balls are replaced by
    their fan-out via."""
    out = []
    net = r.netcode[netname]
    for p in D.PARTS:
        if p.ref in skip_refs:
            continue
        for pin, n in p.pins.items():
            if n != netname:
                continue
            if p.ref in D.DRAMS:
                x, y = r.fanout_via(p.ref, pin)
                out.append(r.via_cells(x, y, net))
            else:
                out.append(r.pad_cells(p.ref, pin, net))
    return out


def _seg_dist(p, a, b):
    ax, ay, bx, by, px, py = a.x, a.y, b.x, b.y, p.x, p.y
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


def merge_close_vias(board, min_mm=0.45):
    """Chain links of one supply net can drop their vias on top of each other near
    a shared terminal. A same net via closer than min_mm to an earlier one is
    removed and the tracks that ended on it get a short segment to the kept via."""
    lim = P.FromMM(min_mm)
    vias = {}
    for t in board.GetTracks():
        if t.GetClass() == "PCB_VIA":
            vias.setdefault(t.GetNetCode(), []).append(t)
    tracks = {}
    for t in board.GetTracks():
        if t.GetClass() != "PCB_VIA":
            tracks.setdefault(t.GetNetCode(), []).append(t)
    drop, add = [], []
    for net, vs in vias.items():
        kept = []
        for v in vs:
            c = (v.GetPosition().x, v.GetPosition().y)
            near = [k for k in kept if math.hypot(c[0] - k[0], c[1] - k[1]) < lim]
            if not near:
                kept.append(c)
                continue
            k = near[0]
            for t in tracks.get(net, []):
                for e in (t.GetStart(), t.GetEnd()):
                    if (e.x, e.y) == c and c != k:
                        add.append((c, k, t.GetLayer(), net))
            drop.append(v)
    for c, k, layer, net in add:
        n = P.PCB_TRACK(board)
        n.SetStart(P.VECTOR2I(int(c[0]), int(c[1])))
        n.SetEnd(P.VECTOR2I(int(k[0]), int(k[1])))
        n.SetLayer(layer)
        n.SetWidth(P.FromMM(TW))
        n.SetNetCode(net)
        board.Add(n)
    for v in drop:
        board.Delete(v)
    return len(drop)


def snap_ends(board, tol_mm=0.06, prune_mm=0.5):
    """Grid paths can stop on the rim of a via or pad, where KiCad's connectivity
    may not see the contact. Every free track end gets a short segment to the
    centre of the same net via or pad it touches; short stubs that still end in
    nothing are removed. Returns (snapped, pruned)."""
    tol = P.FromMM(tol_mm)
    snapped = pruned = 0
    pads = {}
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            pads.setdefault(pad.GetNetCode(), []).append(pad)
    for rnd in range(4):
        tracks, vias = {}, {}
        for t in board.GetTracks():
            if t.GetClass() == "PCB_VIA":
                vias.setdefault(t.GetNetCode(), []).append(t)
            else:
                tracks.setdefault(t.GetNetCode(), []).append(t)
        add, drop = [], []
        for net, ts in tracks.items():
            if net <= 0:
                continue
            for t in ts:
                lay = t.GetLayer()
                free = []
                for e in (t.GetStart(), t.GetEnd()):
                    if any(o is not t and o.GetLayer() == lay
                           and _seg_dist(e, o.GetStart(), o.GetEnd()) <= o.GetWidth() / 2 - 1000
                           for o in ts):
                        continue
                    if any(math.hypot(e.x - v.GetPosition().x, e.y - v.GetPosition().y)
                           <= v.GetWidth(P.F_Cu) / 2 - 5000 for v in vias.get(net, [])):
                        continue
                    if any(pd.IsOnLayer(lay) and pd.HitTest(e, -5000) for pd in pads.get(net, [])):
                        continue
                    tgt = None
                    for v in vias.get(net, []):
                        c = v.GetPosition()
                        if math.hypot(e.x - c.x, e.y - c.y) <= v.GetWidth(P.F_Cu) / 2 + tol:
                            tgt = c
                            break
                    if tgt is None:
                        for pd in pads.get(net, []):
                            if pd.IsOnLayer(lay) and pd.HitTest(e, tol):
                                tgt = pd.GetPosition()
                                break
                    if tgt is not None:
                        add.append((t, e, tgt))
                    else:
                        free.append(e)
                if free and t.GetLength() <= P.FromMM(prune_mm):
                    drop.append(t)
        for t, e, c in add:
            n = P.PCB_TRACK(board)
            n.SetStart(e)
            n.SetEnd(c)
            n.SetLayer(t.GetLayer())
            n.SetWidth(min(t.GetWidth(), P.FromMM(TW)))
            n.SetNetCode(t.GetNetCode())
            board.Add(n)
        for t in drop:
            board.Remove(t)
        snapped += len(add)
        pruned += len(drop)
        if not add and not drop:
            break
    return snapped, pruned


def main():
    t0 = time.time()
    path = gen_pcb.PCB_PATH
    board = P.LoadBoard(path)
    r = Router(board)
    print(f"grid ready {time.time() - t0:.1f}s")

    # 0. SPD bus first: slow nets, but the EEPROM sits in the busiest corner.
    #    The band right above the contacts belongs to the contact exits and the
    #    plane stubs: an SPD track along it (SA2 starts far from the EEPROM)
    #    would fence every contact it passes. Each SPD net may only cross the
    #    band in the column of its own contact.
    band_j = slice(mm2c(D.CONTACT_TOP_Y - 2.2), mm2c(D.CONTACT_TOP_Y) + 1)
    for net in ("SA0", "SA1", "SA2", "SCL", "SDA", "VDDSPD"):
        fence = np.zeros((NY, NX), bool)
        fence[band_j, :] = True
        for pn, n in D.BY_REF["J1"].pins.items():
            if n == net:
                cx = mm2c(D.EDGE.contact_x(int(pn)))
                fence[band_j, cx - 6:cx + 7] = False
        saved = []
        for li in range(len(LAYERS)):
            o = r.g.own[li]
            m = fence & (o == -1)
            saved.append(m)
            o[m] = FENCE_NET
        r.route_tree(net, terminals_of(r, net))
        for li in range(len(LAYERS)):
            o = r.g.own[li]
            o[saved[li] & (o == FENCE_NET)] = -1
    print(f"SPD nets done {time.time() - t0:.0f}s fails={len(r.failed)}")

    # 1. plane stubs: decoupling and supply contacts get the short paths
    vtt_island = np.zeros((NY, NX), bool)
    vtt_island[mm2c(0.9):mm2c(19.7), mm2c(125.2):mm2c(131.1)] = True
    for p in D.PARTS:
        if p.ref in D.DRAMS:
            continue
        for pin, n in p.pins.items():
            if n == "GND":
                r.plane_stub("GND", p.ref, pin)
            elif n == "VDD":
                r.plane_stub("VDD", p.ref, pin, region=~vtt_island)
            elif n == "VTT" and p.ref != "J1" and not p.ref.startswith("R"):
                r.plane_stub("VTT", p.ref, pin, region=vtt_island)
    print(f"plane stubs done {time.time() - t0:.0f}s fails={len(r.failed)}")
    # the VTT strip on F.Cu feeds every termination resistor: no other net may
    # cross it or drop a via in it (a crossing splits the pour into islands)
    vtt = r.netcode["VTT"]
    js, je = mm2c(0.9 - 0.15), mm2c(19.95 + 0.15) + 1
    is_, ie = mm2c(126.75 - 0.15), mm2c(129.55 + 0.15) + 1
    o = r.g.own[0][js:je, is_:ie]
    o[o == -1] = vtt
    r.g.no_via[js:je, is_:ie] = True

    # 1. VPP and VREFCA reach every DRAM: they join the negotiated phase below as
    #    chains, so they cannot wall off a byte lane before the buses are placed
    # 2. small local nets before the buses, they have no alternative paths
    for ref in D.DRAMS:
        r.route_tree(f"ZQ_{ref}", terminals_of(r, f"ZQ_{ref}"))
    for n in ("CK0_TERM", "CK1_TERM"):
        r.route_tree(n, terminals_of(r, n))
    print(f"local nets done {time.time() - t0:.0f}s fails={len(r.failed)}")

    # 3. fly-by segments and byte lanes, negotiated together
    import pathfinder as PF
    conns = []
    order = list(D.CA_FLYBY)
    w_ck = float(os.environ.get("W_CK", "0.175"))
    node_refs = {}
    for n in order:
        nodes, refs = chain_nodes(r, n, with_refs=True)
        node_refs[n] = refs
        for k in range(len(nodes) - 1):
            chips = position_refs(refs[k] + refs[k + 1]) or ["U1", "U10"]
            conns.append(PF.Conn(len(conns), f"{n} segment {k}", r.netcode[n], nodes[k], nodes[k + 1],
                                 group=n, chips=chips, full_height=True,
                                 width_out=w_ck if n.startswith("CK") and w_ck > R_TW_MIN else None))
    # byte lanes: contact to the rank 0 ball via, then a short link to the rank 1
    # ball via behind it (a T; the idle rank's ODT terminates its stub)
    for ref in D.RANK0:
        back = D.PARTNER[ref]
        nets = sorted({n for n in D.BY_REF[ref].pins.values()
                       if n and (n.startswith("DQ") or n.startswith("DM"))})
        for net in nets:
            code = r.netcode[net]
            pin = [p for p, v in D.BY_REF["J1"].pins.items() if v == net][0]
            ball = [k for k, v in D.BY_REF[ref].pins.items() if v == net][0]
            bball = [k for k, v in D.BY_REF[back].pins.items() if v == net][0]
            x, y = r.fanout_via(ref, ball)
            xb, yb = r.fanout_via(back, bball)
            wo = float(os.environ.get("W_DQS", "0.175")) if net.startswith("DQS") else \
                float(os.environ.get("W_DQ", "0.21"))
            conns.append(PF.Conn(len(conns), net, code, r.pad_cells("J1", pin, code),
                                 r.via_cells(x, y, code), group=net, chips=[ref, back], margin=25,
                                 width_out=wo if wo > R_TW_MIN else None))
            if (x, y) != (xb, yb):
                conns.append(PF.Conn(len(conns), f"{net} link", code, r.via_cells(x, y, code),
                                     r.via_cells(xb, yb, code), group=net, chips=[ref, back], margin=6))
    for n in ("VREFCA", "VPP"):
        for k, (a, b) in enumerate(supply_chain(r, n)):
            conns.append(PF.Conn(len(conns), f"{n} link {k}", r.netcode[n], a, b, group=n,
                                 chips=list(D.DRAMS), margin=30))
    by_name = {c.name: c for c in conns}
    pairs = [(f"DQS{b}_P", f"DQS{b}_N") for b in range(8)]
    pairs += [(f"DQS{b}_P link", f"DQS{b}_N link") for b in range(8)]
    for k_ in (0, 1):
        for k in range(40):
            pairs.append((f"CK{k_}_P segment {k}", f"CK{k_}_N segment {k}"))
    for a, b in pairs:
        cp, cn = by_name.get(a), by_name.get(b)
        if cp and cn:
            cp.pair, cn.pair = cn, cp
    neg = PF.Negotiator(r, conns)
    iters = int(os.environ.get("PF_ITER", "40"))
    failed = neg.run(max_iter=iters, t0=t0)
    if failed:
        # second chance: the dropped connections may also cross other packages
        for c in failed:
            c.chips = list(D.DRAMS)
        neg.pf = 0.5
        failed = neg.run(max_iter=iters, t0=t0, pending=failed)
    # third chance: in the second run only the dropped connections move, so a
    # byte lane member that lost against its own neighbours stays out. Such a
    # lane is rerouted as a whole, with its congestion history cleared.
    lane_of = {}
    for c in conns:
        if " segment " in c.name or c.group in ("VPP", "VREFCA"):
            continue
        net = c.name.split(" link")[0]
        for ref in list(getattr(D, "RANK0", D.DRAMS)):
            if net in D.BY_REF[ref].pins.values():
                lane_of[c.name] = ref
                break
    for ref in sorted({lane_of[c.name] for c in failed if c.name in lane_of}):
        lane = [c for c in conns if lane_of.get(c.name) == ref]
        cells = [(i, j) for c in lane for (_, i, j) in list(c.starts) + list(c.targets)]
        i0 = max(0, min(i for i, _ in cells) - 40)
        i1 = min(NX, max(i for i, _ in cells) + 41)
        for h in neg.histT:
            h[:, i0:i1] = 0
        neg.histV[:, i0:i1] = 0
        saved = {id(c): c.path for c in conns}
        before = failed
        for c in lane:
            neg.rip(c)
        neg.pf = 0.5
        failed = neg.run(max_iter=iters, t0=t0, pending=lane)
        if len(failed) > len(before):
            # worse overall: put the previous paths back
            moved = [c for c in conns if c.path is not saved[id(c)]]
            for c in moved:
                neg.rip(c)
            for c in moved:
                if saved[id(c)] is not None:
                    neg.place(c, saved[id(c)])
            failed = before
        print(f"lane {ref} rerouted, {len(failed)} dropped connections left")
    for c in conns:
        if c.path is not None:
            PF.commit(r, c, neg)
    # repair: a dropped segment may still connect with the routed copper fixed,
    # across any package (a T or a short stub is acceptable for a few nets)
    still = []
    for c in failed:
        res = r.connect(c.name, c.net, c.starts, c.targets, margin=4.0)
        if res:
            r.commit(c.net, *res)
        else:
            still.append(c)
    failed = still
    r.failed += [c.name for c in failed]
    print(f"repair done {time.time() - t0:.0f}s fails={len(r.failed)}")
    # section geometry of every fly-by segment for the SI scripts (si_flyby.py)
    import json
    sections = {}
    for c in conns:
        if " segment " not in c.name:
            continue
        runs = []
        if c.path is not None:
            for a, b in zip(c.path, c.path[1:]):
                if a[0] != b[0]:
                    runs.append(["via", 0.0])
                    continue
                step = GRID * (1.41421356 if a[1] != b[1] and a[2] != b[2] else 1.0)
                lname = LNAME[a[0]]
                if runs and runs[-1][0] == lname:
                    runs[-1][1] += step
                else:
                    runs.append([lname, step])
        k = int(c.name.split()[-1])
        sections.setdefault(c.group, {})[k] = [[n, round(v, 3)] for n, v in runs] if c.path else None
    with open(os.path.join(os.path.dirname(path), "..", "docs", "flyby-sections.json"), "w") as f:
        json.dump({"order": ["J1"] + D.FLYBY_ORDER + ["term"], "nets": sections,
                   "nodes": {n: [list(x) for x in rr] for n, rr in node_refs.items()}}, f, indent=0)
    print(f"negotiated routing done {time.time() - t0:.0f}s fails={len(r.failed)}")

    mv = merge_close_vias(board)
    print(f"merged {mv} close vias of one net")
    sn, pr = snap_ends(board)
    print(f"snapped {sn} track ends, pruned {pr} stubs")
    filler = P.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    P.SaveBoard(path, board)
    with open(os.path.join(os.path.dirname(path), "..", "docs", "routing-log.txt"), "w") as f:
        f.write(f"router run: {len(r.added)} items added, {len(r.failed)} connections failed\n")
        for x in r.failed:
            f.write(x + "\n")
    print(f"saved, {len(r.added)} items, {len(r.failed)} failed, {time.time() - t0:.0f}s")
    for x in r.failed[:60]:
        print("  FAIL", x)


if __name__ == "__main__":
    main()
