"""Negotiated congestion routing (PathFinder style) on the route.py grid.

Every connection is routed on its own, other routed connections are not hard
obstacles but a cost that grows with every pass (present congestion) plus a
history cost on cells that were contested before. Connections that still
overlap others are ripped up and routed again until no overlap is left.
Fixed copper (pads, fan-out vias, plane stubs, earlier trees, board edge)
stays a hard obstacle through route.py's Grid.

Clearances are kept on the 0.1 mm grid with conservative radii (cells):
track centre to track centre more than R_TT, via centre to track centre more
than R_VT, via centre to via centre more than R_VV.
"""

import heapq
import os
import time

import numpy as np

import route as R
from ddrgen import astar_grid as AG

R_TT = 2.0      # allowed >= 2.24 cells: 0.224 mm centre to centre, 0.124 mm gap
R_VT = 3.7      # allowed >= 4.0 cells: 0.40 mm, 0.15 mm gap to a 0.4 mm via
R_VV = 5.4      # allowed >= 5.5 cells: 0.55 mm via pitch (0.15 mm pad gap, 0.35 mm hole gap)
GROUP_FREE = 6  # cells around own end points where same net segments may meet
PAIR_NEAR = 2.5  # partner tracks closer than this (cells) are not allowed
PAIR_BAND = 3.5  # outside this distance from the partner a pair track pays PAIR_COST
PAIR_COST = 0.8

R_TT_W = 3.0    # wide tracks (up to 0.2 mm) outside the BGA fields: allowed >= 3.16 cells
R_VT_W = 4.1    # via centre to a wide track centre: allowed >= 4.12 cells

OFF_TT = R.disk(R_TT)
OFF_TT_W = R.disk(R_TT_W)
OFF_VT_W = R.disk(R_VT_W)
OFF_VT = R.disk(R_VT)
OFF_VV = R.disk(R_VV)
PAD = 7


def dilate(mask, offs):
    H, W = mask.shape
    out = np.zeros_like(mask)
    for dy, dx in offs:
        out[max(0, dy):H + min(0, dy), max(0, dx):W + min(0, dx)] |= \
            mask[max(0, -dy):H - max(0, dy), max(0, -dx):W - max(0, dx)]
    return out


class Conn:
    def __init__(self, cid, name, net, starts, targets, group=None, chips=(), full_height=False,
                 margin=30, width_out=None):
        self.cid = cid
        self.name = name
        self.net = net
        self.starts = starts
        self.targets = targets
        self.group = group
        self.chips = list(chips)
        self.full_height = full_height
        self.margin = margin
        self.width_out = width_out  # track width outside the BGA fields (None: narrow everywhere)
        self.pair = None            # partner connection of a differential pair
        self.path = None
        self.fps = []          # (kind 't'|'v', layer or None, j0, i0, int16 mask)
        self.hard_fail = False
        pts = [(i, j) for (_, i, j) in starts + targets]
        self.ends = pts


class Negotiator:
    def __init__(self, router, conns, log=print):
        self.r = router
        self.g = router.g
        self.conns = conns
        self.log = log
        nl = len(R.LAYERS)
        self.occT = [np.zeros((R.NY, R.NX), np.int16) for _ in range(nl)]
        self.occV = np.zeros((R.NY, R.NX), np.int16)
        self.histT = [np.zeros((R.NY, R.NX), np.float32) for _ in range(nl)]
        self.histV = np.zeros((R.NY, R.NX), np.float32)
        self.groups = {}
        for c in conns:
            if c.group:
                self.groups.setdefault(c.group, []).append(c)
        self.pf = 0.5
        self.hf = 1.0
        self.pf_grow = 1.3
        self.pf_max = 200.0
        self.full = True
        self.rng = np.random.default_rng(int(os.environ.get("PF_SEED", "7")))
        # through traffic belongs above the packages: cells inside a BGA cost more
        chips = np.zeros((R.NY, R.NX), bool)
        for m in router.chip_mask.values():
            chips |= m
        self.narrow = dilate(chips, R.disk(3.0))   # BGA fields plus 0.3 mm: 0.1 mm tracks
        self.narrow[R.mm2c(R.D.CONTACT_TOP_Y - 1.5):, :] = True   # between the contact stubs
        self.field = np.zeros((R.NY, R.NX), np.float32)
        pen = float(os.environ.get("PF_FIELD", "1.0"))
        for m in router.chip_mask.values():
            self.field[m] = pen

    # ------------------------------------------------------------ footprints
    def is_wide(self, c, i, j):
        return c.width_out is not None and not self.narrow[j, i]

    def footprints(self, path, c=None):
        fps = []
        per_layer = {}
        vias = []
        for k, (li, i, j) in enumerate(path):
            w = c is not None and self.is_wide(c, i, j)
            per_layer.setdefault((li, w), []).append((i, j))
            if k and path[k - 1][0] != li and path[k - 1][1:] == (i, j):
                vias.append((i, j))
        narrow_cells = [(i, j) for (_, i, j) in path if not (c is not None and self.is_wide(c, i, j))]
        wide_cells = [(i, j) for (_, i, j) in path if c is not None and self.is_wide(c, i, j)]
        for (li, w), cells in per_layer.items():
            fps.append(("t", li) + self._fp(cells, OFF_TT_W if w else OFF_TT))
        if vias:
            vfp = self._fp(vias, OFF_VT)
            for li in range(len(R.LAYERS)):
                fps.append(("t", li) + vfp)
            fps.append(("v", None) + self._fp(vias, OFF_VV))
        if narrow_cells:
            fps.append(("v", None) + self._fp(narrow_cells, OFF_VT))
        if wide_cells:
            fps.append(("v", None) + self._fp(wide_cells, OFF_VT_W))
        return fps, vias

    def _fp(self, cells, offs):
        ii = [c[0] for c in cells]
        jj = [c[1] for c in cells]
        i0, i1 = max(0, min(ii) - PAD), min(R.NX - 1, max(ii) + PAD)
        j0, j1 = max(0, min(jj) - PAD), min(R.NY - 1, max(jj) + PAD)
        m = np.zeros((j1 - j0 + 1, i1 - i0 + 1), bool)
        m[np.array(jj) - j0, np.array(ii) - i0] = True
        return j0, i0, dilate(m, offs).astype(np.int16)

    def _apply(self, fps, sign):
        for kind, li, j0, i0, m in fps:
            arr = self.occT[li] if kind == "t" else self.occV
            h, w = m.shape
            arr[j0:j0 + h, i0:i0 + w] += sign * m

    def rip(self, c):
        if c.path is not None:
            self._apply(c.fps, -1)
        c.path = None
        c.fps = []

    def place(self, c, path):
        c.path = path
        c.fps, c.vias = self.footprints(path, c)
        self._apply(c.fps, +1)

    def _window_sum(self, members, kind, li, j0, j1, i0, i1):
        """Sum of the members' footprints of one kind and layer inside a window."""
        out = np.zeros((j1 - j0 + 1, i1 - i0 + 1), np.int16)
        for m in members:
            for k, l2, a0, b0, msk in m.fps:
                if k != kind or l2 != li:
                    continue
                h, w = msk.shape
                y0, y1 = max(j0, a0), min(j1, a0 + h - 1)
                x0, x1 = max(i0, b0), min(i1, b0 + w - 1)
                if y0 > y1 or x0 > x1:
                    continue
                out[y0 - j0:y1 - j0 + 1, x0 - i0:x1 - i0 + 1] += msk[y0 - a0:y1 - a0 + 1, x0 - b0:x1 - b0 + 1]
        return out

    # ------------------------------------------------------------ routing
    def window(self, c):
        ii = [p[0] for p in c.ends]
        jj = [p[1] for p in c.ends]
        i0, i1 = max(0, min(ii) - c.margin), min(R.NX - 1, max(ii) + c.margin)
        if c.full_height:
            j0, j1 = 0, R.NY - 1
        else:
            j0, j1 = max(0, min(jj) - c.margin), min(R.NY - 1, max(jj) + c.margin)
        return i0, i1, j0, j1

    def route(self, c):
        g = self.g
        i0, i1, j0, j1 = self.window(c)
        wx, wy = i1 - i0 + 1, j1 - j0 + 1
        nl = len(R.LAYERS)
        group = [m for m in self.groups.get(c.group, []) if m is not c and m.path is not None]
        partner = c.pair if (c.pair is not None and c.pair.path is not None) else None
        exempt = group + ([partner] if partner else [])
        wide_win = ~self.narrow[j0:j1 + 1, i0:i1 + 1]
        chipblock = np.zeros((wy, wx), bool)
        for ref, m in self.r.chip_mask.items():
            if ref not in c.chips:
                chipblock |= m[j0:j1 + 1, i0:i1 + 1]
        free_end = np.zeros((wy, wx), bool)
        for (i, j) in c.ends:
            a, b = max(0, j - j0 - GROUP_FREE), min(wy, j - j0 + GROUP_FREE + 1)
            e, f = max(0, i - i0 - GROUP_FREE), min(wx, i - i0 + GROUP_FREE + 1)
            free_end[a:b, e:f] = True
        hard, cost = [], []
        via_ok = ~g.no_via[j0:j1 + 1, i0:i1 + 1] & ~chipblock
        pair_block = np.zeros((wy, wx), bool)
        if partner:
            # partners are exempt from the congestion count, so every clearance to
            # the partner is a hard rule here: its vias against our tracks and vias,
            # its tracks (any layer) against our vias
            pall = np.zeros((wy, wx), bool)
            pv = np.zeros((wy, wx), bool)
            for (i, j) in getattr(partner, "vias", []):
                if i0 <= i <= i1 and j0 <= j <= j1:
                    pv[j - j0, i - i0] = True
            for (l2, i, j) in partner.path:
                if i0 <= i <= i1 and j0 <= j <= j1:
                    pall[j - j0, i - i0] = True
            for (l2, i, j) in (partner.path[0], partner.path[-1]):
                # fan-out vias at its ends (copper of the net on every layer);
                # a contact or other pad end is not a drill
                if i0 <= i <= i1 and j0 <= j <= j1 and all(
                        g.cu[m][j, i] == partner.net for m in range(nl)):
                    pv[j - j0, i - i0] = True
            pair_block = dilate(pv, OFF_VT_W)
            via_ok &= ~dilate(pall, OFF_VT_W) & ~dilate(pv, OFF_VV)
        for li in range(nl):
            o = g.own[li][j0:j1 + 1, i0:i1 + 1]
            a = (o == -1) | (o == c.net)
            via_ok &= R.erode(a, R.VIA_DISK)
            if c.width_out is not None:
                # a wide track needs 0.05 mm more room from fixed copper
                a = a & (R.erode(a, R.disk(1.0)) | self.narrow[j0:j1 + 1, i0:i1 + 1])
            a = a & ~chipblock
            if group:
                gb = self._window_sum(group, "t", li, j0, j1, i0, i1) > 0
                a &= ~(gb & ~free_end)
                via_ok &= ~(gb & ~free_end)
            if exempt:
                others = self.occT[li][j0:j1 + 1, i0:i1 + 1] - self._window_sum(exempt, "t", li, j0, j1, i0, i1)
            else:
                others = self.occT[li][j0:j1 + 1, i0:i1 + 1]
            extra = np.zeros((wy, wx), np.float32)
            if partner:
                pm = np.zeros((wy, wx), bool)
                for (l2, i, j) in partner.path:
                    if l2 == li and i0 <= i <= i1 and j0 <= j <= j1:
                        pm[j - j0, i - i0] = True
                near = dilate(pm, R.disk(PAIR_NEAR))
                band = dilate(pm, R.disk(PAIR_BAND)) & ~near
                a &= ~near & ~pair_block
                extra[wide_win & ~band] = PAIR_COST
            hard.append(a)
            cost.append(self.pf * others.astype(np.float32) + self.histT[li][j0:j1 + 1, i0:i1 + 1]
                        + self.field[j0:j1 + 1, i0:i1 + 1] + extra)
        ov = self.occV[j0:j1 + 1, i0:i1 + 1]
        if exempt:
            ov = ov - self._window_sum(exempt, "v", None, j0, j1, i0, i1)
        vcost = R.VIA_COST + self.pf * 2.0 * ov.astype(np.float32) + self.histV[j0:j1 + 1, i0:i1 + 1]
        # end cells are always enterable
        for (li, i, j) in c.starts + c.targets:
            hard[li][j - j0, i - i0] = True
        for _ in range(4):
            path = AG.astar(hard, cost, via_ok, vcost, R.DIRCOST, c.starts, c.targets, i0, j0)
            if path is None:
                return None
            # two layer changes close together put two drills of the same net
            # closer than the hole to hole rule: forbid the second spot, retry
            vs = [path[k] for k in range(1, len(path)) if path[k][0] != path[k - 1][0]]
            close = [b for a, b in zip(vs, vs[1:])
                     if (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2 < R_VV ** 2 and (a[1], a[2]) != (b[1], b[2])]
            if not close:
                return path
            for (_, i, j) in close:
                via_ok[max(0, j - j0 - 1):j - j0 + 2, max(0, i - i0 - 1):i - i0 + 2] = False
        return path

    def conflicts(self, c):
        """Number of contested cells on c's path (tracks and vias)."""
        if c.path is None:
            return 0
        group = self.friends(c)
        n = 0
        by_layer = {}
        for (li, i, j) in c.path:
            by_layer.setdefault(li, []).append((i, j))
        for li, cells in by_layer.items():
            ii = np.array([p[0] for p in cells])
            jj = np.array([p[1] for p in cells])
            i0, i1, j0, j1 = ii.min(), ii.max(), jj.min(), jj.max()
            own = self._window_sum(group, "t", li, j0, j1, i0, i1)
            occ = self.occT[li][j0:j1 + 1, i0:i1 + 1] - own
            n += int((occ[jj - j0, ii - i0] > 0).sum())
        for (i, j) in getattr(c, "vias", []):
            own = self._window_sum(group, "v", None, j, j, i, i)
            if self.occV[j, i] - own[0, 0] > 0:
                n += 1
        return n

    @staticmethod
    def bbox(c, pad):
        ii = [p[1] for p in c.path]
        jj = [p[2] for p in c.path]
        return min(ii) - pad, max(ii) + pad, min(jj) - pad, max(jj) + pad

    @staticmethod
    def overlap(a, b):
        return not (a[1] < b[0] or b[1] < a[0] or a[3] < b[2] or b[3] < a[2])

    def partners(self, c):
        """Names of the connections whose footprints c's path or vias run into."""
        out = set()
        cells = {(li, i, j) for (li, i, j) in c.path}
        vias = set(getattr(c, "vias", []))
        for o in self.conns:
            if o is c or o.path is None or (c.group and o.group == c.group) or o is c.pair:
                continue
            for kind, li, j0, i0, m in o.fps:
                h, w = m.shape
                if kind == "t":
                    hit = any(l2 == li and j0 <= j < j0 + h and i0 <= i < i0 + w and m[j - j0, i - i0]
                              for (l2, i, j) in cells)
                else:
                    hit = any(j0 <= j < j0 + h and i0 <= i < i0 + w and m[j - j0, i - i0] for (i, j) in vias)
                if hit:
                    out.add(o.name)
                    break
        return out

    def friends(self, c):
        group = [m for m in self.groups.get(c.group, []) if m.path is not None] if c.group else [c]
        if c.pair is not None and c.pair.path is not None:
            group = group + [c.pair]
        return group

    def bump_history(self, c):
        group = self.friends(c)
        for (li, i, j) in c.path:
            own = self._window_sum(group, "t", li, j, j, i, i)[0, 0]
            if self.occT[li][j, i] - own > 0:
                self.histT[li][j, i] += self.hf
        for (i, j) in getattr(c, "vias", []):
            self.histV[j, i] += self.hf

    def run(self, max_iter=40, t0=None, pending=None):
        t0 = t0 or time.time()
        pending = list(self.conns) if pending is None else list(pending)
        full_set = None if len(pending) == len(self.conns) else list(pending)
        for it in range(max_iter):
            for c in pending:
                self.rip(c)
                path = self.route(c)
                if path is None and not c.full_height:
                    saved = c.margin, c.full_height
                    c.margin, c.full_height = max(c.margin * 4, 100), True
                    path = self.route(c)
                    if path is None:
                        c.margin, c.full_height = saved
                if path is None:
                    c.hard_fail = True
                    continue
                c.hard_fail = False
                self.place(c, path)
            bad = [c for c in self.conns if c.path is not None and self.conflicts(c)]
            for c in bad:
                self.bump_history(c)
            nfail = sum(1 for c in self.conns if c.path is None)
            self.log(f"  pass {it}: pf {self.pf:.2f} rerouted {len(pending)} conflicting {len(bad)} "
                     f"unroutable {nfail} {time.time() - t0:.0f}s")
            if not bad:
                break
            # neighbours of the contested connections move too, otherwise a clean
            # connection keeps a channel forever
            if self.full:
                pending = list(self.conns) if full_set is None else list(full_set)
            else:
                boxes = [self.bbox(c, 5) for c in bad]
                near = [c for c in self.conns if c.path is not None and c not in bad and
                        any(self.overlap(self.bbox(c, 0), b) for b in boxes)]
                pending = bad + near + [c for c in self.conns if c.path is None and not c.hard_fail]
            self.rng.shuffle(pending)
            self.pf = min(self.pf * self.pf_grow, self.pf_max)
        if os.environ.get("PF_DUMP"):
            np.save(os.environ["PF_DUMP"], np.stack(self.histT + [self.histV]))
        hard = [c.name for c in self.conns if c.path is None]
        if hard:
            self.log("  unroutable: " + ", ".join(hard))
        for c in [c for c in self.conns if c.path is not None and self.conflicts(c)][:25]:
            self.log(f"  conflict {c.name}: with {', '.join(sorted(self.partners(c)))}")
        # drop what still overlaps, worst first, until the rest is legal
        while True:
            bad = [(self.conflicts(c), c) for c in self.conns if c.path is not None]
            bad = [(n, c) for n, c in bad if n]
            if not bad:
                break
            bad.sort(key=lambda t: -t[0])
            self.rip(bad[0][1])
        return [c for c in self.conns if c.path is None]


def astar_cost(starts, targets, i0, j0, wx, wy, hard, cost, via_ok, vcost):
    nl = len(hard)
    N = wx * wy
    A = np.concatenate([a.ravel() for a in hard]).tolist()
    C = np.concatenate([c.ravel() for c in cost]).tolist()
    V = via_ok.ravel().tolist()
    VC = vcost.ravel().tolist()
    tgt = {li * N + (j - j0) * wx + (i - i0) for (li, i, j) in targets}
    src = {li * N + (j - j0) * wx + (i - i0) for (li, i, j) in starts}
    tgt -= src
    if not tgt:
        return None
    tj = [((k % N) // wx, (k % N) % wx) for k in tgt]
    ty0, ty1 = min(t[0] for t in tj), max(t[0] for t in tj)
    tx0, tx1 = min(t[1] for t in tj), max(t[1] for t in tj)

    def h(x, y):
        dx = tx0 - x if x < tx0 else (x - tx1 if x > tx1 else 0)
        dy = ty0 - y if y < ty0 else (y - ty1 if y > ty1 else 0)
        return max(dx, dy) + 0.4142 * min(dx, dy)

    INF = float("inf")
    gs = {}
    came = {}
    heap = []
    for s in src:
        gs[s] = 0.0
        r = s % N
        heapq.heappush(heap, (h(r % wx, r // wx), 0.0, s))
    dirs = [(1, 0, 1.0, 0), (-1, 0, 1.0, 0), (0, 1, 1.0, 1), (0, -1, 1.0, 1),
            (1, 1, 1.4142, 2), (1, -1, 1.4142, 2), (-1, 1, 1.4142, 2), (-1, -1, 1.4142, 2)]
    goal = None
    expanded = 0
    while heap:
        f, gc, node = heapq.heappop(heap)
        if gc > gs.get(node, INF):
            continue
        if node in tgt:
            goal = node
            break
        expanded += 1
        if expanded > 3_000_000:
            break
        li, r = divmod(node, N)
        y, x = divmod(r, wx)
        dc = R.DIRCOST[li]
        for ddx, ddy, base, kind in dirs:
            nx, ny = x + ddx, y + ddy
            if nx < 0 or ny < 0 or nx >= wx or ny >= wy:
                continue
            nn = li * N + ny * wx + nx
            if not A[nn]:
                continue
            if kind == 2 and not (A[li * N + y * wx + nx] and A[li * N + ny * wx + x]):
                continue
            ng = gc + base * dc[kind] + C[nn]
            if ng < gs.get(nn, INF):
                gs[nn] = ng
                came[nn] = node
                heapq.heappush(heap, (ng + h(nx, ny), ng, nn))
        if V[r]:
            vc = VC[r]
            for l2 in range(nl):
                if l2 == li:
                    continue
                nn = l2 * N + r
                if not A[nn]:
                    continue
                ng = gc + vc + C[nn]
                if ng < gs.get(nn, INF):
                    gs[nn] = ng
                    came[nn] = node
                    heapq.heappush(heap, (ng + h(x, y), ng, nn))
    if goal is None:
        return None
    path = []
    n = goal
    while True:
        li, r = divmod(n, N)
        y, x = divmod(r, wx)
        path.append((li, x + i0, y + j0))
        if n in src:
            break
        n = came[n]
    path.reverse()
    return path


def commit(router, c, neg):
    """Write c's path to the board: tracks split where the width changes."""
    path = c.path
    items = []
    if len(path) < 2:
        return

    def width(li, i, j):
        if not neg.is_wide(c, i, j):
            return R.TW
        return c.width_out[li] if isinstance(c.width_out, dict) else c.width_out

    seg_start = path[0]
    prev = path[0]
    prev_dir = None
    for cur in path[1:]:
        if cur[0] != prev[0]:
            if seg_start != prev:
                items.append(("t", seg_start, prev))
            items.append(("v", prev))
            seg_start, prev, prev_dir = cur, cur, None
            continue
        d = (cur[1] - prev[1], cur[2] - prev[2])
        if width(*cur) != width(*prev):
            # one narrow cell long transition, then a new run in the other width
            if seg_start != prev:
                items.append(("t", seg_start, prev))
            items.append(("t", prev, cur))
            seg_start, prev, prev_dir = cur, cur, None
            continue
        if prev_dir is not None and d != prev_dir:
            items.append(("t", seg_start, prev))
            seg_start = prev
        prev_dir = d
        prev = cur
    if seg_start != prev:
        items.append(("t", seg_start, prev))
    P = R.P
    ni = router.b.FindNet(c.net)
    for it in items:
        if it[0] == "t":
            (la, ia, ja), (lb, ib, jb) = it[1], it[2]
            # a segment takes the width of its narrower end, so it never violates the
            # spacing assumed for the narrow zone
            w = min(width(la, ia, ja), width(lb, ib, jb))
            t = P.PCB_TRACK(router.b)
            t.SetStart(P.VECTOR2I(P.FromMM(R.OX + R.c2mm(ia)), P.FromMM(R.OY + R.c2mm(ja))))
            t.SetEnd(P.VECTOR2I(P.FromMM(R.OX + R.c2mm(ib)), P.FromMM(R.OY + R.c2mm(jb))))
            t.SetLayer(R.LAYERS[la])
            t.SetWidth(P.FromMM(w))
            t.SetNet(ni)
        else:
            (_, i, j) = it[1]
            t = P.PCB_VIA(router.b)
            t.SetPosition(P.VECTOR2I(P.FromMM(R.OX + R.c2mm(i)), P.FromMM(R.OY + R.c2mm(j))))
            t.SetLayerPair(P.F_Cu, P.B_Cu)
            t.SetWidth(P.FromMM(2 * R.VIA_R))
            t.SetDrill(P.FromMM(0.2))
            t.SetNet(ni)
        router.b.Add(t)
        router.g.add_item(t)
        router.added.append(t)
