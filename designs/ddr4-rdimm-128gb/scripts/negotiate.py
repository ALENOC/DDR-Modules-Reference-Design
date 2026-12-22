"""Negotiated congestion (PathFinder) core for route.py.

All hops compete for the same copper at the same time. A hop may overlap the
footprint of a hop of another net, at a cost; after every iteration the cells
in conflict get history cost and the present sharing factor grows, until no
conflict is left or the iteration cap is reached.

Footprints encode the real spacing (cell units of the 0.05 mm grid, centre
distances; a conflict exists exactly when the exact copper check would reject):
  * track centre to track centre, same layer: below 0.20 mm
    (0.10 track plus 0.10 clearance);
  * track centre to via centre, any layer: below 0.325 mm
    (half track, 0.075 drill radius, 0.20 hole clearance);
  * via centre to via centre: below 0.425 mm
    (0.15 pad radius, 0.075 drill radius, 0.20 hole clearance).
Static copper (pads, fan-out, earlier passes) stays a hard obstacle through
the router masks. The A* itself is the C helper astar_neg.c, compiled with gcc
on first use."""

import ctypes
import math
import os
import subprocess
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, "astar_neg.c")
_LIB = os.path.join(_HERE, "__pycache__", "astar_neg.so")
_lib = None


def _load():
    global _lib
    if _lib is not None:
        return _lib
    if not os.path.exists(_LIB) or os.path.getmtime(_LIB) < os.path.getmtime(_SRC):
        os.makedirs(os.path.dirname(_LIB), exist_ok=True)
        subprocess.run(["gcc", "-O2", "-shared", "-fPIC", "-o", _LIB, _SRC], check=True)
    lib = ctypes.CDLL(_LIB)
    P = ctypes.c_void_p
    lib.astar.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, P, P, P, P, P, P, P,
                          P, ctypes.c_int, P, ctypes.c_int, P, ctypes.c_int, ctypes.c_long,
                          P, ctypes.c_float]
    lib.astar.restype = ctypes.c_int
    _lib = lib
    return lib


def _kernel(d2max):
    r = int(math.floor(math.sqrt(d2max)))
    out = [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1)
           if dx * dx + dy * dy <= d2max]
    return np.array(out, dtype=np.int64)


K_TT = _kernel(15)      # track to track: centre distance < 4 cells
# The clock pairs route at TW_CLK (0.127, half 0.0635) while everything else is
# TW (0.10, half 0.05). A clock track needs 0.0635 + 0.0635 + CLR 0.10 = 0.227 mm
# of centre distance from another clock track (clock-vs-clock), and 0.0635 +
# 0.05 + CLR 0.10 = 0.2135 mm from a foreign 0.10 track. The width-blind K_TT
# enforces only 0.20 mm. kernel(18) freed sqrt(20) = 4.47 cells (0.2236), still
# 0.0034 short of the 0.227 clock-vs-clock rule -- the Option-1 dry-run landed
# five clock-vs-clock rejects at -0.0034 (conf=0). kernel(21) marks up to
# sqrt(21) = 4.58 cells and frees sqrt(25) = 5 cells (0.25 mm), clearing 0.227
# with margin; applied only to the 8 DDR_CLK nets so signal-vs-signal K_TT (and
# the CA/QB fan-out lanes) are untouched and the plateau does not return.
K_TT_CLK = _kernel(21)  # clock track to track: centre distance < 5 cells (0.25 mm)
K_TV = _kernel(42)      # track to via: < 6.5 cells
# The clock pairs route at TW_CLK (0.127, half 0.0635), so a clock track needs
# 0.0635 + via-barrel 0.275 = 0.3385 mm from a foreign via -- more than the
# 0.3354 mm the width-blind K_TV (kernel 42, max sqrt(42)=6.48 cells=0.324,
# min unmarked sqrt(49)=7 cells=0.35) leaves for a 0.10 net. Run 2 landed many
# clock hops 0.0031 short of a negotiated via and the exact check rejected them.
# _kernel(45) marks up to sqrt(45)=6.71 cells (0.3354) and frees sqrt(49)=7
# cells (0.35), so clock copper pushes foreign copper out to >= 0.35 mm and the
# negotiated clock geometry clears the 0.3385 exact check. Applied only to the
# DDR_CLK nets (exactly like K_TT_CLK); all other 0.10 mm nets keep K_TV so the
# via footprint is not over-widened for them.
K_TV_CLK = _kernel(45)  # clock track to via: < 7 cells (min unmarked 0.35 mm)
K_VV = _kernel(72)      # via to via: < 8.5 cells
K_BR = _kernel(4)       # broadside: another net within 0.1 mm on the adjacent layer
K_CP = _kernel(36)      # same layer coupling: centre distance up to 0.3 mm
PARTNER_L = {3: 4, 4: 3}   # In6/In7, the only signal layers without a plane between them


class Route:
    __slots__ = ("hop", "net", "path", "tr", "vt", "vv", "tracks", "vias", "ov", "cp")


class Neg:
    def __init__(self, R, router):
        self.R = R
        self.router = router
        self.NL = len(R.LAYERS)
        NY, NX = R.NY, R.NX
        self.TR = np.zeros((self.NL, NY, NX), np.int16)
        self.VT = np.zeros((NY, NX), np.int16)
        self.VV = np.zeros((NY, NX), np.int16)
        self.hist = np.zeros((self.NL, NY, NX), np.float32)
        self.histv = np.zeros((NY, NX), np.float32)
        # SI state: broadside and same layer coupling footprints, static void cost
        self.OV = np.zeros((self.NL, NY, NX), np.int16)
        self.CP = np.zeros((self.NL, NY, NX), np.int16)
        self.void = np.zeros((self.NL, NY, NX), np.float32)
        if getattr(R, "VOID_MASKS", None) is not None:
            for l in range(self.NL):
                self.void[l] = R.W_VOID * (R.VOID_MASKS[l] & ~router.field)
        self.pcost = np.zeros((self.NL, self.NL), np.float32)
        gnd, vdd, vpp = (0, 1, 2, 4, 5, 6), (3,), (7,)
        for a in range(self.NL):
            for b in range(self.NL):
                if a == b:
                    continue
                ca = 0 if a in gnd else (1 if a in vdd else 2)
                cb = 0 if b in gnd else (1 if b in vdd else 2)
                v = 0.0
                if {ca, cb} == {0, 1}:
                    v += R.VIA_GND_VDD
                if ca == 2 or cb == 2:
                    v += R.VIA_TO_VPP
                self.pcost[a, b] = v
        self.pcost = np.ascontiguousarray(self.pcost.reshape(-1))
        # bit 0: In9/B changes allowed; bit 1: within reach of a GND via (no
        # penalty on a change between the two GND referenced layer groups)
        self.via9 = np.ascontiguousarray(router.via9.astype(np.uint8) |
                                         (router.gg_ok.astype(np.uint8) << 1))
        self.routes = {}
        self.by_net = {}
        self.dircost = np.array(R.DIRCOST, np.float32).reshape(-1)
        self.band_y = R.mm2c(R.OY + R.VIA_BAND_Y)
        self._disks = {}

    # ------------------------------------------------------------ footprints
    def _foot(self, ys, xs, K):
        R = self.R
        yy = (ys[:, None] + K[None, :, 0]).ravel()
        xx = (xs[:, None] + K[None, :, 1]).ravel()
        m = (yy >= 0) & (yy < R.NY) & (xx >= 0) & (xx < R.NX)
        return np.unique(yy[m] * R.NX + xx[m])

    def _make(self, hop, net, path):
        r = Route()
        r.hop, r.net, r.path = hop, net, path
        by_layer = {}
        vias = []
        for k, (l, y, x) in enumerate(path):
            by_layer.setdefault(l, []).append((y, x))
            if k and path[k - 1][0] != l:
                vias.append((y, x))
        r.tracks = {l: np.array(sorted(set(v)), dtype=np.int64) for l, v in by_layer.items()}
        r.vias = np.array(sorted(set(vias)), dtype=np.int64).reshape(-1, 2)
        allc = np.unique(np.concatenate([v for v in r.tracks.values()]), axis=0)
        # track footprint on its own layer, via footprint on every layer
        # clock copper needs the wider via kernel (K_TV_CLK) so foreign copper
        # is negotiated clear of the 0.3385 mm clock-to-via rule; other nets
        # keep K_TV so their via footprint is not over-widened.
        ktv = K_TV_CLK if net in self.R.CLOCK_NETS else K_TV
        if len(r.vias):
            vf = self._foot(r.vias[:, 0], r.vias[:, 1], ktv)
        else:
            vf = None
        r.tr = {}
        # width-aware track footprint: clock copper (TW_CLK) needs the wider
        # kernel so foreign tracks are negotiated clear of the 0.2135 mm rule
        ktt = K_TT_CLK if net in self.R.CLOCK_NETS else K_TT
        for l in range(self.NL):
            parts = []
            if l in r.tracks:
                t = r.tracks[l]
                parts.append(self._foot(t[:, 0], t[:, 1], ktt))
            if vf is not None:
                parts.append(vf)
            if parts:
                r.tr[l] = np.unique(np.concatenate(parts)) if len(parts) > 1 else parts[0]
        r.ov, r.cp = {}, {}
        for l, t in r.tracks.items():
            if l in PARTNER_L:
                r.ov[l] = self._foot(t[:, 0], t[:, 1], K_BR)
            r.cp[l] = self._foot(t[:, 0], t[:, 1], K_CP)
        r.vt = self._foot(allc[:, 0], allc[:, 1], ktv)
        r.vv = self._foot(r.vias[:, 0], r.vias[:, 1], K_VV) if len(r.vias) else None
        return r

    def _apply_si(self, r, s):
        for l, idx in r.ov.items():
            self.OV[l].reshape(-1)[idx] += s
        for l, idx in r.cp.items():
            self.CP[l].reshape(-1)[idx] += s

    def _apply(self, r, s):
        self._apply_si(r, s)
        for l, idx in r.tr.items():
            self.TR[l].reshape(-1)[idx] += s
        self.VT.reshape(-1)[r.vt] += s
        if r.vv is not None:
            self.VV.reshape(-1)[r.vv] += s

    def add(self, hop, net, path):
        r = self._make(hop, net, path)
        self._apply(r, 1)
        self.routes[hop] = r
        self.by_net.setdefault(net, []).append(r)

    def remove(self, hop):
        r = self.routes.pop(hop, None)
        if r is None:
            return
        self._apply(r, -1)
        self.by_net[r.net].remove(r)

    # --------------------------------------------------------------- routing
    def _disk_mask(self, rcells):
        m = self._disks.get(rcells)
        if m is None:
            n = 2 * rcells + 1
            yy, xx = np.mgrid[-rcells:rcells + 1, -rcells:rcells + 1]
            m = (yy * yy + xx * xx) <= rcells * rcells
            self._disks[rcells] = m
        return m

    def route_hop(self, hop, seg, pf, pad_x, pad_y, layers=None, max_expand=4_000_000,
                  soft_cap=None, soft_cost=None, pair_path=None, pair_hop=None, si=True, pref=None,
                  pair_hard=False):
        """Cheapest path of one hop under the current costs, or None when no
        path exists even with overlap allowed. Returns [(layer, y, x), ...]."""
        R = self.R
        router = self.router
        net, a, c, sa, sc, ra, rc = seg
        code = router.netcode(net)
        board = router.board
        ax, ay = R.mm2c(a[0]), R.mm2c(a[1])
        bx, by = R.mm2c(c[0]), R.mm2c(c[1])
        x0 = max(0, min(ax, bx) - int(pad_x / R.GRID))
        x1 = min(R.NX - 1, max(ax, bx) + int(pad_x / R.GRID))
        y0 = max(0, min(ay, by) - int(pad_y / R.GRID))
        y1 = min(R.NY - 1, max(ay, by) + int(pad_y / R.GRID))
        h, w = y1 - y0 + 1, x1 - x0 + 1
        NL = self.NL
        sl = (slice(y0, y1 + 1), slice(x0, x1 + 1))
        # clock pairs route at TW_CLK (0.127) and need the 0.3385 mm barrel
        # keep-out (blocked_clk); every other net routes at TW (0.10) with the
        # 0.325 mm value (blocked). Same per-net split as K_TT_CLK / K_TV_CLK, so
        # a negotiated clock hop cannot land 0.0135 mm short of a signal barrel.
        blk = router.blocked_clk if net in self.R.CLOCK_NETS else router.blocked
        # static obstacles: board copper and the router's committed foreign copper
        hard = np.empty((NL, h, w), np.uint8)
        noc_all = np.empty((NL, h, w), np.int16)
        for l in range(NL):
            noc = board.net_of[l][sl]
            noc_all[l] = noc
            blocked = blk[l][sl] | (router.own[l][sl] & (noc != code))
            hard[l] = ~blocked
        # clearance halo for pad endpoints only (explicit release radius)
        for (ex, ey, rr, hl) in ((ax, ay, ra if ra is not None else 0.45,
                                  R.RELEASE_HALO if ra is not None else 0),
                                 (bx, by, rc if rc is not None else 0.45,
                                  R.RELEASE_HALO if rc is not None else 0)):
            rcl = int(math.ceil(rr / R.GRID))
            for l in range(NL):
                hard[l] |= R.release_mask(noc_all[l], code, ey - y0, ex - x0,
                                          rcl, hl).astype(np.uint8)
        if layers is not None:
            for l in range(NL):
                if l not in layers and l != sa and l != sc:
                    hard[l] = 0
            # the endpoints themselves stay reachable on the allowed layers
        # congestion: own-net footprints do not count against the hop
        own = [r for r in self.by_net.get(net, ()) if r.hop != hop]
        for r in own:
            self._apply(r, -1)
        pr = self.routes.get(pair_hop) if pair_hop is not None else None
        if pr is not None:
            self._apply_si(pr, -1)          # the P track of a clock pair may be coupled
        try:
            occ = self.TR[:, y0:y1 + 1, x0:x1 + 1].astype(np.float32)
            hist = self.hist[:, y0:y1 + 1, x0:x1 + 1]
            vocc = (self.VT[sl].astype(np.float32) + self.VV[sl].astype(np.float32))
            histv = self.histv[sl]
            sic = np.zeros((NL, h, w), np.float32)
            if si:
                sic += self.void[:, y0:y1 + 1, x0:x1 + 1]
                fld = ~router.field[sl]
                for l in range(NL):
                    lp = PARTNER_L.get(l)
                    if lp is not None:
                        sic[l] += R.W_BROAD * (self.OV[lp][sl] > 0)
                    sic[l] += R.W_CP * ((self.CP[l][sl] > 0) & fld)
            if pref is not None:
                for l in range(NL):
                    if l not in pref:
                        sic[l] += R.PREF_COST
            if soft_cap is not None:
                yy, xx = np.mgrid[y0:y1 + 1, x0:x1 + 1]
                far = (np.hypot(xx - ax, yy - ay) + np.hypot(xx - bx, yy - by)) * R.GRID > soft_cap
                sic += ((R.DETOUR_COST if soft_cost is None else soft_cost) * far)[None].astype(np.float32)
        finally:
            if pr is not None:
                self._apply_si(pr, 1)
            for r in own:
                self._apply(r, 1)
        cost = hist + (1.0 + hist) * pf * occ + sic
        if own and R.W_OWN > 0:
            # another hop of the same net close by: no out-and-back pair of
            # tracks side by side in one corridor (copper folded onto its net)
            om = np.zeros((NL, h, w), bool)
            for r in own:
                for l, idx in r.cp.items():
                    yy, xx = idx // R.NX - y0, idx % R.NX - x0
                    ok = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
                    om[l, yy[ok], xx[ok]] = True
            jr = int(math.ceil(R.OWN_JOIN / R.GRID))
            yy, xx = np.mgrid[0:h, 0:w]
            for (ex, ey) in ((ax - x0, ay - y0), (bx - x0, by - y0)):
                om[:, (yy - ey) ** 2 + (xx - ex) ** 2 <= jr * jr] = False
            cost += R.W_OWN * om
        if pair_path is not None:
            cor = np.zeros((NL, h, w), bool)
            # clock pairs Y0..Y3 travel coupled: tight corridor + strong pull;
            # DQS keeps the old reach/penalty so its convergence does not change
            clk = seg[0] in R.CLOCK_NETS
            rr = int((R.PAIR_REACH_CLK if clk else R.PAIR_REACH) / R.GRID)
            kk = _kernel(rr * rr)
            for l, pyx in pair_path.items():
                ys = pyx[:, 0] - y0
                xs = pyx[:, 1] - x0
                yy = (ys[:, None] + kk[None, :, 0]).ravel()
                xx = (xs[:, None] + kk[None, :, 1]).ravel()
                ok = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
                cor[l, yy[ok], xx[ok]] = True
            cost += (R.PAIR_PEN_CLK if clk else R.PAIR_PEN) * (~cor)
            if pair_hard:
                # hard corridor: keep only the corridor cells plus a join disc
                # around each N endpoint, so the first attempt stays next to P
                jrc = int(math.ceil(R.PAIR_JOIN / R.GRID))
                join = np.zeros((NL, h, w), bool)
                for (ey, ex) in ((ay - y0, ax - x0), (by - y0, bx - x0)):
                    yy, xx = np.mgrid[-jrc:jrc + 1, -jrc:jrc + 1]
                    m = (yy * yy + xx * xx) <= jrc * jrc
                    ys = ey + yy.ravel()
                    xs = ex + xx.ravel()
                    ok = m.ravel() & (ys >= 0) & (ys < h) & (xs >= 0) & (xs < w)
                    for l in range(NL):
                        join[l, ys[ok], xs[ok]] = True
                hard &= (cor | join).astype(np.uint8)
        cost[0] += R.NEG_OUTER
        cost[NL - 1] += R.NEG_OUTER
        cost = np.ascontiguousarray(cost, dtype=np.float32)
        via_ok = ~(router.via_any[sl] | router.own_any[sl])
        rows = np.arange(y0, y1 + 1)
        via_ok &= (rows < self.band_y)[:, None]
        # vias of other hops of the same net: their holes still need spacing
        for r in own:
            for (vy, vx) in r.vias:
                yy0, xx0 = vy - y0, vx - x0
                for dy, dx in K_VV:
                    yy, xx = yy0 + dy, xx0 + dx
                    if 0 <= yy < h and 0 <= xx < w:
                        via_ok[yy, xx] = False
        via_ok = np.ascontiguousarray(via_ok, dtype=np.uint8)
        vcost = np.ascontiguousarray(R.VIA_COST * (1.0 + histv) * (1.0 + pf * vocc),
                                     dtype=np.float32)
        N = h * w
        src, tgt, src_g = [], [], []
        ban_a = router.gg_attach.get((ay, ax), ())
        ban_b = router.gg_attach.get((by, bx), ())
        for l in range(NL):
            if (sa is None or l == sa) and hard[l, ay - y0, ax - x0]:
                src.append(l * N + (ay - y0) * w + (ax - x0))
                src_g.append(R.GG_PEN if l in ban_a else 0.0)
            if (sc is None or l == sc) and hard[l, by - y0, bx - x0]:
                tgt.append(l * N + (by - y0) * w + (bx - x0))
                if l in ban_b:
                    # arriving on this layer makes a GND to GND change at the
                    # fixed fan-out copper of the via
                    cost[l, by - y0, bx - x0] += R.GG_PEN
        if not src or not tgt:
            return None
        src = np.array(src, np.int32)
        tgt = np.array(tgt, np.int32)
        src_g = np.ascontiguousarray(src_g, dtype=np.float32)
        v9 = np.ascontiguousarray(self.via9[sl])
        out = np.zeros(400_000, np.int32)
        lib = _load()
        n = lib.astar(NL, w, h, hard.ctypes.data, cost.ctypes.data, via_ok.ctypes.data,
                      vcost.ctypes.data, self.dircost.ctypes.data,
                      v9.ctypes.data, self.pcost.ctypes.data,
                      src.ctypes.data,
                      len(src), tgt.ctypes.data, len(tgt), out.ctypes.data, len(out),
                      max_expand, src_g.ctypes.data, ctypes.c_float(R.GG_PEN))
        if n <= 0:
            return None
        path = []
        for node in out[:n][::-1]:
            l, rem = divmod(int(node), N)
            y, x = divmod(rem, w)
            path.append((l, y + y0, x + x0))
        return path

    # ------------------------------------------------------------- conflicts
    def conflicts(self):
        """({hop: bad cell count}, {layer: set of flat bad cells}, via_bad set)
        where a cell is bad when a footprint of another net covers it."""
        NX = self.R.NX
        per_hop = {}
        bad_cells = {}
        bad_vias = set()
        for net, rlist in self.by_net.items():
            for r in rlist:
                self._apply(r, -1)
            for r in rlist:
                n = 0
                for l, t in r.tracks.items():
                    flat = t[:, 0] * NX + t[:, 1]
                    m = self.TR[l].reshape(-1)[flat] > 0
                    if m.any():
                        n += int(m.sum())
                        bad_cells.setdefault(l, set()).update(flat[m].tolist())
                if len(r.vias):
                    flat = r.vias[:, 0] * NX + r.vias[:, 1]
                    m = (self.VT.reshape(-1)[flat] > 0) | (self.VV.reshape(-1)[flat] > 0)
                    if m.any():
                        n += int(m.sum())
                        bad_vias.update(flat[m].tolist())
                if n:
                    per_hop[r.hop] = n
            for r in rlist:
                self._apply(r, 1)
        return per_hop, bad_cells, bad_vias

    def add_history(self, bad_cells, bad_vias, inc):
        NX = self.R.NX
        for l, cells in bad_cells.items():
            idx = np.fromiter(cells, dtype=np.int64, count=len(cells))
            self.hist[l].reshape(-1)[idx] += inc
        if bad_vias:
            idx = np.fromiter(bad_vias, dtype=np.int64, count=len(bad_vias))
            self.histv.reshape(-1)[idx] += inc
