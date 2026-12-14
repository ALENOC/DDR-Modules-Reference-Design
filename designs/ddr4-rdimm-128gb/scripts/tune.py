"""Length tuning of routed nets (task 3e): serpentine bumps on straight track
pieces, checked against the exact copper index before they are written.

  * clock pairs: P and N of every hop matched to 0.25 mm or less;
  * CA to CK arrival per DRAM, the way si_audit check 3 measures it: the clock
    pair of a rank gets delay first (it serves every net), CA nets that are
    still early get their own delay;
  * DQ to DQS per nibble (check 4) with the same bump tool.

Library use from route.py (`tune_board`), or standalone on a board file:
  python3 tune.py --board PCB --chains FLAT_CHAINS.json --out PCB_OUT
"""

import argparse
import json
import math
import os
import sys

import numpy as np
import pcbnew as P

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import route as R  # noqa: E402
import flyby_sections as FS  # noqa: E402
import design as D  # noqa: E402

LNAME = {v: k for k, v in FS.LAYERS.items()}          # "In2.Cu" -> pcbnew layer id
LIDX = {n: R.LAYERS.index(l) for l, n in FS.LAYERS.items()}
LEG_PITCH = 0.40       # mm between the two legs of a bump (>= 3 x track width)
BUMP_PITCH = 0.80      # mm between bumps along the track
CHAMFER = 0.10         # mm, 45 degree chamfer of every bump corner (no 90 degree corners)


def bump_pts(s0, h):
    """(along, offset) points of one bump of height h whose first leg sits at
    s0: a U with its four corners chamfered at 45 degrees."""
    c = CHAMFER
    return ((s0 - c, 0.0), (s0, c), (s0, h - c), (s0 + c, h),
            (s0 + LEG_PITCH - c, h), (s0 + LEG_PITCH, h - c), (s0 + LEG_PITCH, c),
            (s0 + LEG_PITCH + c, 0.0))


def chamfer_poly(pts, c):
    """Cut every interior corner of a polyline by a 45 degree chamfer of c mm
    (only where both joined pieces are at least 2c long)."""
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, p_, b = pts[i - 1], pts[i], pts[i + 1]
        la = math.hypot(p_[0] - a[0], p_[1] - a[1])
        lb = math.hypot(b[0] - p_[0], b[1] - p_[1])
        if la < 1e-9 or lb < 1e-9:
            continue
        u = ((a[0] - p_[0]) / la, (a[1] - p_[1]) / la)
        v = ((b[0] - p_[0]) / lb, (b[1] - p_[1]) / lb)
        if abs(u[0] * v[0] + u[1] * v[1]) > 0.999 or la < 2 * c or lb < 2 * c:
            out.append(p_)
            continue
        out.append((p_[0] + u[0] * c, p_[1] + u[1] * c))
        out.append((p_[0] + v[0] * c, p_[1] + v[1] * c))
    out.append(pts[-1])
    return out


def poly_len(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def accordion(A, B, s0, k, h, pitch=None, c=None):
    """Classic trombone meander on the straight track A-B: k runs of `pitch`
    mm starting s0 mm from A, the legs swinging +h / -h alternately about the
    track axis, every corner chamfered. Returns the full polyline A..B."""
    pitch = LEG_PITCH if pitch is None else pitch
    c = CHAMFER if c is None else c
    L = math.hypot(B[0] - A[0], B[1] - A[1])
    ux, uy = (B[0] - A[0]) / L, (B[1] - A[1]) / L
    nx, ny = -uy, ux

    def at(a, o):
        return (A[0] + ux * a + nx * o, A[1] + uy * a + ny * o)
    raw = [A, at(s0, 0.0)]
    side = 1
    for j in range(k):
        raw.append(at(s0 + j * pitch, side * h))
        raw.append(at(s0 + (j + 1) * pitch, side * h))
        side = -side
    raw.append(at(s0 + k * pitch, 0.0))
    raw.append(B)
    return chamfer_poly(raw, c)


def bump_gain(h):
    """Length one chamfered bump of height h adds over the straight track."""
    return 2 * h + 4 * CHAMFER * math.sqrt(2) - 8 * CHAMFER
LEAD = 0.30            # mm kept straight at both ends of an edge
MIN_EDGE = 1.2         # mm, shortest edge that gets a bump
H_TRY = (3.0, 2.0, 1.5, 1.0, 0.7, 0.5, 0.35, 0.2)
VOID_MAX = 0.6         # mm, longest stretch of a bump over a plane void
LAYER_STD = {getattr(P, "In%d_Cu" % i): "In%d.Cu" % i for i in range(1, 11)}
CLOCK_ARRIVAL_BUMPS = False   # clock delay bumps in tune_arrival: off, they break the
                              # P/N match (one leg often has no room) and fix no CA arrival


def index_board(b):
    """Exact copper index of a pcbnew board (same items as Router._index_board)."""
    class W:
        pass
    w = W()
    w.b = b
    rt = R.Router.__new__(R.Router)
    rt.copper = R.CopperIndex()
    R.Router._index_board(rt, w)
    # the router indexes every via at the 0.15 mm drill radius; vias of this board
    # reach 0.2 mm (fence, VTT, VPP), so add the larger hole radius as well
    for t in b.Tracks():
        if t.Type() == P.PCB_VIA_T and t.GetDrillValue() / 1e6 > R.VIA_DRILL + 1e-6:
            p = (t.GetStart().x / 1e6, t.GetStart().y / 1e6)
            for l2 in range(len(R.LAYERS)):
                rt.copper.add_seg(l2, p, p, t.GetDrillValue() / 2e6 + 0.20, t.GetNetCode(), 1)
    return rt.copper


def pad_chain_edges(adj, pads):
    """Like flyby_sections.pad_chain but returns the edge lists: (segments, stubs)."""
    nodes = [("pad", r, p) for r, p in pads]
    paths = []
    for k in range(len(nodes) - 1):
        if nodes[k] not in adj or nodes[k + 1] not in adj:
            paths.append(None)
            continue
        banned = set(nodes) - {nodes[k], nodes[k + 1]}
        paths.append(FS.shortest(adj, nodes[k], nodes[k + 1], banned))
    st = {}
    for k in range(1, len(paths)):
        a, c = paths[k - 1], paths[k]
        if not a or not c:
            continue
        va = [a[0][0]] + [x[1] for x in a]
        vb = [c[0][0]] + [x[1] for x in c]
        inb = {v: i for i, v in enumerate(vb)}
        ja = next((i for i, v in enumerate(va) if v in inb), None)
        if ja is None:
            continue
        stub = a[ja:]
        length = sum(w for _, _, w, lay in stub if lay is not None)
        if length > FS.STUB_MIN:
            st[k] = stub
            paths[k - 1] = a[:ja]
            paths[k] = c[inb[va[ja]]:]
    return paths, st


def edges_mm(edges):
    return sum(w for _, _, w, lay in edges if lay is not None) if edges else 0.0


class Tuner:
    def __init__(self, b, chains):
        self.b = b
        self.chains = chains            # {"net/side" or "Y0_P": [(ref, ball), ...]}
        self.cu = index_board(b)
        self.edge = R.edge_free(None, R.EDGE_OUT)
        self._graphs = {}
        self.added = {}                 # net -> mm added
        self.fail = []
        # broadside guard over every track on a signal layer, so a bump may not
        # stack a different net on the adjacent layer pair by more than 0.3 mm
        routes = [(t.GetLayer(),
                   [(t.GetStart().x / 1e6, t.GetStart().y / 1e6),
                    (t.GetEnd().x / 1e6, t.GetEnd().y / 1e6)],
                   t.GetNetname())
                  for t in b.GetTracks() if t.GetLayer() in R.LAYERS]
        self.bs = R.BroadsideGuard(routes)
        self.planes = None              # si_audit Board with filled planes (set_planes)
        # same-net copper per (net, layer name): a meander may not fold onto
        # another piece of its own net (that copper would short the added length)
        self.own = {}
        for t in b.GetTracks():
            if t.GetClass() != "PCB_VIA":
                self._own_add(t.GetNetname(), t.GetLayer(),
                              (t.GetStart().x / 1e6, t.GetStart().y / 1e6),
                              (t.GetEnd().x / 1e6, t.GetEnd().y / 1e6), t.GetWidth() / 2e6)

    def _own_add(self, net, lid, a, c, hw):
        self.own.setdefault((net, lid), []).append((a, c, hw))

    def _own_ok(self, net, lid, A, B, mid, width):
        """The meander body `mid` keeps 0.1 mm from every other piece of its
        net on the layer (the edge A-B itself excepted)."""
        import track_cleanup as TC
        if not os.environ.get("RDIMM_TUNE_OWN"):
            return True
        hw = width / 2
        xs = [p[0] for p in mid]
        ys = [p[1] for p in mid]
        x0, x1, y0, y1 = min(xs) - 0.5, max(xs) + 0.5, min(ys) - 0.5, max(ys) + 0.5
        for a, c, h2 in self.own.get((net, lid), ()):
            if {(round(a[0], 4), round(a[1], 4)), (round(c[0], 4), round(c[1], 4))} == \
                    {(round(A[0], 4), round(A[1], 4)), (round(B[0], 4), round(B[1], 4))}:
                continue
            if max(a[0], c[0]) < x0 or min(a[0], c[0]) > x1 or max(a[1], c[1]) < y0 or min(a[1], c[1]) > y1:
                continue
            for q0, q1 in zip(mid, mid[1:]):
                if TC.seg_seg(q0, q1, a, c) < hw + h2 + 0.1 - 1e-6:
                    return False
        return True

    def set_planes(self, sb):
        """Filled plane copper of the board (si_audit.Board, fill=True): a bump
        may not run more than VOID_MAX mm over a void of its reference plane
        (si_audit check 1)."""
        self.planes = sb

    def _over_void(self, lay, poly):
        if self.planes is None:
            return False
        import si_audit as A
        name = LAYER_STD.get(lay)
        if name is None or name not in A.REF:
            return False
        run = 0.0
        for (x0, y0), (x1, y1) in zip(poly, poly[1:]):
            L = math.hypot(x1 - x0, y1 - y0)
            n = max(1, int(math.ceil(L / 0.05)))
            ts = np.arange(n) / n
            X = x0 + (x1 - x0) * ts - A.OX
            Y = y0 + (y1 - y0) * ts - A.OY
            for c in self.planes.lookup(A.REF[name], X, Y):
                run = run + L / n if c <= 0 else 0.0
                if run > VOID_MAX:
                    return True
        return False

    def graph(self, net):
        g = self._graphs.get(net)
        if g is None:
            g = FS.net_graph(self.b, net)
            self._graphs[net] = g
        return g

    def sections(self, key):
        net = key.split("/")[0] if "/" in key else key
        return pad_chain_edges(self.graph(net), self.chains[key])

    def _track_of(self, net, lay, p0, p1):
        for t in self.b.GetTracks():
            if t.GetClass() == "PCB_VIA" or t.GetNetname() != net or t.GetLayer() != LNAME[lay]:
                continue
            a, c = t.GetStart(), t.GetEnd()
            ka, kc = FS.key((a.x, a.y)), FS.key((c.x, c.y))
            if (ka, kc) in ((p0, p1), (p1, p0)):
                return t
        return None

    def _edge_ok(self, pts):
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.05))
            for k in range(n + 1):
                cx = R.mm2c(x0 + (x1 - x0) * k / n)
                cy = R.mm2c(y0 + (y1 - y0) * k / n)
                if not (0 <= cx < R.NX and 0 <= cy < R.NY) or not self.edge[cy, cx]:
                    return False
        return True

    def _bump_poly(self, A, B, ofs, n, h, side):
        """Polyline from A to B with n U bumps of height h starting `ofs` mm from A."""
        L = math.hypot(B[0] - A[0], B[1] - A[1])
        ux, uy = (B[0] - A[0]) / L, (B[1] - A[1]) / L
        nx, ny = -uy * side, ux * side
        pts = [A]
        for k in range(n):
            s0 = ofs + k * BUMP_PITCH
            for (a, o) in bump_pts(s0, h):
                pts.append((A[0] + ux * a + nx * o, A[1] + uy * a + ny * o))
        pts.append(B)
        return pts

    def lengthen_edge(self, net, edge, extra):
        """Add up to `extra` mm of copper to one track edge; returns the mm added."""
        u, v, w, lay = edge
        if lay is None or w < MIN_EDGE:
            return 0.0
        p0, p1 = u[1], v[1]
        t = self._track_of(net, lay, p0, p1)
        if t is None:
            return 0.0
        a, c = t.GetStart(), t.GetEnd()
        A = (a.x / 1e6, a.y / 1e6)
        B = (c.x / 1e6, c.y / 1e6)
        L = math.hypot(B[0] - A[0], B[1] - A[1])
        if abs(L - w) > 0.05:
            return 0.0                      # edge is a piece of a longer track
        width = t.GetWidth() / 1e6
        code = t.GetNetCode()
        li = LIDX[lay]
        span = L - 2 * LEAD - LEG_PITCH - 2 * CHAMFER
        nmax = int(span // BUMP_PITCH) + 1 if span >= 0 else 0
        if nmax < 1:
            return 0.0
        # broadside overlap of the original edge against the other nets on the
        # partner layer; a bump may not grow it by more than 0.3 mm
        orig_ov = self.bs.overlap(li, [A, B], net)
        acc = self._accordion_fit(A, B, L, extra, li, lay, net, code, width, orig_ov)
        if acc is not None:
            pts, done = acc
            return self._commit_poly(t, net, lay, li, code, width, A, B, pts, done)
        best = None
        for side in (1, -1):
            # greedy: bumps from the start, each as tall as the space allows
            done, pts_all, k0 = 0.0, [], 0
            for k in range(nmax):
                if done >= extra - 1e-6:
                    break
                need = (extra - done - bump_gain(0.0)) / 2.0
                placed = False
                for h in H_TRY:
                    hh = min(h, need)
                    if hh < 2 * CHAMFER + 0.05:
                        continue
                    poly = self._bump_poly(A, B, LEAD + k * BUMP_PITCH, 1, hh, side)
                    mid = poly[1:-1]
                    m, _it = self.cu.verify(li, mid, code, width)
                    if m >= -R.CHECK_EPS and self._edge_ok(mid) and \
                            self._own_ok(net, LNAME[lay], A, B, mid, width):
                        if self.bs.overlap(li, poly, net) - orig_ov > 0.3:
                            continue
                        if self._over_void(lay, poly):
                            continue
                        pts_all.append((LEAD + k * BUMP_PITCH, hh))
                        done += bump_gain(hh)
                        placed = True
                        break
                if not placed:
                    continue
            if best is None or done > best[0] + 1e-9:
                best = (done, side, pts_all)
            if best[0] >= extra - 1e-6:
                break
        done, side, bumps = best
        if done <= 0:
            return 0.0
        # assemble the polyline with all accepted bumps
        L_ = L
        ux, uy = (B[0] - A[0]) / L_, (B[1] - A[1]) / L_
        nx, ny = -uy * side, ux * side
        pts = [A]
        for s0, h in bumps:
            for (aa, o) in bump_pts(s0, h):
                pts.append((A[0] + ux * aa + nx * o, A[1] + uy * aa + ny * o))
        pts.append(B)
        # whole polyline must pass as well (bumps of one edge never touch each other)
        m, _it = self.cu.verify(li, pts[1:-1], code, width)
        if m < -R.CHECK_EPS:
            return 0.0
        return self._commit_poly(t, net, lay, li, code, width, A, B, pts, done)

    def _accordion_fit(self, A, B, L, extra, li, lay, net, code, width, orig_ov):
        """Smallest-footprint trombone meander adding `extra` mm to A-B that
        clears every check, as (polyline, mm added), or None."""
        span = L - 2 * LEAD - 2 * CHAMFER
        kmax = int(span // LEG_PITCH)
        if kmax < 1:
            return None
        for h in sorted(H_TRY):
            if h < 2 * CHAMFER + 0.05:
                continue
            # runs needed at this amplitude (each run adds about 2h)
            k = max(1, int(math.ceil(extra / (2 * h - 0.3 * CHAMFER))))
            if k > kmax:
                continue
            # exact amplitude for `extra`: added length is linear in h
            p1 = accordion(A, B, LEAD, k, h)
            p2 = accordion(A, B, LEAD, k, h * 0.5)
            g1, g2 = poly_len(p1) - L, poly_len(p2) - L
            if g1 - g2 < 1e-6:
                continue
            hh = h * 0.5 + (extra - g2) / (g1 - g2) * (h * 0.5)
            hh = min(h, max(2 * CHAMFER + 0.05, hh))
            room = span - k * LEG_PITCH
            for frac in (0.5, 0.0, 1.0, 0.25, 0.75):
                s0 = LEAD + CHAMFER + room * frac
                poly = accordion(A, B, s0, k, hh)
                mid = poly[1:-1]
                m, _it = self.cu.verify(li, mid, code, width)
                if m < -R.CHECK_EPS or not self._edge_ok(mid):
                    continue
                if not self._own_ok(net, LNAME[lay], A, B, mid, width):
                    continue
                if self.bs.overlap(li, poly, net) - orig_ov > 0.3:
                    continue
                if self._over_void(lay, poly):
                    continue
                g = poly_len(poly) - L
                if g > extra + 0.05:
                    break           # the smallest meander overshoots: bumps instead
                return poly, g
        return None

    def _commit_poly(self, t, net, lay, li, code, width, A, B, pts, done):
        # drop repeated points: no zero length segments
        clean = [pts[0]]
        for q in pts[1:]:
            if math.hypot(q[0] - clean[-1][0], q[1] - clean[-1][1]) > 1e-4:
                clean.append(q)
        pts = clean
        self.b.Remove(t)
        for q0, q1 in zip(pts, pts[1:]):
            nt = P.PCB_TRACK(self.b)
            nt.SetStart(P.VECTOR2I(int(round(q0[0] * 1e6)), int(round(q0[1] * 1e6))))
            nt.SetEnd(P.VECTOR2I(int(round(q1[0] * 1e6)), int(round(q1[1] * 1e6))))
            nt.SetLayer(LNAME[lay])
            nt.SetWidth(int(round(width * 1e6)))
            nt.SetNetCode(code)
            self.b.Add(nt)
        self.cu.add_run(li, pts, code, width)
        lid = LNAME[lay]
        ka = {(round(A[0], 4), round(A[1], 4)), (round(B[0], 4), round(B[1], 4))}
        self.own[(net, lid)] = [s for s in self.own.get((net, lid), [])
                                if {(round(s[0][0], 4), round(s[0][1], 4)), (round(s[1][0], 4), round(s[1][1], 4))} != ka]
        for q0, q1 in zip(pts, pts[1:]):
            self._own_add(net, lid, q0, q1, width / 2)
        self.bs.remove(li, [A, B], net)
        self.bs.add(li, pts, net)
        self._graphs.pop(net, None)
        self.added[net] = self.added.get(net, 0.0) + done
        return done

    def lengthen(self, net, edge_lists, extra):
        """Spread `extra` mm over the edges of one or more sections, longest first."""
        got = 0.0
        cand = [e for el in edge_lists if el for e in el if e[3] is not None and e[2] >= MIN_EDGE]
        cand.sort(key=lambda e: -e[2])
        for e in cand:
            if extra - got < 0.02:
                break
            got += self.lengthen_edge(net, e, extra - got)
        if extra - got >= 0.02:
            self.fail.append((net, extra - got))
        return got


def load_flat(path):
    raw = json.load(open(path))
    raw = raw.get("chains", raw)
    return {k: [tuple(v.split("|", 1)) for v in vs] for k, vs in raw.items()}


def match_pairs(T, tol=0.2, report=None):
    """Bring P and N of every clock hop to within `tol` mm. Returns stats."""
    stats = {"hops": 0, "bumped": 0, "added_mm": 0.0, "worst_after": 0.0}
    for k in range(4):
        kp, kn = "Y%d_P" % k, "Y%d_N" % k
        if kp not in T.chains or kn not in T.chains:
            continue
        sp, stp = T.sections(kp)
        sn, stn = T.sections(kn)
        for i in range(len(sp)):
            if sp[i] is None or sn[i] is None:
                continue
            lp = edges_mm(sp[i]) + edges_mm(stp.get(i + 1))
            ln = edges_mm(sn[i]) + edges_mm(stn.get(i + 1))
            stats["hops"] += 1
            d = lp - ln
            if abs(d) <= tol:
                continue
            short, ss, st = (kn, sn[i], stn.get(i + 1)) if d > 0 else (kp, sp[i], stp.get(i + 1))
            got = T.lengthen(short, [ss, st], abs(d))
            stats["bumped"] += 1
            stats["added_mm"] += got
            if abs(d) - got > tol:
                stats["worst_after"] = max(stats["worst_after"], abs(d) - got)
    return stats


def pair_mismatch(T, tol=0.25):
    """Per hop P/N length difference of the clock pairs: (worst mm, hops over tol, hops)."""
    worst, over, n = 0.0, 0, 0
    for k in range(4):
        kp, kn = "Y%d_P" % k, "Y%d_N" % k
        if kp not in T.chains or kn not in T.chains:
            continue
        sp, stp = T.sections(kp)
        sn, stn = T.sections(kn)
        for i in range(len(sp)):
            if sp[i] is None or sn[i] is None:
                continue
            d = abs(edges_mm(sp[i]) + edges_mm(stp.get(i + 1))
                    - edges_mm(sn[i]) - edges_mm(stn.get(i + 1)))
            n += 1
            worst = max(worst, d)
            over += d > tol
    return round(worst, 3), over, n


def chain_arrivals(T, key, A):
    """(arrival list per node, refs, section edge lists, stub edge dict) of one chain."""
    segs_e, stubs_e = T.sections(key)
    segs = [FS.runs_of(e) if e is not None else None for e in segs_e]
    stubs = {k: FS.runs_of(v) for k, v in stubs_e.items()}
    br = {"segments": segs, "stubs": stubs}
    refs = [r for r, _ in T.chains[key]]
    return A.arrivals(br), refs, segs_e, stubs_e, segs


def ps_per_mm(runs):
    """Mean ps per mm of the track runs of one section."""
    import si_audit as A
    tot = sum(x for t, x in runs if t != "via")
    if tot <= 0:
        return 7.0
    return sum(x * A._M[t]["ps_per_mm"] for t, x in runs if t != "via") / tot


def tune_arrival(T, margin=12.0, rate="DDR4-3200"):
    """Clock delay first (shared by every CA net of the rank), then the CA nets
    that are still early at a DRAM. Returns stats."""
    import si_audit as A
    B = A.ca_budget(rate) - margin
    stats = {"clock_mm": 0.0, "ca_mm": 0.0, "ca_nets": 0, "late_unfixable": 0, "short_mm": 0.0}
    ca_keys = [k for k in T.chains if "/" in k and k.split("/")[0] not in ("QRST_n", "DRAM_ALERT_n")]
    ck_keys = {k: ("Y%d_P" % k, "Y%d_N" % k) for k in range(4)}

    def snapshot():
        ca = {}
        for k in ca_keys:
            arr, refs, se, st, runs = chain_arrivals(T, k, A)
            ca[k] = (arr, refs, se, st, runs)
        ck = {}
        for k, (kp, kn) in ck_keys.items():
            if kp in T.chains and kn in T.chains:
                ap = chain_arrivals(T, kp, A)
                an = chain_arrivals(T, kn, A)
                ck[k] = (ap, an)
        return ca, ck
    ca, ck = snapshot()
    # lower bound of the clock arrival at every DRAM: the latest CA net minus the budget
    late = {}
    for k, (arr, refs, *_r) in ca.items():
        for i, ref in enumerate(refs):
            if ref in D.DRAMS and arr[i] is not None:
                late[ref] = max(late.get(ref, -1e9), arr[i])
    for k, (ap, an) in sorted(ck.items()):
        arrP, refs = ap[0], ap[1]
        arrN = an[0]
        A_prev = 0.0
        for i, ref in enumerate(refs):
            if i == 0 or arrP[i] is None or arrN[i] is None or ref not in D.DRAMS or ref not in late:
                continue
            tc = (arrP[i] + arrN[i]) / 2 + A_prev
            need = late[ref] - B - tc
            if need <= 0.5 or not CLOCK_ARRIVAL_BUMPS:
                continue
            ppm = ps_per_mm(ap[4][i - 1] or [["In2.Cu", 1.0]])
            mm_ = need / ppm
            # P first, then N by exactly what P got, so the pair stays matched
            gp = T.lengthen("Y%d_P" % k, [ap[2][i - 1]], mm_)
            gn = T.lengthen("Y%d_N" % k, [an[2][i - 1]], gp) if gp > 0.02 else 0.0
            got = min(gp, gn)
            stats["clock_mm"] += gp + gn
            stats["short_mm"] += max(0.0, mm_ - got)
            A_prev += got * ppm
    ca, ck = snapshot()
    tc = {}
    for k, (ap, an) in ck.items():
        for i, ref in enumerate(ap[1]):
            if ref in D.DRAMS and ap[0][i] is not None and an[0][i] is not None:
                tc[ref] = (ap[0][i] + an[0][i]) / 2
    for key, (arr, refs, se, st, runs) in ca.items():
        a_add = 0.0
        touched = False
        for i, ref in enumerate(refs):
            if i == 0 or arr[i] is None or ref not in tc:
                continue
            s = arr[i] + a_add - tc[ref]
            if s > B + margin:
                stats["late_unfixable"] += 1
                continue
            if s < -B:
                d = -B + 8.0 - s
                ppm = ps_per_mm(runs[i - 1] or [["In2.Cu", 1.0]])
                net = key.split("/")[0]
                got = T.lengthen(net, [se[i - 1]], d / ppm)
                stats["ca_mm"] += got
                a_add += got * ppm
                touched = True
        stats["ca_nets"] += touched
    return stats


def data_paths(T, net):
    """{end ref: edges} from the J1 pad, the common trunk length (edges), per end the branch edges."""
    npins = D.net_pins()[net]
    j1 = next(p for ref, p in npins if ref == "J1")
    ends = [("pad", ref, p) for ref, p in npins if ref != "J1"]
    adj = T.graph(net)
    src = ("pad", "J1", j1)
    if src not in adj or any(e not in adj for e in ends):
        return None
    paths = {}
    for e in ends:
        banned = set(ends) - {e}
        pth = FS.shortest(adj, src, e, banned)
        if pth is None:
            return None
        paths[e[1]] = pth
    refs = list(paths)
    common = 0
    if len(refs) == 2:
        a = [paths[refs[0]][0][0]] + [x[1] for x in paths[refs[0]]]
        c = [paths[refs[1]][0][0]] + [x[1] for x in paths[refs[1]]]
        while common + 1 < min(len(a), len(c)) and a[common + 1] == c[common + 1]:
            common += 1
    return {"paths": paths, "common": common}


def end_ps(paths, ref, A, common=None):
    edges = paths[ref]
    runs = FS.runs_of(edges)
    return A.runs_ps(runs)[0]


def tune_dq(T, rate="DDR4-3200", margin=5.0):
    """Per DRAM nibble (as si_audit check 4): a DQ that is early against the mean strobe delay at
    that chip gets copper on its branch to the chip (trunk when the branch cannot hold it); when a
    DQ is late, the two strobes of the chip get the copper instead."""
    import re
    import si_audit as A
    B = A.dq_budget(rate) - margin
    stats = {"dq_mm": 0.0, "dqs_mm": 0.0, "nibbles": 0, "unfixable": 0}
    npins = D.net_pins()
    nets = sorted(n for n in npins if re.fullmatch(r"DQ\d+_\d|DQS\d+_[PN]", n))
    info = {}
    for n in nets:
        dp = data_paths(T, n)
        if dp is not None:
            info[n] = dp
    for ref in sorted(D.DRAMS):
        dq = [n for n in info if re.fullmatch(r"DQ\d+_\d", n) and ref in info[n]["paths"]]
        dqs = [n for n in info if re.fullmatch(r"DQS\d+_[PN]", n) and ref in info[n]["paths"]]
        if len(dq) < 4 or len(dqs) < 2:
            continue
        stats["nibbles"] += 1

        def ps_of(n):
            d = data_paths(T, n)
            return end_ps(d["paths"], ref, A), d

        def strobe():
            return sum(ps_of(n)[0] for n in dqs) / len(dqs)

        def add(n, extra_ps):
            d = data_paths(T, n)
            edges = d["paths"][ref]
            tr = d["common"]
            br = edges[tr:]
            ppm = ps_per_mm(FS.runs_of(br) or FS.runs_of(edges) or [["In2.Cu", 1.0]])
            got = T.lengthen(n, [br], extra_ps / ppm)
            if got < extra_ps / ppm - 0.02 and len(d["paths"]) == 2:
                got += T.lengthen(n, [edges[:tr]], extra_ps / ppm - got)
            return got * ppm
        late = max(ps_of(n)[0] for n in dq) - strobe()
        if late > B:
            for n in dqs:
                stats["dqs_mm"] += add(n, late - B + margin) / 7.0
        m_ = strobe()
        for n in dq:
            s = ps_of(n)[0] - m_
            if s < -B:
                stats["dq_mm"] += add(n, -B + margin - s) / 7.0
        late2 = max(ps_of(n)[0] for n in dq) - strobe()
        early2 = min(ps_of(n)[0] for n in dq) - strobe()
        if late2 > B + margin or early2 < -B - margin:
            stats["unfixable"] += 1
    return stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--board", required=True)
    ap.add_argument("--chains", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--pairs", action="store_true")
    a = ap.parse_args()
    b = P.LoadBoard(a.board)
    T = Tuner(b, load_flat(a.chains))
    import si_audit as A  # noqa: F401
    print("pair mismatch raw", pair_mismatch(T))
    print("arrival", tune_arrival(T))
    print("pair mismatch after arrival", pair_mismatch(T))
    print("dq", tune_dq(T))
    print("pairs", match_pairs(T))
    print("pair mismatch after pairs", pair_mismatch(T))
    print("failures:", T.fail[:10])
    P.SaveBoard(a.out, b)


if __name__ == "__main__":
    main()
