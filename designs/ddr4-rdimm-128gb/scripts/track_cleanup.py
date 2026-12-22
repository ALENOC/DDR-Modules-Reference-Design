"""Track geometry cleanup of a routed board (signal nets only):

1. same-net collinear segments that overlap on one layer are merged into one
   set of segments split at every original end point (junctions kept);
2. dead-end spurs (a track end touching no other track, via or pad) left by
   a path that doubled back are removed;
3. corners of 90 degrees or sharper between two joined segments are cut by a
   45 degree chamfer (0.30 mm down to 0.05 mm, the largest that keeps 0.1 mm
   to other-net copper); corners on a via or pad are left alone.

usage: python3 track_cleanup.py BOARD.kicad_pcb   (cleans the board in place)
or cleanup(board) on a loaded pcbnew board."""
import math
import os
import sys
from collections import defaultdict

import pcbnew as P

NM = 1e6
CLEAR = 0.1
SUPPLY = {"GND", "VDD", "VPP", "VTT"}
CHAMFERS = (0.30, 0.25, 0.20, 0.15, 0.10, 0.05)
CELL = 1.0            # mm, bucket size of the obstacle index


def mm(v):
    return (v.x / NM, v.y / NM)


def iv(p):
    return P.VECTOR2I(int(round(p[0] * NM)), int(round(p[1] * NM)))


def same_pt(p, q):
    return abs(p[0] - q[0]) < 1e-4 and abs(p[1] - q[1]) < 1e-4


def key(p):
    return (round(p[0], 4), round(p[1], 4))


def seg_pt(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


def seg_seg(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(seg_pt(*c, *a, *b), seg_pt(*d, *a, *b), seg_pt(*a, *c, *d), seg_pt(*b, *c, *d))


def new_track(b, a, c, lay, w, net):
    t = P.PCB_TRACK(b)
    t.SetStart(iv(a))
    t.SetEnd(iv(c))
    t.SetLayer(lay)
    t.SetWidth(w)
    t.SetNet(net)
    b.Add(t)
    return t


def anchors(b):
    """(net, layer) -> set of point keys of vias and pads (fixed junctions)."""
    fixed = defaultdict(set)
    cu = [l for l in b.GetEnabledLayers().CuStack()]
    for t in b.GetTracks():
        if t.Type() == P.PCB_VIA_T:
            for l in cu:
                fixed[(t.GetNetname(), l)].add(key(mm(t.GetPosition())))
    for fp in b.Footprints():
        for pad in fp.Pads():
            for l in cu:
                if pad.IsOnLayer(l):
                    fixed[(pad.GetNetname(), l)].add(key(mm(pad.GetPosition())))
    return fixed


class Fixed:
    """Same-net vias and pads per layer: a point on (or inside) one of them is
    a junction that must not move."""
    def __init__(self, b):
        self.v = defaultdict(list)
        self.p = defaultdict(list)
        cu = [l for l in b.GetEnabledLayers().CuStack()]
        for t in b.GetTracks():
            if t.Type() == P.PCB_VIA_T:
                for l in cu:
                    self.v[(t.GetNetname(), l)].append((mm(t.GetPosition()), t.GetWidth(l) / NM / 2))
        for fp in b.Footprints():
            for pad in fp.Pads():
                for l in cu:
                    if pad.IsOnLayer(l):
                        self.p[(pad.GetNetname(), l)].append(pad)

    def at(self, net, lay, q):
        for c, r in self.v[(net, lay)]:
            if math.hypot(q[0] - c[0], q[1] - c[1]) <= r + 1e-4:
                return True
        return any(pd.HitTest(iv(q)) for pd in self.p[(net, lay)])


def pad_hit(b):
    """(net, layer) -> list of pads, for 'end inside a pad' tests."""
    res = defaultdict(list)
    cu = [l for l in b.GetEnabledLayers().CuStack()]
    for fp in b.Footprints():
        for pad in fp.Pads():
            for l in cu:
                if pad.IsOnLayer(l):
                    res[(pad.GetNetname(), l)].append(pad)
    return res


def by_netlayer(b):
    g = defaultdict(list)
    for t in b.GetTracks():
        if t.Type() == P.PCB_TRACE_T and t.GetNetname() not in SUPPLY and t.GetNetname():
            g[(t.GetNetname(), t.GetLayer())].append(t)
    return g


# ---------------------------------------------------------------- 1. merge
def ipt(v):
    return (int(v.x), int(v.y))


def uturn_tips(b):
    """(net, layer, point nm) where a path doubles back: two segments meet
    there at 0 degrees and nothing else (no via or pad) does."""
    fixed = Fixed(b)
    tips = set()
    for (net, lay), ts in by_netlayer(b).items():
        ends = defaultdict(list)
        for t in ts:
            a, c = ipt(t.GetStart()), ipt(t.GetEnd())
            ends[a].append(c)
            ends[c].append(a)
        for p, lst in ends.items():
            if len(lst) != 2 or fixed.at(net, lay, (p[0] / NM, p[1] / NM)):
                continue
            # another track end close by (copper overlap join): not a free tip
            if any(0 < math.hypot(q[0] - p[0], q[1] - p[1]) < 0.11 * NM for q in ends if q != p):
                continue
            u = (lst[0][0] - p[0], lst[0][1] - p[1])
            v = (lst[1][0] - p[0], lst[1][1] - p[1])
            lu, lv = math.hypot(*u), math.hypot(*v)
            if lu and lv and (u[0] * v[0] + u[1] * v[1]) / (lu * lv) > 0.999:
                tips.add((net, lay, p))
    return tips


def merge_overlaps(b):
    """Collinear same-net segments of one layer that share length become one
    chain split at every original end point (exact nm coordinates kept)."""
    n = 0
    for (net, lay), ts in by_netlayer(b).items():
        lines = defaultdict(list)
        for t in ts:
            a, c = ipt(t.GetStart()), ipt(t.GetEnd())
            dx, dy = c[0] - a[0], c[1] - a[1]
            L = math.hypot(dx, dy)
            if L < 1:
                continue
            ux, uy = dx / L, dy / L
            if ux < -1e-9 or (abs(ux) < 1e-9 and uy < 0):
                ux, uy = -ux, -uy
            off = (a[0] * uy - a[1] * ux) / NM
            lines[(round(ux, 4), round(uy, 4), round(off, 3))].append((t, a, c))
        for (ux, uy, _o), grp in lines.items():
            if len(grp) < 2:
                continue
            o = grp[0][1]

            def s(p):
                return round(((p[0] - o[0]) * ux + (p[1] - o[1]) * uy) / NM, 4)
            ivs = sorted((min(s(a), s(c)), max(s(a), s(c))) for _t, a, c in grp)
            ivw = [(min(s(a), s(c)), max(s(a), s(c)), t.GetWidth()) for t, a, c in grp]
            if not any(ivs[k + 1][0] < ivs[k][1] - 1e-4 for k in range(len(ivs) - 1)):
                continue
            at = {}
            for _t, a, c in grp:
                at.setdefault(s(a), a)
                at.setdefault(s(c), c)
            pts = sorted(at)
            w = max(t.GetWidth() for t, _a, _c in grp)
            netinfo = grp[0][0].GetNet()
            for t, _a, _c in grp:
                b.Delete(t)
            for p0, p1 in zip(pts, pts[1:]):
                mid = (p0 + p1) / 2
                cover = [wd for lo, hi, wd in ivw if lo - 1e-5 <= mid <= hi + 1e-5]
                if cover:
                    w = max(cover)      # each piece keeps the width it had
                    t = P.PCB_TRACK(b)
                    t.SetStart(P.VECTOR2I(*at[p0]))
                    t.SetEnd(P.VECTOR2I(*at[p1]))
                    t.SetLayer(lay)
                    t.SetWidth(w)
                    t.SetNet(netinfo)
                    b.Add(t)
            n += 1
    return n


# ---------------------------------------------------------------- 2. spurs
def prune_spurs(b, tips):
    """Remove the segment that ends alone at a former U-turn tip."""
    total = 0
    for (net, lay), ts in by_netlayer(b).items():
        cnt = defaultdict(int)
        for t in ts:
            cnt[ipt(t.GetStart())] += 1
            cnt[ipt(t.GetEnd())] += 1
        for t in ts:
            for e in (ipt(t.GetStart()), ipt(t.GetEnd())):
                if (net, lay, e) in tips and cnt[e] == 1:
                    b.Delete(t)
                    total += 1
                    break
    return total


# ---------------------------------------------------------------- 3. chamfer
class Obstacles:
    def __init__(self, b):
        self.segs = defaultdict(list)     # (layer, cx, cy) -> [(a, c, half width, net)]
        self.discs = defaultdict(list)    # (layer, cx, cy) -> [(p, r, net)]
        cu = [l for l in b.GetEnabledLayers().CuStack()]
        for t in b.GetTracks():
            if t.Type() == P.PCB_VIA_T:
                p = mm(t.GetPosition())
                # hole clearance 0.2 mm: the drill edge counts as copper + 0.1
                r_ = max(t.GetWidth(l) / NM / 2 for l in cu)
                r_ = max(r_, t.GetDrillValue() / NM / 2 + 0.1)
                for l in cu:
                    self._disc(l, p, r_, t.GetNetname())
            elif t.Type() == P.PCB_TRACE_T:
                self.add_seg(t.GetLayer(), mm(t.GetStart()), mm(t.GetEnd()), t.GetWidth() / NM / 2,
                             t.GetNetname())
        for fp in b.Footprints():
            for pad in fp.Pads():
                for l in cu:
                    if pad.IsOnLayer(l):
                        s = pad.GetSize(l) if hasattr(pad, "GetSize") else pad.GetSize()
                        self._disc(l, mm(pad.GetPosition()), max(s.x, s.y) / NM / 2 * 1.42,
                                   pad.GetNetname())

    def _cells(self, a, c, m):
        x0, x1 = sorted((a[0], c[0]))
        y0, y1 = sorted((a[1], c[1]))
        for cx in range(int(math.floor((x0 - m) / CELL)), int(math.floor((x1 + m) / CELL)) + 1):
            for cy in range(int(math.floor((y0 - m) / CELL)), int(math.floor((y1 + m) / CELL)) + 1):
                yield cx, cy

    def _disc(self, l, p, r, net):
        for cx, cy in self._cells(p, p, r):
            self.discs[(l, cx, cy)].append((p, r, net))

    def add_seg(self, l, a, c, hw, net):
        for cx, cy in self._cells(a, c, hw):
            self.segs[(l, cx, cy)].append((a, c, hw, net))

    def ok(self, l, a, c, hw, net):
        m = hw + CLEAR + 0.5
        for cx, cy in self._cells(a, c, m):
            for p, q, h2, n2 in self.segs.get((l, cx, cy), ()):
                if n2 != net and seg_seg(a, c, p, q) < CLEAR + hw + h2 - 1e-6:
                    return False
            for p, r, n2 in self.discs.get((l, cx, cy), ()):
                if n2 != net and seg_pt(p[0], p[1], *a, *c) < CLEAR + hw + r - 1e-6:
                    return False
        return True


def chamfer_corners(b):
    fixed = Fixed(b)
    obs = Obstacles(b)
    done = skipped = 0
    for (net, lay), ts in by_netlayer(b).items():
        ends = defaultdict(list)
        for t in ts:
            a, c = mm(t.GetStart()), mm(t.GetEnd())
            ends[key(a)].append((t, 0))
            ends[key(c)].append((t, 1))
        used = set()
        allends = [mm(t.GetStart()) for t in ts] + [mm(t.GetEnd()) for t in ts]
        for k, lst in ends.items():
            if len(lst) != 2 or fixed.at(net, lay, k):
                continue
            # another track end close by (not on the corner itself) joins here
            # through copper overlap: moving the corner would cut it off
            if any(1e-4 < math.hypot(q[0] - k[0], q[1] - k[1]) < 0.11 and
                   not any(same_pt(q, mm(t_.GetEnd() if e_ == 0 else t_.GetStart())) for t_, e_ in lst)
                   for q in allends):
                continue
            (t1, e1), (t2, e2) = lst
            if id(t1) in used or id(t2) in used:
                continue
            P1 = mm(t1.GetStart()) if e1 == 0 else mm(t1.GetEnd())
            Q1 = mm(t1.GetEnd()) if e1 == 0 else mm(t1.GetStart())
            Q2 = mm(t2.GetEnd()) if e2 == 0 else mm(t2.GetStart())
            u = (Q1[0] - P1[0], Q1[1] - P1[1])
            v = (Q2[0] - P1[0], Q2[1] - P1[1])
            lu, lv = math.hypot(*u), math.hypot(*v)
            if lu < 1e-6 or lv < 1e-6:
                continue
            cosang = (u[0] * v[0] + u[1] * v[1]) / (lu * lv)
            if cosang < -1e-3:          # wider than 90 degrees: fine
                continue
            u, v = (u[0] / lu, u[1] / lu), (v[0] / lv, v[1] / lv)
            hw = max(t1.GetWidth(), t2.GetWidth()) / NM / 2
            placed = False
            for c in CHAMFERS:
                # keep a free end of each segment, never eat a whole segment
                if c > lu - 0.02 or c > lv - 0.02:
                    continue
                C1 = (P1[0] + u[0] * c, P1[1] + u[1] * c)
                C2 = (P1[0] + v[0] * c, P1[1] + v[1] * c)
                if not obs.ok(lay, C1, C2, hw, net):
                    continue
                for t, e, C in ((t1, e1, C1), (t2, e2, C2)):
                    if e == 0:
                        t.SetStart(iv(C))
                    else:
                        t.SetEnd(iv(C))
                nt = new_track(b, C1, C2, lay, max(t1.GetWidth(), t2.GetWidth()), t1.GetNet())
                obs.add_seg(lay, C1, C2, hw, net)
                used.update((id(t1), id(t2), id(nt)))
                done += 1
                placed = True
                break
            if not placed:
                skipped += 1
    return done, skipped


def collapse_jogs(b, jog=0.07):
    """A grid jog: a short segment P-Q (<= jog mm) between two 90 degree
    corners. The segment goes and the incoming segment A-P is cut back by
    |PQ| to P', joined to Q by one 45 degree segment P'-Q."""
    fixed = Fixed(b)
    obs = Obstacles(b)
    n = 0
    for (net, lay), ts in by_netlayer(b).items():
        ends = defaultdict(list)
        for t in ts:
            ends[key(mm(t.GetStart()))].append(t)
            ends[key(mm(t.GetEnd()))].append(t)
        allends = [mm(t.GetStart()) for t in ts] + [mm(t.GetEnd()) for t in ts]
        gone = set()
        for s_ in ts:
            Pp, Qp = mm(s_.GetStart()), mm(s_.GetEnd())
            Ls = math.hypot(Qp[0] - Pp[0], Qp[1] - Pp[1])
            if Ls > jog or Ls < 1e-6 or id(s_) in gone:
                continue
            ok = True
            nb = []
            for X in (Pp, Qp):
                lst = [t for t in ends[key(X)] if not (same_pt(mm(t.GetStart()), Pp) and same_pt(mm(t.GetEnd()), Qp))
                       and not (same_pt(mm(t.GetStart()), Qp) and same_pt(mm(t.GetEnd()), Pp))]
                if len(lst) != 1 or fixed.at(net, lay, X) or any(id(t) in gone for t in lst):
                    ok = False
                    break
                if any(1e-4 < math.hypot(q[0] - X[0], q[1] - X[1]) < 0.11 for q in allends
                       if not same_pt(q, Pp) and not same_pt(q, Qp)
                       and not same_pt(q, mm(lst[0].GetStart())) and not same_pt(q, mm(lst[0].GetEnd()))):
                    ok = False
                    break
                nb.append(lst[0])
            if not ok:
                continue
            ta, tb = nb
            done_ = False
            for X, Y, tx in ((Pp, Qp, ta), (Qp, Pp, tb)):
                # far end of the neighbour at X
                A = mm(tx.GetEnd()) if same_pt(mm(tx.GetStart()), X) else mm(tx.GetStart())
                La = math.hypot(A[0] - X[0], A[1] - X[1])
                if La < Ls + 0.02:
                    continue
                ua = ((A[0] - X[0]) / La, (A[1] - X[1]) / La)
                us = ((Y[0] - X[0]) / Ls, (Y[1] - X[1]) / Ls)
                if ua[0] * us[0] + ua[1] * us[1] < -1e-3:
                    continue            # the corner at X is already wider than 90 degrees
                X2 = (X[0] + ua[0] * Ls, X[1] + ua[1] * Ls)
                if math.hypot(X2[0] - Y[0], X2[1] - Y[1]) < 1e-3:
                    continue
                hw = max(tx.GetWidth(), s_.GetWidth()) / NM / 2
                if not obs.ok(lay, X2, Y, hw, net):
                    continue
                if same_pt(mm(tx.GetStart()), X):
                    tx.SetStart(iv(X2))
                else:
                    tx.SetEnd(iv(X2))
                done_ = True
                break
            if not done_:
                continue
            w = s_.GetWidth()
            netinfo = s_.GetNet()
            gone.update((id(s_), id(ta), id(tb)))
            b.Delete(s_)
            new_track(b, X2, Y, lay, w, netinfo)
            obs.add_seg(lay, X2, Y, hw, net)
            n += 1
    return n


# ---------------------------------------------------------------- smooth
def _dir(a, c):
    L = math.hypot(c[0] - a[0], c[1] - a[1])
    return None if L < 1e-9 else ((c[0] - a[0]) / L, (c[1] - a[1]) / L)


def _turn_ok(u, v):
    """Direction change of at most 45 degrees (no 90 degree or sharper corner)."""
    if u is None or v is None:
        return True
    return u[0] * v[0] + u[1] * v[1] > math.cos(math.radians(45)) - 1e-6


def _dogleg(a, c):
    """Octilinear joins of a to c: one straight piece, or a 45 degree piece
    and an axis piece in either order."""
    dx, dy = c[0] - a[0], c[1] - a[1]
    ax_, ay_ = abs(dx), abs(dy)
    if ax_ < 1e-6 or ay_ < 1e-6 or abs(ax_ - ay_) < 1e-6:
        return [[a, c]]
    m = min(ax_, ay_)
    sx, sy = math.copysign(1, dx), math.copysign(1, dy)
    k1 = (a[0] + sx * m, a[1] + sy * m)
    k2 = (c[0] - sx * m, c[1] - sy * m)
    return [[a, k1, c], [a, k2, c]]


def _poly_dist(p, pts):
    return min(seg_pt(p[0], p[1], *pts[k], *pts[k + 1]) for k in range(len(pts) - 1))


def smooth_chains(b, maxdev=0.1, win=60, short=0.075):
    """Router grid staircases (runs of 0.05 mm jogs) become long octilinear
    pieces: each chain of 2-joints is rebuilt greedily with the longest one or
    two piece join that stays within maxdev of the old path, keeps clearance,
    and makes no corner sharper than 45 degrees."""
    fixed = Fixed(b)
    obs = Obstacles(b)
    old_n = new_n = 0
    for (net, lay), ts in by_netlayer(b).items():
        ends = defaultdict(list)
        se = {}
        for t in ts:
            se[id(t)] = (key(mm(t.GetStart())), key(mm(t.GetEnd())), t.GetLength() / NM)
            ends[se[id(t)][0]].append(t)
            ends[se[id(t)][1]].append(t)
        cells = defaultdict(list)
        for k in ends:
            cells[(int(k[0] / 0.2), int(k[1] / 0.2))].append(k)

        def interior(k):
            if len(ends[k]) != 2 or fixed.at(net, lay, k):
                return False
            own = {se[id(t)][0] for t in ends[k]} | {se[id(t)][1] for t in ends[k]}
            cx, cy = int(k[0] / 0.2), int(k[1] / 0.2)
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    for q in cells.get((cx + i, cy + j), ()):
                        if q not in own and math.hypot(q[0] - k[0], q[1] - k[1]) < 0.11:
                            return False       # copper overlap join close by
            return True

        # same-net copper on the layer: a rebuilt chain must not fold onto
        # another branch of its own net
        mine = {id(t): (se[id(t)][0], se[id(t)][1], t.GetWidth() / NM / 2) for t in ts}
        seen = set()
        for t0 in ts:
            if id(t0) in seen:
                continue
            # walk the chain both ways from t0
            a0, c0 = se[id(t0)][:2]
            chain, pts = [t0], [a0, c0]
            seen.add(id(t0))
            for side in (0, 1):
                k = pts[-1] if side == 0 else pts[0]
                while interior(k):
                    nxt = [t for t in ends[k] if id(t) not in seen]
                    if not nxt:
                        break
                    t = nxt[0]
                    seen.add(id(t))
                    s, e = se[id(t)][:2]
                    o = e if s == k else s
                    if side == 0:
                        chain.append(t)
                        pts.append(o)
                    else:
                        chain.insert(0, t)
                        pts.insert(0, o)
                    k = o
            if len(chain) < 3 or not any(se[id(t)][2] <= short for t in chain):
                continue
            if len(set(t.GetWidth() for t in chain)) != 1 or pts[0] == pts[-1]:
                continue
            w = chain[0].GetWidth()
            hw = w / NM / 2
            n = len(pts)
            cid = {id(t) for t in chain}
            others = [(a_, c_, h_) for k_, (a_, c_, h_) in mine.items() if k_ not in cid and
                      not ({a_, c_} & {pts[0], pts[-1]})]

            def own_ok(a_, c_):
                return all(seg_seg(a_, c_, p_, q_) >= hw + h_ + CLEAR - 1e-6 for p_, q_, h_ in others
                           if min(p_[0], q_[0]) - 1 < max(a_[0], c_[0]) and max(p_[0], q_[0]) + 1 > min(a_[0], c_[0])
                           and min(p_[1], q_[1]) - 1 < max(a_[1], c_[1]) and max(p_[1], q_[1]) + 1 > min(a_[1], c_[1]))
            out = [pts[0]]
            i = 0
            while i < n - 1:
                prev = _dir(out[-2], out[-1]) if len(out) > 1 else None
                best = None
                for j in range(min(n - 1, i + win), i + 1, -1):
                    nxt = _dir(pts[j], pts[j + 1]) if j < n - 1 else None
                    for cand in _dogleg(pts[i], pts[j]):
                        dirs = [_dir(cand[q], cand[q + 1]) for q in range(len(cand) - 1)]
                        if any(d is None for d in dirs):
                            continue
                        if not _turn_ok(prev, dirs[0]) or not _turn_ok(dirs[-1], nxt):
                            continue
                        if not all(_turn_ok(dirs[q], dirs[q + 1]) for q in range(len(dirs) - 1)):
                            continue
                        if i == 0 and not _turn_ok(_dir(pts[0], pts[1]), dirs[0]):
                            continue
                        if j == n - 1 and not _turn_ok(_dir(pts[-2], pts[-1]), dirs[-1]):
                            continue
                        # keep the length (tuned nets): at most 2 % shorter
                        L0 = sum(math.hypot(pts[q + 1][0] - pts[q][0], pts[q + 1][1] - pts[q][1])
                                 for q in range(i, j))
                        L1 = sum(math.hypot(cand[q + 1][0] - cand[q][0], cand[q + 1][1] - cand[q][1])
                                 for q in range(len(cand) - 1))
                        if L1 < 0.98 * L0 - 1e-6:
                            continue
                        if any(_poly_dist(p, cand) > maxdev for p in pts[i:j + 1]):
                            continue
                        if any(_poly_dist(p, pts[i:j + 1]) > maxdev for p in cand[1:-1]):
                            continue
                        if not all(obs.ok(lay, cand[q], cand[q + 1], hw, net) and own_ok(cand[q], cand[q + 1])
                                   for q in range(len(cand) - 1)):
                            continue
                        best = (j, cand)
                        break
                    if best:
                        break
                if best is None:
                    out.append(pts[i + 1])
                    i += 1
                else:
                    out += best[1][1:]
                    i = best[0]
            # merge collinear pieces
            pl = [out[0]]
            for q in out[1:]:
                if len(pl) >= 2:
                    u, v = _dir(pl[-2], pl[-1]), _dir(pl[-1], q)
                    if u and v and abs(u[0] * v[1] - u[1] * v[0]) < 1e-6 and u[0] * v[0] + u[1] * v[1] > 0:
                        pl[-1] = q
                        continue
                if math.hypot(q[0] - pl[-1][0], q[1] - pl[-1][1]) > 1e-6:
                    pl.append(q)
            if len(pl) - 1 >= len(chain):
                continue
            netinfo = chain[0].GetNet()
            for t in chain:
                b.Delete(t)
            for t in chain:
                mine.pop(id(t), None)
            for q in range(len(pl) - 1):
                nt = new_track(b, pl[q], pl[q + 1], lay, w, netinfo)
                obs.add_seg(lay, pl[q], pl[q + 1], hw, net)
                mine[("new", id(nt), q)] = (pl[q], pl[q + 1], hw)
            old_n += len(chain)
            new_n += len(pl) - 1
    print("smooth: %d staircase segments rebuilt as %d" % (old_n, new_n), flush=True)
    return old_n, new_n


def dedupe_vias(b, space=0.40):
    """Same-net through vias closer than the hole to hole spacing (co-located
    or a grid step apart, left by two layer changes of one path at one spot):
    the later one is deleted and the track ends on it move to the kept via.
    Returns the number of vias removed."""
    vias = [t for t in b.GetTracks() if t.Type() == P.PCB_VIA_T]
    by_net = defaultdict(list)
    for v in vias:
        by_net[v.GetNetname()].append(v)
    ends = defaultdict(list)
    for t in b.GetTracks():
        if t.Type() == P.PCB_TRACE_T:
            ends[t.GetNetname()].append(t)
    removed = 0
    for net, vs in by_net.items():
        if not net or len(vs) < 2:
            continue
        kept = []
        for v in vs:
            p = mm(v.GetPosition())
            twin = next((k for k in kept if math.hypot(mm(k.GetPosition())[0] - p[0],
                                                       mm(k.GetPosition())[1] - p[1]) < space - 1e-6), None)
            if twin is None:
                kept.append(v)
                continue
            q = twin.GetPosition()
            for t in ends[net]:
                for get, put in ((t.GetStart, t.SetStart), (t.GetEnd, t.SetEnd)):
                    e = mm(get())
                    if math.hypot(e[0] - p[0], e[1] - p[1]) < 0.01:
                        put(P.VECTOR2I(q.x, q.y))
            b.Delete(v)
            removed += 1
    return removed


def cleanup(b):
    tips = uturn_tips(b)
    m = merge_overlaps(b)
    s = prune_spurs(b, tips)
    j = 0
    for _ in range(4):
        dj = collapse_jogs(b)
        j += dj
        if dj == 0:
            break
    if os.environ.get("RDIMM_SMOOTH"):
        smooth_chains(b)
    total_c, total_s = 0, 0
    # a corner whose neighbour was just chamfered is joined to a new segment:
    # a second round catches corners skipped because a segment was in use
    for _ in range(3):
        c, sk = chamfer_corners(b)
        total_c += c
        total_s = sk
        if c == 0:
            break
    for t in [t for t in b.GetTracks() if t.Type() == P.PCB_TRACE_T and t.GetLength() < 1]:
        b.Delete(t)         # zero length leftovers
    print("track cleanup: %d overlap groups merged, %d spur segments removed, %d grid jogs "
          "collapsed, %d corners chamfered, %d left (no room)" % (m, s, j, total_c, total_s), flush=True)
    return m, s, total_c, total_s


if __name__ == "__main__":
    brd = P.LoadBoard(sys.argv[1])
    if "--dedupe-vias" in sys.argv:
        print("dedupe vias: %d removed" % dedupe_vias(brd), flush=True)
    elif "--smooth-only" in sys.argv:
        smooth_chains(brd)
        for t in [t for t in brd.GetTracks() if t.Type() == P.PCB_TRACE_T and t.GetLength() < 1]:
            brd.Delete(t)
    else:
        cleanup(brd)
    P.SaveBoard(sys.argv[1], brd)
