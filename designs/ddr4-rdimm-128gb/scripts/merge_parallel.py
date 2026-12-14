"""Same-net parallel tracks in contact (an out-and-back pair in one corridor,
or a meander leg lying on its own trunk) become one track: the segment that
can move is shifted sideways onto the other one's line, its free ends drag
the joined segment ends along, and the collinear overlap is then merged by
track_cleanup.merge_overlaps. The electrical result is the same (the copper
was already in contact); a shift is kept only with full clearance."""
import math
import sys
from collections import defaultdict

import pcbnew as P

import track_cleanup as TC

NM = 1e6
PAR_SIN = 0.09        # parallel when the direction sine is below this
MIN_OV = 0.2          # mm of overlapping projection
MAX_SHIFT = 0.16      # mm


def pairs(b):
    g = defaultdict(list)
    for t in b.GetTracks():
        if t.Type() == P.PCB_TRACE_T and t.GetNetname() not in TC.SUPPLY and t.GetNetname():
            g[(t.GetNetname(), t.GetLayer())].append(t)
    out = []
    for (net, lay), ts in g.items():
        seg = [(t, TC.mm(t.GetStart()), TC.mm(t.GetEnd()), t.GetWidth() / NM / 2) for t in ts]
        for i in range(len(seg)):
            t1, a, c, h1 = seg[i]
            u = (c[0] - a[0], c[1] - a[1])
            lu = math.hypot(*u)
            if lu < 1e-6:
                continue
            for j in range(i + 1, len(seg)):
                t2, p, q, h2 = seg[j]
                if max(a[0], c[0]) + 0.3 < min(p[0], q[0]) or max(p[0], q[0]) + 0.3 < min(a[0], c[0]):
                    continue
                if max(a[1], c[1]) + 0.3 < min(p[1], q[1]) or max(p[1], q[1]) + 0.3 < min(a[1], c[1]):
                    continue
                v = (q[0] - p[0], q[1] - p[1])
                lv = math.hypot(*v)
                if lv < 1e-6 or abs(u[0] * v[1] - u[1] * v[0]) / (lu * lv) > PAR_SIN:
                    continue
                if TC.seg_seg(a, c, p, q) >= h1 + h2 + 0.05:
                    continue
                t0 = ((p[0] - a[0]) * u[0] + (p[1] - a[1]) * u[1]) / lu
                t1_ = ((q[0] - a[0]) * u[0] + (q[1] - a[1]) * u[1]) / lu
                ov = min(lu, max(t0, t1_)) - max(0, min(t0, t1_))
                if ov <= MIN_OV:
                    continue
                # signed offset of (p, q) from the line of (a, c)
                n = (-u[1] / lu, u[0] / lu)
                d = ((p[0] - a[0]) * n[0] + (p[1] - a[1]) * n[1])
                if 1e-4 < abs(d) <= MAX_SHIFT:
                    out.append((net, lay, t1, t2, n, d))
    return out


def shift(b, fixed, obs, net, lay, t, off):
    """Move track t by off; same-net ends joined to its free ends follow.
    Returns True when done with clearance."""
    a, c = TC.mm(t.GetStart()), TC.mm(t.GetEnd())
    for e in (a, c):
        if fixed.at(net, lay, e):
            return False
    a2, c2 = (a[0] + off[0], a[1] + off[1]), (c[0] + off[0], c[1] + off[1])
    hw = t.GetWidth() / NM / 2
    moves = []
    for o in b.GetTracks():
        if o.Type() != P.PCB_TRACE_T or o.GetNetname() != net or o.GetLayer() != lay or o == t:
            continue
        s_, e_ = TC.mm(o.GetStart()), TC.mm(o.GetEnd())
        for which, pt in ((0, s_), (1, e_)):
            for old, new in ((a, a2), (c, c2)):
                if TC.same_pt(pt, old):
                    moves.append((o, which, new))
    new_segs = [(a2, c2, hw)]
    for o, which, new in moves:
        s_, e_ = TC.mm(o.GetStart()), TC.mm(o.GetEnd())
        s2, e2 = (new, e_) if which == 0 else (s_, new)
        if any(TC.same_pt(s2 if which == 1 else e2, x) and False for x in ()):
            pass
        new_segs.append((s2, e2, o.GetWidth() / NM / 2))
    if not all(obs.ok(lay, p, q, h, net) for p, q, h in new_segs):
        return False
    t.SetStart(TC.iv(a2))
    t.SetEnd(TC.iv(c2))
    for o, which, new in moves:
        if which == 0:
            o.SetStart(TC.iv(new))
        else:
            o.SetEnd(TC.iv(new))
    return True


def run(b, rounds=4):
    total = 0
    for _ in range(rounds):
        fixed = TC.Fixed(b)
        obs = TC.Obstacles(b)
        done = 0
        moved = set()
        for net, lay, t1, t2, n, d in pairs(b):
            if id(t1) in moved or id(t2) in moved:
                continue
            # move t2 onto the line of t1, else t1 onto the line of t2
            if shift(b, fixed, obs, net, lay, t2, (-n[0] * d, -n[1] * d)) or \
               shift(b, fixed, obs, net, lay, t1, (n[0] * d, n[1] * d)):
                moved.update((id(t1), id(t2)))
                done += 1
        total += done
        if done == 0:
            break
        TC.merge_overlaps(b)
    for t in [t for t in b.GetTracks() if t.Type() == P.PCB_TRACE_T and t.GetLength() < 1]:
        b.Delete(t)
    print("merge parallel: %d same-net parallel pairs joined, %d left" % (total, len(pairs(b))), flush=True)
    return total


if __name__ == "__main__":
    brd = P.LoadBoard(sys.argv[1])
    run(brd)
    P.SaveBoard(sys.argv[1], brd)
