"""Track geometry check of a routed board: corners of 90 degrees or sharper
between joined segments of one net on one layer, and same-net segments that
overlap each other (collinear and sharing length, or one inside another).

usage: python3 geom_check.py BOARD.kicad_pcb [--list N]"""
import math
import sys
from collections import defaultdict

import pcbnew as P

NM = 1e6


def key(p):
    return (round(p[0], 4), round(p[1], 4))


def main(path, nlist=10):
    b = P.LoadBoard(path)
    segs = defaultdict(list)          # (net, layer) -> [(a, c)]
    for t in b.GetTracks():
        if t.Type() != P.PCB_TRACE_T:
            continue
        a = (t.GetStart().x / NM, t.GetStart().y / NM)
        c = (t.GetEnd().x / NM, t.GetEnd().y / NM)
        if a != c:
            segs[(t.GetNetname(), t.GetLayer())].append((a, c))
    sharp, overlap = [], []
    for (net, lay), ss in segs.items():
        if net in ("GND", "VDD", "VPP", "VTT"):
            continue
        ends = defaultdict(list)
        for i, (a, c) in enumerate(ss):
            ends[key(a)].append((i, a, c))
            ends[key(c)].append((i, c, a))
        for p, lst in ends.items():
            if len(lst) != 2:
                continue        # T junctions and branch points are not corners
            (_, p1, q1), (_, p2, q2) = lst
            u = (q1[0] - p1[0], q1[1] - p1[1])
            v = (q2[0] - p2[0], q2[1] - p2[1])
            lu, lv = math.hypot(*u), math.hypot(*v)
            cosang = (u[0] * v[0] + u[1] * v[1]) / (lu * lv)
            ang = math.degrees(math.acos(max(-1.0, min(1.0, cosang))))   # 180 = straight
            if ang <= 90.0 + 1e-6:
                sharp.append((ang, net, b.GetLayerName(lay), p))
        # overlapping collinear segments
        for i in range(len(ss)):
            a, c = ss[i]
            dx, dy = c[0] - a[0], c[1] - a[1]
            L = math.hypot(dx, dy)
            ux, uy = dx / L, dy / L
            for j in range(i + 1, len(ss)):
                p, q = ss[j]
                if any(abs((r[0] - a[0]) * uy - (r[1] - a[1]) * ux) > 1e-3 for r in (p, q)):
                    continue
                t0 = (p[0] - a[0]) * ux + (p[1] - a[1]) * uy
                t1 = (q[0] - a[0]) * ux + (q[1] - a[1]) * uy
                lo, hi = max(0.0, min(t0, t1)), min(L, max(t0, t1))
                if hi - lo > 1e-3:
                    overlap.append((hi - lo, net, b.GetLayerName(lay), a))
    print("geom check: %d corners <= 90 deg, %d overlapping same-net segment pairs" % (len(sharp), len(overlap)))
    for ang, net, lay, p in sorted(sharp)[:nlist]:
        print("  corner %.0f deg %s %s at (%.3f, %.3f)" % (ang, net, lay, p[0], p[1]))
    for L, net, lay, p in sorted(overlap, reverse=True)[:nlist]:
        print("  overlap %.3f mm %s %s at (%.3f, %.3f)" % (L, net, lay, p[0], p[1]))
    return len(sharp), len(overlap)


if __name__ == "__main__":
    n = int(sys.argv[sys.argv.index("--list") + 1]) if "--list" in sys.argv else 10
    s, o = main(sys.argv[1], n)
    sys.exit(1 if s or o else 0)
