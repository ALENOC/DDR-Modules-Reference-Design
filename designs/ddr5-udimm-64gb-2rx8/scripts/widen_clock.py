"""Widen the clock legs between the DRAMs of each fly-by chain.

The DRAM loads sit 11 mm apart, so the chain is a periodic structure with a stop
band just above 4 GHz. A lower line impedance makes each load weigh less and moves
the stop band up: this is what the clock amplitude at the far DRAM depends on from
DDR5-7200 up. The inner layer legs past the lead-in run between via rows with
0.4 mm of room on each side, so they can grow from 0.115 mm to 0.19 mm.

Each segment takes the largest width that keeps CLEAR to foreign copper and
HOLE to foreign drills. The lead-in from the card edge keeps its 75 ohm.

Usage: widen_clock.py <board.kicad_pcb>"""
import math
import sys

import pcbnew as P

import design as D

NM = 1e6
WIDTHS = (0.19, 0.18, 0.17, 0.16, 0.15, 0.14, 0.13)
CLEAR, HOLE = 0.102, 0.202
ORIGIN_X = 50.0
REACH = 5.0         # the chain starts this far before the first DRAM centre


def seg_dist(a, b, c, d):
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])

    def pt(p, s, e):
        L = (e[0] - s[0]) ** 2 + (e[1] - s[1]) ** 2
        k = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - s[0]) * (e[0] - s[0]) + (p[1] - s[1]) * (e[1] - s[1])) / L))
        return math.hypot(p[0] - s[0] - k * (e[0] - s[0]), p[1] - s[1] - k * (e[1] - s[1]))
    if cross(a, b, c) * cross(a, b, d) < 0 and cross(c, d, a) * cross(c, d, b) < 0:
        return 0.0
    return min(pt(a, c, d), pt(b, c, d), pt(c, a, b), pt(d, a, b))


def xy(p):
    return p.x / NM, p.y / NM


def main(path):
    b = P.LoadBoard(path)
    tracks = list(b.GetTracks())
    span = {"A": (ORIGIN_X + min(D.LANE_X["A"]) - REACH, ORIGIN_X + max(D.LANE_X["A"]) + REACH),
            "B": (ORIGIN_X + min(D.LANE_X["B"]) - REACH, ORIGIN_X + max(D.LANE_X["B"]) + REACH)}
    hist, total = {}, 0.0
    for t in tracks:
        n = t.GetNetname()
        if t.Type() != P.PCB_TRACE_T or not n.startswith("CK") or t.GetLayer() not in (P.In2_Cu, P.In7_Cu):
            continue
        a, c = xy(t.GetStart()), xy(t.GetEnd())
        lo, hi = span[n[4]]
        if not (lo <= min(a[0], c[0]) and max(a[0], c[0]) <= hi) or max(a[1], c[1]) > 50 + D.DRAM_Y + 1.5:
            continue
        room = 1e9          # largest half width
        for o in tracks:
            if o.GetNetCode() == t.GetNetCode():
                continue
            if o.Type() == P.PCB_VIA_T:
                p = xy(o.GetPosition())
                d = seg_dist(a, c, p, p)
                room = min(room, d - o.GetWidth(t.GetLayer()) / 2 / NM - CLEAR, d - o.GetDrillValue() / 2 / NM - HOLE)
            elif o.GetLayer() == t.GetLayer():
                room = min(room, seg_dist(a, c, xy(o.GetStart()), xy(o.GetEnd())) - o.GetWidth() / 2 / NM - CLEAR)
        w = next((w for w in WIDTHS if w / 2 <= room + 1e-9), None)
        if w is not None and w * NM > t.GetWidth():
            t.SetWidth(int(round(w * NM)))
            hist[w] = hist.get(w, 0.0) + t.GetLength() / NM
            total += t.GetLength() / NM
    P.SaveBoard(path, b)
    print("Clock widening (widen_clock.py): %.1f mm of inner clock copper, %s" % (
        total, ", ".join("%.2f mm: %.1f mm" % kv for kv in sorted(hist.items(), reverse=True))))


if __name__ == "__main__":
    main(sys.argv[1])
