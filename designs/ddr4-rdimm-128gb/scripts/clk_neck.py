"""Local neck-down of the clock pairs where the wide track misses a clearance.

The clock pairs route at 0.127 mm on a 0.05 mm grid, so a few spots end up to
0.0132 mm short of the 0.2 mm hole clearance or the 0.1 mm copper clearance.
This pass reads a KiCad DRC report, finds the clock segment of every such
violation and narrows it to 0.10 mm for REACH mm on both sides of the obstacle.
The rest of the segment keeps its width. Only DDR_CLK pairs Y0..Y3 are touched.

Usage: clk_neck.py <board.kicad_pcb> <drc.json> [out.kicad_pcb]"""
import json
import math
import re
import sys

import pcbnew as P

NM = 1e6
NECK = 100_000
REACH = 0.45
CLK = re.compile(r"Y[0-3]_[PN]$")


def main(path, report, out):
    b = P.LoadBoard(path)
    items = {t.m_Uuid.AsString(): t for t in b.GetTracks()}
    cuts = {}
    for v in json.load(open(report))["violations"]:
        if v["type"] not in ("hole_clearance", "clearance"):
            continue
        a, c = (items.get(i["uuid"]) for i in v["items"])
        if a is None or c is None:
            continue
        for t, o in ((a, c), (c, a)):
            if t.Type() == P.PCB_TRACE_T and CLK.match(t.GetNetname()) and t.GetWidth() > NECK:
                cuts.setdefault(t.m_Uuid.AsString(), []).append(o)
    n = 0
    for uid, others in cuts.items():
        t = items[uid]
        s, e = t.GetStart(), t.GetEnd()
        L = math.hypot(e.x - s.x, e.y - s.y)
        spans = []
        for o in others:
            ps = [o.GetPosition()] if o.Type() == P.PCB_VIA_T else [o.GetStart(), o.GetEnd()]
            ts = [max(0.0, min(1.0, ((p.x - s.x) * (e.x - s.x) + (p.y - s.y) * (e.y - s.y)) / L ** 2)) for p in ps]
            spans.append((min(ts) - REACH * NM / L, max(ts) + REACH * NM / L))
        lo, hi = max(0.0, min(a for a, _ in spans)), min(1.0, max(c for _, c in spans))
        if lo * L < 0.1 * NM:
            lo = 0.0
        if (1 - hi) * L < 0.1 * NM:
            hi = 1.0

        def at(k):
            return P.VECTOR2I(int(round(s.x + k * (e.x - s.x))), int(round(s.y + k * (e.y - s.y))))
        s, e = P.VECTOR2I(s.x, s.y), P.VECTOR2I(e.x, e.y)
        w = t.GetWidth()
        parts = [(0.0, lo, w), (lo, hi, NECK), (hi, 1.0, w)]
        for k0, k1, width in parts:
            if k1 - k0 <= 0:
                continue
            q = P.PCB_TRACK(b)
            q.SetStart(s if k0 == 0.0 else at(k0))
            q.SetEnd(e if k1 == 1.0 else at(k1))
            q.SetWidth(width)
            q.SetLayer(t.GetLayer())
            q.SetNet(t.GetNet())
            b.Add(q)
        b.Delete(t)
        n += 1
    P.SaveBoard(out, b)
    print("clock neck-down: %d segments narrowed to 0.10 mm near an obstacle" % n)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else sys.argv[1])
