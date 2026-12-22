"""Last changes of the 16 GB UDIMM board after routing.

  * CKE0: the length bump at U1 touched itself and was a closed ring of copper; it leaves with one 45 degree corner
  * VPP: a wide feed from the contacts on SIG5, a bus on the back above the DRAMs, every other VPP track as wide as
    its neighbours allow
  * steps of the matched nets become straight or 45 degree pieces
  * module name on the front silkscreen, one line over each group of DRAMs

usage: finish_board.py <board.kicad_pcb>"""
import os
import sys

import design as D  # noqa: F401  sets the path of ddrgen
import pcbnew as P
from ddrgen import label, tidy, widen

RING = ((55.3, 65.7), (54.7, 65.1), (53.5, 65.1), (53.0, 64.6), (53.0, 64.3), (53.3, 64.0), (53.4, 64.0), (53.5, 64.0), (54.7, 65.2), (58.9, 65.2))
CORNER = ((55.3, 65.7), (55.8, 65.2), (58.9, 65.2))
FEED = ((0.6, ((178.5, 77.4), (174.4, 73.3), (174.4, 70.3), (174.7, 70.0))), (0.4, ((174.7, 70.0), (174.7, 67.3), (174.3, 66.9))),
        (0.4, ((175.5, 77.1), (176.85, 75.75))))
OLD_FEED = ((178.2, 77.1), (174.3, 66.9), (173.7, 67.5), (173.7, 67.8))      # points of the thin line it replaces
# nets on which the length matching left steps; no stretch of them changes by more than 0.25 mm
STEPS = """BA1 PAR DQ3 DQ16 DQ17 DQ29 DQ30 DQ34 DQ35 DQ36 DQ39 DQ43 DQ47 DQ48 DQ50 DQ52 DQ56 DQS2_N DQS3_N DQS7_P
    SCL SDA""".split()
# back face: one bus above the DRAM fields, joined to the vias of the old line
BUS = (((174.3, 61.7), (174.3, 58.6), (172.9, 57.2), (138.2, 57.2), (137.4, 58.0), (134.6, 58.0)), ((92.9, 57.6), (92.5, 57.2), (59.9, 57.2), (59.5, 57.6)),
       ((159.3, 57.6), (159.3, 57.2)), ((148.1, 57.6), (148.1, 57.2)), ((81.6, 57.6), (81.6, 57.2)), ((69.8, 57.6), (69.8, 57.2)))
# the old line above the via rows, doubled by the bus, and the steps of VREFCA beside U1
OLD_VPP = lambda p, q: 58.29 < min(p[1], q[1]) < 58.31 and (abs(p[1] - q[1]) < 0.01 or max(p[1], q[1]) > 59.5)      # noqa: E731
VREF_BOX = (53.9, 61.45, 58.55, 66.3)
VREF = ((58.4, 61.5), (57.3, 62.6), (57.3, 64.2), (56.3, 65.2), (54.95, 65.2), (54.0, 66.15))
LINES = (("DDR4 UDIMM 16GB", 2.0, 0.36, 75.3, 54.2), ("1Rx8 NON-ECC 1.2V", 2.0, 0.36, 152.7, 54.2))


def lay(b, net, layer, w, pts):
    for p, q in zip(pts, pts[1:]):
        t = P.PCB_TRACK(b)
        t.SetStart(P.VECTOR2I(P.FromMM(p[0]), P.FromMM(p[1])))
        t.SetEnd(P.VECTOR2I(P.FromMM(q[0]), P.FromMM(q[1])))
        t.SetWidth(P.FromMM(w))
        t.SetLayer(layer)
        t.SetNet(b.FindNet(net))
        b.Add(t)


def straight(b, nets):
    """Where a supply line dips to a via and comes back (a V), it runs straight on with one 45 degree branch to the via."""
    n = 0
    for net in nets:
        for v in [t for t in b.GetTracks() if t.Type() == P.PCB_VIA_T and t.GetNetname() == net]:
            c = v.GetPosition()
            for lay in (P.F_Cu, P.In2_Cu, P.In4_Cu, P.In5_Cu, P.B_Cu):
                legs = []
                for t in b.GetTracks():
                    if t.Type() == P.PCB_VIA_T or t.GetNetname() != net or t.GetLayer() != lay or c not in (t.GetStart(), t.GetEnd()):
                        continue
                    legs.append((t, t.GetEnd() if t.GetStart() == c else t.GetStart()))
                if len(legs) != 2:
                    continue
                (t1, p), (t2, q) = legs
                dx, dy = abs(p.x - c.x), abs(p.y - c.y)
                if abs(dx - dy) > 2000 or dx > 700000 or abs(abs(q.x - c.x) - dx) > 2000 or abs(abs(q.y - c.y) - dy) > 2000:
                    continue
                if (p.y == q.y and p.x + q.x == 2 * c.x) or (p.x == q.x and p.y + q.y == 2 * c.y):
                    w = min(t1.GetWidth(), t2.GetWidth())
                    p, q = P.VECTOR2I(p.x, p.y), P.VECTOR2I(q.x, q.y)      # copies: the track they came from goes away
                    b.Delete(t2)
                    lay_t(b, net, lay, w, p, q)
                    n += 1
    return n


def lay_t(b, net, layer, w, p, q):
    t = P.PCB_TRACK(b)
    t.SetStart(p)
    t.SetEnd(q)
    t.SetWidth(w)
    t.SetLayer(layer)
    t.SetNet(b.FindNet(net))
    b.Add(t)


def main(path):
    pro = os.path.splitext(path)[0] + ".kicad_pro"
    keep = open(pro, "rb").read() if os.path.exists(pro) else None
    b = P.LoadBoard(path)
    at = lambda p: (round(p.x / 1e6, 2), round(p.y / 1e6, 2))      # noqa: E731
    ring = {tuple(sorted(x)) for x in zip(RING, RING[1:])}
    old = [t for t in b.GetTracks() if t.GetNetname() == "CKE0" and t.GetLayer() == P.In5_Cu and
           tuple(sorted((at(t.GetStart()), at(t.GetEnd())))) in ring]
    if len(old) == len(ring):
        for t in old:
            b.Delete(t)
        lay(b, "CKE0", P.In5_Cu, 0.1, CORNER)
    elif old:
        raise SystemExit("CKE0 at U1 is not as expected")
    if not any(t.GetNetname() == "VPP" and t.GetLayer() == P.In5_Cu and at(t.GetStart()) == FEED[0][1][1] for t in b.GetTracks()):
        for w, pts in FEED:
            lay(b, "VPP", P.In5_Cu, w, pts)
        for pts in BUS:
            lay(b, "VPP", P.B_Cu, 0.5, pts)
        for t in list(b.GetTracks()):
            if t.Type() == P.PCB_VIA_T or t.GetLayer() not in (P.B_Cu, P.In5_Cu):
                continue
            p, q = at(t.GetStart()), at(t.GetEnd())
            if t.GetLayer() == P.In5_Cu:
                if t.GetNetname() == "VPP" and any(x in OLD_FEED for x in (p, q)) and p not in FEED[1][1][:2] and q not in FEED[1][1][:2]:
                    b.Delete(t)
                continue
            box = all(VREF_BOX[0] <= x <= VREF_BOX[2] and VREF_BOX[1] <= y <= VREF_BOX[3] for x, y in (p, q))
            if (t.GetNetname() == "VPP" and OLD_VPP(p, q)) or (t.GetNetname() == "VREFCA" and box and VREF[0] not in (p, q)) or (
                    t.GetNetname() == "VREFCA" and box and VREF[0] in (p, q) and min(p[0], q[0]) < 58.3):
                b.Delete(t)
        lay(b, "VREFCA", P.B_Cu, 0.1, VREF)
    dips = straight(b, ("VPP", "VREFCA"))
    mm = widen.widen(b, {"VPP": (0.1, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5)})["VPP"]
    label.put(b, LINES)
    P.ZONE_FILLER(b).Fill(b.Zones())
    P.SaveBoard(path, b)
    tidy.main(path, path, only=set(STEPS), budget=0.25)
    if keep is not None:                    # SaveBoard rewrites the project settings
        open(pro, "wb").write(keep)
    print("%d dips straight, CKE0 ring %s, VPP width mm: %s" % (dips, "out" if old else "already out", ", ".join("%.2f x %.0f" % (w, x) for w, x in sorted(mm.items()))))


if __name__ == "__main__":
    main(sys.argv[1])
