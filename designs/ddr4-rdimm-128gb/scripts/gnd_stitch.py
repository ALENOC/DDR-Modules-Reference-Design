"""Return path vias for si_audit check 2: every signal layer change between a
GND referenced layer pair (F/In2 with In6/In8) gets a GND through via within
1.0 mm when there is room for one.

Post-route pass on the finished board. For each offending signal via, GND via
sites are tried on rings of growing radius around it (0.45 to 0.95 mm, every
15 degrees, on a 0.025 mm grid); the first site that keeps every rule of the
board wins:
  * through via 0.3 mm pad, 0.15 mm drill (the board via);
  * hole clearance 0.2 mm and copper clearance 0.1 mm to other nets;
  * hole to hole 0.25 mm to every via;
  * pads kept 0.275 mm from the hole centre ring (rectangle distance);
  * 0.4 mm inside the card outline, above the finger band (VIA_Y_MAX).
One new via serves every offending change within 1.0 mm of it. The zones are
refilled before the board is saved.

Usage: gnd_stitch.py <board.kicad_pcb> [--dry]"""
import math
import os
import sys

import numpy as np
import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_pcb  # noqa: E402
import route as R  # noqa: E402
import si_audit as SA  # noqa: E402

NM = 1e6
VIA_D, VIA_DRILL = 0.3, 0.15
RADII = (0.45, 0.55, 0.65, 0.75, 0.85, 0.95)
ANGLES = range(0, 360, 15)
SNAP = 0.025
REACH = 1.0          # si_audit check 2 radius
EPS = 0.005          # margin on every rule distance
CELL = 1.0


def bad_changes(path):
    """Offending GND-GND layer changes of si_audit check 2, card mm."""
    b = SA.Board(path)
    ends = {}
    for lay in SA.SIG:
        T = b.tracks[lay]
        for i in range(len(T["xy"])):
            n = T["net"][i]
            if not SA.is_signal(n):
                continue
            x1, y1, x2, y2 = T["xy"][i, :4]
            ends.setdefault(n, []).append((lay, x1, y1, x2, y2))
    order = {n: i for i, n in enumerate(SA.SIG)}
    gnd = [(v[0], v[1]) for v in b.vias if v[4] == "GND"]
    out = []
    for (x, y, d, drill, net) in b.vias:
        if not SA.is_signal(net) or net not in ends:
            continue
        rad = d / 2 + 0.06
        layers = sorted({lay for lay, x1, y1, x2, y2 in ends[net]
                         if min(math.hypot(x1 - x, y1 - y), math.hypot(x2 - x, y2 - y)) <= rad},
                        key=order.get)
        for la, lb in zip(layers, layers[1:]):
            ra, rb = SA.REF[la], SA.REF[lb]
            if ra != rb and ra in ("In1.Cu", "In3.Cu", "In8.Cu", "In10.Cu") and rb in ("In1.Cu", "In3.Cu", "In8.Cu", "In10.Cu"):
                if not gnd or min(math.hypot(gx - x, gy - y) for gx, gy in gnd) > REACH:
                    out.append((net, x, y))
                break
    return out


class Copper:
    """Every copper item of the board in a 1 mm bucket grid, board mm."""

    def __init__(self, b):
        self.segs = {}       # cell -> [(a, c, half width, net)]
        self.vias = {}       # cell -> [(p, pad r, drill r, net)]
        self.pads = {}       # cell -> [(cx, cy, hx, hy, net)]
        for t in b.GetTracks():
            if t.Type() == P.PCB_VIA_T:
                p = (t.GetPosition().x / NM, t.GetPosition().y / NM)
                self._put(self.vias, p, p, 0, (p, t.GetWidth(P.F_Cu) / NM / 2,
                                                t.GetDrillValue() / NM / 2, t.GetNetname()))
            elif t.Type() == P.PCB_TRACE_T:
                a = (t.GetStart().x / NM, t.GetStart().y / NM)
                c = (t.GetEnd().x / NM, t.GetEnd().y / NM)
                hw = t.GetWidth() / NM / 2
                self._put(self.segs, a, c, hw, (a, c, hw, t.GetNetname()))
        for fp in b.Footprints():
            for pad in fp.Pads():
                bb = pad.GetBoundingBox()
                cx, cy = bb.GetCenter().x / NM, bb.GetCenter().y / NM
                hx, hy = bb.GetWidth() / NM / 2, bb.GetHeight() / NM / 2
                self._put(self.pads, (cx - hx, cy - hy), (cx + hx, cy + hy), 0,
                          (cx, cy, hx, hy, pad.GetNetname()))

    @staticmethod
    def _cells(a, c, m):
        for i in range(int(math.floor((min(a[0], c[0]) - m) / CELL)), int(math.floor((max(a[0], c[0]) + m) / CELL)) + 1):
            for j in range(int(math.floor((min(a[1], c[1]) - m) / CELL)), int(math.floor((max(a[1], c[1]) + m) / CELL)) + 1):
                yield i, j

    def _put(self, d, a, c, m, item):
        for k in self._cells(a, c, m):
            d.setdefault(k, []).append(item)

    def near(self, d, p):
        seen = set()
        for k in self._cells(p, p, 1.0):
            for it in d.get(k, ()):
                if id(it) not in seen:
                    seen.add(id(it))
                    yield it

    def via_ok(self, p):
        rp, rd = VIA_D / 2, VIA_DRILL / 2
        for a, c, hw, net in self.near(self.segs, p):
            if net == "GND":
                continue
            # copper 0.1 to the pad, hole 0.2 to the drill
            need = max(rp + 0.1, rd + 0.2) + hw + EPS
            if R_seg_pt(p, a, c) < need:
                return False
        for q, r2, d2, net in self.near(self.vias, p):
            dist = math.hypot(p[0] - q[0], p[1] - q[1])
            need = rd + 0.25 + d2                    # hole to hole
            if net != "GND":
                need = max(need, rp + 0.1 + r2, rd + 0.2 + r2, d2 + 0.2 + rp)
            if dist < need + EPS:
                return False
        for cx, cy, hx, hy, net in self.near(self.pads, p):
            dx = max(abs(p[0] - cx) - hx, 0.0)
            dy = max(abs(p[1] - cy) - hy, 0.0)
            need = max(rp + 0.1, rd + 0.2)
            if math.hypot(dx, dy) < need + EPS:
                return False
        return True

    def add_via(self, p, net="GND"):
        self._put(self.vias, p, p, 0, (p, VIA_D / 2, VIA_DRILL / 2, net))


def R_seg_pt(p, a, c):
    dx, dy = c[0] - a[0], c[1] - a[1]
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


def inside_card(p, poly):
    """At least 0.4 mm inside the card outline and above the finger band."""
    x, y = p[0] - R.OX, p[1] - R.OY
    if y > gen_pcb.VIA_Y_MAX:
        return False
    inside = False
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > p[1]) != (y2 > p[1]) and p[0] < x1 + (p[1] - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    if not inside:
        return False
    return min(R_seg_pt(p, poly[i], poly[(i + 1) % n]) for i in range(n)) >= VIA_D / 2 + 0.25 + EPS


def main(path, dry=False):
    bad = bad_changes(path)
    b = P.LoadBoard(path)
    cu = Copper(b)
    poly = R.card_outline()
    gnd_net = b.FindNet("GND")
    placed = []
    fixed = skipped = 0
    for net, x, y in bad:
        s = (x + R.OX, y + R.OY)
        if any(math.hypot(s[0] - q[0], s[1] - q[1]) <= REACH - EPS for q in placed):
            fixed += 1
            continue
        site = None
        for r in RADII:
            for ang in ANGLES:
                q = (round((s[0] + r * math.cos(math.radians(ang))) / SNAP) * SNAP,
                     round((s[1] + r * math.sin(math.radians(ang))) / SNAP) * SNAP)
                if math.hypot(q[0] - s[0], q[1] - s[1]) > REACH - EPS:
                    continue
                if inside_card(q, poly) and cu.via_ok(q):
                    site = q
                    break
            if site:
                break
        if site is None:
            skipped += 1
            print("gnd stitch %s at (%.3f, %.3f): no room" % (net, x, y), flush=True)
            continue
        cu.add_via(site)
        placed.append(site)
        fixed += 1
        if not dry:
            v = P.PCB_VIA(b)
            v.SetPosition(P.VECTOR2I(int(round(site[0] * NM)), int(round(site[1] * NM))))
            v.SetWidth(int(round(VIA_D * NM)))
            v.SetDrill(int(round(VIA_DRILL * NM)))
            v.SetNet(gnd_net)
            b.Add(v)
    print("gnd stitch: %d offending changes, %d covered, %d new GND vias, %d without room"
          % (len(bad), fixed, len(placed), skipped), flush=True)
    if not dry and placed:
        P.ZONE_FILLER(b).Fill(b.Zones())
        P.SaveBoard(path, b)
    return placed


if __name__ == "__main__":
    main(sys.argv[1], "--dry" in sys.argv)
