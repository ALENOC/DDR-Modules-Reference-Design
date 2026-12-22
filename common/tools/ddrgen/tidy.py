"""Clean track geometry of a routed board, without a change of topology.

For every signal net only the copper on the way from the driver to a pad stays: tracks that fold back on
themselves, doubled copper, rings, loops and dead ends go. Each stretch between vias, pads and branches is then pulled
tight with straight and 45 degree pieces, one move at a time, each checked against all other copper. Data, strobe and
clock stretches may lose at most 0.25 mm (--budget sets the limit for the others), so length matching bumps stay.
usage: tidy.py <in.kicad_pcb> <out.kicad_pcb> [--only NET,NET] [--leave NET,NET]
The .kicad_pro and .kicad_dru files of the board have to be next to both boards, or the zones are filled without the rules."""
import argparse
import collections
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pcbnew as P  # noqa: E402
from ddrgen.si import nettree as T  # noqa: E402

M = 1e6
CELL = 0.5
SKIP = re.compile(r"GND|VDD|VPP|VTT|.*VREF|unconnected|$")
TUNED = re.compile(r"DQ|Y\d_|CK\d")
HOLE = 0.2              # mm, copper to drill
EPS = 0.0005


def pt_seg(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    u = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - a[0] - u * dx, p[1] - a[1] - u * dy)


def cross(a, b, c, d):
    o = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])      # noqa: E731
    return o(a, b, c) * o(a, b, d) < 0 and o(c, d, a) * o(c, d, b) < 0


def seg_seg(a, b, c, d):
    if cross(a, b, c, d):
        return 0.0
    return min(pt_seg(a, c, d), pt_seg(b, c, d), pt_seg(c, a, b), pt_seg(d, a, b))


class Space:
    """All copper of the board by layer in a grid of buckets."""

    def __init__(self, b):
        self.g = collections.defaultdict(dict)
        self.n = 0
        self.of = collections.defaultdict(list)
        cu = list(b.GetEnabledLayers().CuStack())
        own = lambda t: t.GetOwnClearance(P.F_Cu) / M          # noqa: E731  of the net class
        for t in b.GetTracks():
            nc = t.GetNetCode()
            if t.Type() == P.PCB_VIA_T:
                p = (t.GetPosition().x / M, t.GetPosition().y / M)
                for lay in cu:
                    self.add(lay, nc, p, p, t.GetWidth(P.F_Cu) / M / 2, False, own(t), t.GetDrillValue() / M / 2 + HOLE)
            else:
                s, e = t.GetStart(), t.GetEnd()
                self.add(t.GetLayer(), nc, (s.x / M, s.y / M), (e.x / M, e.y / M), t.GetWidth() / M / 2, True, own(t))
        for f in b.GetFootprints():
            for p in f.Pads():
                hole = p.GetDrillSize().x > 0
                for lay in cu:
                    if hole and not p.IsOnLayer(lay):
                        c = (p.GetPosition().x / M, p.GetPosition().y / M)
                        self.add(lay, -1, c, c, 0.0, False, 0.0, p.GetDrillSize().x / M / 2 + HOLE)
                    if not p.IsOnLayer(lay):
                        continue
                    poly = P.SHAPE_POLY_SET()
                    p.TransformShapeToPolygon(poly, lay, 0, 5000, P.ERROR_OUTSIDE)
                    o = poly.Outline(0)
                    pts = [(o.CPoint(i).x / M, o.CPoint(i).y / M) for i in range(o.PointCount())]
                    for a, c in zip(pts, pts[1:] + pts[:1]):
                        self.add(lay, p.GetNetCode(), a, c, 0.0, False, own(p))
        for d in b.GetDrawings():
            if d.GetLayer() == P.Edge_Cuts:
                s, e = d.GetStart(), d.GetEnd()
                for lay in cu:
                    self.add(lay, -1, (s.x / M, s.y / M), (e.x / M, e.y / M), 0.0, False, 0.25)

    @staticmethod
    def cells(a, b, m):
        for i in range(int((min(a[0], b[0]) - m) // CELL), int((max(a[0], b[0]) + m) // CELL) + 1):
            for j in range(int((min(a[1], b[1]) - m) // CELL), int((max(a[1], b[1]) + m) // CELL) + 1):
                yield i, j

    def add(self, lay, nc, a, b, rad, track, clear, hole=0.0):
        """rad: half width of the copper, clear: its clearance, hole: radius around the item that a foreign
        track may not enter in any case."""
        self.n += 1
        ks = [(lay, i, j) for i, j in self.cells(a, b, 0.0)]
        for k in ks:
            self.g[k][self.n] = (nc, a, b, rad, clear, hole)
        if track:
            self.of[nc].append((self.n, ks))

    def drop(self, nc):
        for n, ks in self.of.pop(nc, ()):
            for k in ks:
                self.g[k].pop(n, None)

    def free(self, lay, nc, a, b, hw, clear):
        for i, j in self.cells(a, b, hw + 0.6):
            for o in self.g.get((lay, i, j), {}).values():
                if o[0] != nc and seg_seg(a, b, o[1], o[2]) < max(o[3] + max(o[4], clear), o[5]) + hw + EPS:
                    return False
        return True


def length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def turn(a, b, c):
    """Angle between the pieces b-a and b-c, 180 for straight on."""
    u, v = (a[0] - b[0], a[1] - b[1]), (c[0] - b[0], c[1] - b[1])
    n = math.hypot(*u) * math.hypot(*v)
    return 180.0 if n == 0 else math.degrees(math.acos(max(-1.0, min(1.0, (u[0] * v[0] + u[1] * v[1]) / n))))


def clean(pts):
    """Drop repeated points and points in the middle of a straight run."""
    out = []
    for p in pts:
        if out and math.dist(out[-1], p) < 1e-5:
            continue
        while len(out) > 1 and turn(out[-2], out[-1], p) > 170 and pt_seg(out[-1], out[-2], p) < 0.00005:
            out.pop()
        while len(out) > 1 and turn(out[-2], out[-1], p) < 1.0:        # the track comes back over itself
            out.pop()
        if math.dist(out[-1], p) > 1e-5 if out else True:
            out.append(p)
    return out


def sharp(pts):
    return sum(turn(a, b, c) < 134 for a, b, c in zip(pts, pts[1:], pts[2:]))


def links(a, b):
    """Straight or 45 degree connections of two points, at most two pieces."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    d = min(abs(dx), abs(dy))
    if d < 1e-5 or abs(abs(dx) - abs(dy)) < 1e-5:
        return [[a, b]]
    sx, sy = math.copysign(d, dx), math.copysign(d, dy)
    return [[a, (a[0] + sx, a[1] + sy), b], [a, (b[0] - sx, b[1] - sy), b]]


def cost(pts):
    bends = sum((180 - turn(a, b, c)) / 45 for a, b, c in zip(pts, pts[1:], pts[2:]))
    return length(pts) + 0.03 * bends + 0.05 * len(pts) + 0.3 * sharp(pts)


def corner(a, b, c, d):
    """a, then the place where the lines a-b and c-d meet, then d; a corner of 90 degrees gets a 45 degree piece."""
    u, v = (b[0] - a[0], b[1] - a[1]), (d[0] - c[0], d[1] - c[1])
    n = u[0] * v[1] - u[1] * v[0]
    if abs(n) < 1e-9:
        return []
    f = ((c[0] - a[0]) * v[1] - (c[1] - a[1]) * v[0]) / n
    x = (a[0] + f * u[0], a[1] + f * u[1])
    p, q = math.dist(a, x), math.dist(x, d)
    if f <= 0 or (d[0] - x[0]) * v[0] + (d[1] - x[1]) * v[1] <= 0 or min(p, q) < 0.05 or turn(a, x, d) < 89:
        return []
    if turn(a, x, d) > 134:
        return [[a, x, d]]
    out = []
    for k in (0.3, 0.2, 0.12):
        if k < 0.7 * min(p, q):
            out.append([a, (x[0] + (a[0] - x[0]) * k / p, x[1] + (a[1] - x[1]) * k / p),
                        (x[0] + (d[0] - x[0]) * k / q, x[1] + (d[1] - x[1]) * k / q), d])
    return out


def tight(pts, ok, budget, span):
    """Pull a stretch tight. ok(a, b) tells whether a piece keeps its distances. Only parts of up to `span` mm are
    replaced, so that a long track of a pair does not move away from its partner."""
    pts = clean(pts)
    for _ in range(60):
        best = None
        n = len(pts)
        for i in range(n - 1):
            for j in range(min(n - 1, i + 24), i + 1, -1):
                old = length(pts[i:j + 1])
                if old > span:
                    continue
                bent = corner(pts[i], pts[i + 1], pts[j - 1], pts[j]) if i + 2 < j <= i + 9 else []
                for new in links(pts[i], pts[j]) + bent:
                    gain_l = old - length(new)
                    if gain_l < -1e-6 or gain_l > budget:
                        continue
                    lo, hi = max(0, i - 1), min(n, j + 2)
                    after = clean(pts[lo:i] + new + pts[j + 1:hi])
                    gain_l = max(gain_l, length(pts[lo:hi]) - length(after))     # a piece laid back over its neighbour is lost too
                    if gain_l > budget or sharp(after) > sharp(pts[lo:hi]):
                        continue
                    g = cost(pts[lo:hi]) - cost(after)
                    if g > 1e-4 and (best is None or g > best[0]) and all(ok(a, b) for a, b in zip(new, new[1:])):
                        best = (g, i, j, new, gain_l)
        # cut a corner of 90 degrees or less
        for i in range(1, n - 1):
            if best is None and turn(pts[i - 1], pts[i], pts[i + 1]) < 91:
                a, b, c = pts[i - 1:i + 2]
                for k in (0.3, 0.2, 0.12, 0.07):
                    k = min(k, math.dist(a, b) * 0.6, math.dist(b, c) * 0.6)
                    if k < 0.03:
                        continue
                    p = (b[0] + (a[0] - b[0]) * k / math.dist(a, b), b[1] + (a[1] - b[1]) * k / math.dist(a, b))
                    q = (b[0] + (c[0] - b[0]) * k / math.dist(c, b), b[1] + (c[1] - b[1]) * k / math.dist(c, b))
                    if 2 * k - math.dist(p, q) <= max(budget, 0.3 if turn(a, b, c) < 89 else 0.08) and ok(p, q):
                        best = (0, i - 1, i + 1, [a, p, q, c], 2 * k - math.dist(p, q))
                        break
        if best is None:
            break
        _g, i, j, new, gain_l = best
        pts = clean(pts[:i] + new + pts[j + 1:])
        budget -= max(0.0, gain_l)
    return pts


def stretches(tree):
    """([(layer name, width, [points])], {via positions}) of the copper that leads to a pad."""
    parent = {v: (u, lab) for u, es in tree["edges"].items() for v, lab, _mm in es}
    kids = collections.defaultdict(list)
    seen = {tree["root"]}
    for nd in tree["pads"].values():
        while nd not in seen:
            seen.add(nd)
            u, lab = parent[nd]
            kids[u].append((nd, lab))
            nd = u
    out, vias, fixed = [], set(), set()
    xy = lambda nd: (nd[1] / M, nd[2] / M)                                 # noqa: E731
    stack = [tree["root"]]
    while stack:
        u = stack.pop()
        if u[0] == "via" and kids[u]:
            vias.add(u[1])
        if u[0] not in ("via", "pad") and (len(kids[u]) != 1 or kids[u][0][1] is None):
            fixed.add((u[0], xy(u)))                                         # a via, a pad or a branch hangs here
        for v, lab in kids[u]:
            if lab is None:
                stack.append(v)
                if u[0] not in ("via", "pad") and v[0] not in ("via", "pad") and u[0] == v[0]:
                    out.append((u[0], None, [xy(u), xy(v)]))               # ends that only touch
                continue
            pts, w = [xy(u), xy(v)], lab
            while len(kids[v]) == 1 and kids[v][0][1] == w:
                v = kids[v][0][0]
                pts.append(xy(v))
            out.append((u[0], w, pts))
            stack.append(v)
    return out, vias, fixed


def join(st, fits, fixed):
    """Join stretches of nearly the same width that meet in a plain point; the longer one sets the width."""
    st = [[lay, float(lab.split("@")[1]) if lab else None, pts] for lay, lab, pts in st]
    ends = collections.Counter((s[0], p) for s in st for p in (s[2][0], s[2][-1]))
    for s in list(st):
        for t in st:
            if t is s or s[0] != t[0] or s[2][-1] != t[2][0] or ends[s[0], s[2][-1]] != 2 or (s[0], s[2][-1]) in fixed:
                continue
            wide = [q[1] for q in (s, t) if q[1]]
            if len(wide) == 2 and (abs(wide[0] - wide[1]) > 0.021 or min(length(s[2]), length(t[2])) > 1.5):
                continue
            pts = s[2] + t[2][1:]
            order = [max((s, t), key=lambda q: length(q[2]) if q[1] else -1)[1], min(wide)] if wide else [None]
            w = next((x for x in order if x is None or fits(s[0], pts, x)), None)
            if wide and w is None:
                continue
            t[:] = [s[0], w, pts]
            st.remove(s)
            break
    return st


def enter(pts, c, rad, ok):
    """End of a stretch at the via centre c: go in where the track first reaches the pad of the via, not after a turn
    behind it. The copper touches there anyway, so the electrical length stays."""
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        n = math.dist(a, b)
        d = pt_seg(c, a, b)
        if n < 1e-6 or d > rad - 0.01 or math.dist(b, c) < 1e-6:
            continue
        u = ((b[0] - a[0]) / n, (b[1] - a[1]) / n)
        foot = max(0.0, min(n, (c[0] - a[0]) * u[0] + (c[1] - a[1]) * u[1]))
        if length([(a[0] + u[0] * foot, a[1] + u[1] * foot)] + pts[i + 1:]) < d + 0.08:
            return pts                                          # already the short way in
        for back in (d, d / 2, 0.0):
            t = foot - back
            if t < 0:
                continue
            q = (a[0] + u[0] * t, a[1] + u[1] * t)
            if ok(a, q) and ok(q, c):
                return pts[:i + 1] + [q, c]
    return pts


def stop(pts, inside):
    """End of a stretch in a pad: stop at the first point well inside it."""
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        n = max(1, int(math.dist(a, b) / 0.02))
        for k in range(1, n + 1):
            q = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if inside(q):
                rest = length([q] + pts[i + 1:])
                return pts[:i + 1] + [q] if rest > 0.15 + math.dist(q, pts[-1]) else pts
    return pts


def back(pts, d):
    """The stretch without its last d mm."""
    pts = list(pts)
    while len(pts) > 1:
        n = math.dist(pts[-2], pts[-1])
        if n > d + 1e-6:
            f = d / n
            pts[-1] = (pts[-1][0] + (pts[-2][0] - pts[-1][0]) * f, pts[-1][1] + (pts[-2][1] - pts[-1][1]) * f)
            return pts
        d -= n
        pts.pop()
    return pts


def weld(new, fixed, fits):
    """Where two stretches of different width meet in a plain point, draw the joint again within 0.9 mm."""
    new = [x for x in new if len(x[2]) > 1]
    ends = collections.Counter((s[0], e) for s in new for e in (s[2][0], s[2][-1]))
    for s in new:
        for t in new:
            if s is t or s[0] != t[0] or s[1] == t[1]:
                continue
            for a in (False, True):
                for c in (False, True):
                    A = s[2][::-1] if a else s[2]
                    B = t[2] if not c else t[2][::-1]
                    if A[-1] != B[0] or ends[s[0], A[-1]] != 2 or (s[0], A[-1]) in fixed or s[1] > t[1]:
                        continue
                    whole = A + B[1:]
                    if sharp(whole[max(0, len(A) - 3):len(A) + 3]) == 0 and cost(clean(whole)) >= cost(whole) - 1e-6 and \
                            min(math.dist(p, q) for p, q in zip(whole, whole[1:])) > 0.13:
                        continue
                    best = None
                    cuts = [0.06 * k for k in range(16)]
                    for x in cuts:
                        P1 = back(A, x)
                        for y in cuts:
                            P2 = back(B[::-1], y)[::-1]
                            if len(P1) < 2 or len(P2) < 2:
                                continue
                            for way in links(P1[-1], P2[0]):
                                full = clean(P1 + way[1:] + P2[1:])
                                k = cost(full[-0:])
                                if (best is None or k < best[0] - 1e-6) and length(whole) - length(full) < 0.45 and all(
                                        fits(s[0], p, q, s[1]) for p, q in zip(way, way[1:])):
                                    best = (k, P1 + way[1:], P2)
                    if best and best[0] < cost(clean(whole)) - 1e-6:
                        s[2] = clean(best[1])[::-1] if a else clean(best[1])
                        t[2] = clean(best[2]) if not c else clean(best[2])[::-1]
                        ends = collections.Counter((z[0], e) for z in new for e in (z[2][0], z[2][-1]))
    return new


def short_way(new, vias, fits):
    """A via that hangs on a branch although another track of the net already runs over its pad: connect it there."""
    new = [x for x in new if len(x[2]) > 1]
    for c, rad in vias:
        for s in list(new):
            if length(s[2]) > 1.3 or min(math.dist(s[2][0], c), math.dist(s[2][-1], c)) > 1e-5:
                continue
            far = s[2][-1] if math.dist(s[2][0], c) < 1e-5 else s[2][0]
            for t in new:
                if t is s or t[0] != s[0] or min(math.dist(t[2][0], c), math.dist(t[2][-1], c)) < 1e-5:
                    continue
                if min(pt_seg(far, a, b) for a, b in zip(t[2], t[2][1:])) > 0.02:
                    continue
                hit = None
                for i, (a, b) in enumerate(zip(t[2], t[2][1:])):
                    d, n = pt_seg(c, a, b), math.dist(a, b)
                    if n < 1e-6 or d > rad - 0.01:
                        continue
                    u = ((b[0] - a[0]) / n, (b[1] - a[1]) / n)
                    f = (c[0] - a[0]) * u[0] + (c[1] - a[1]) * u[1]
                    for g in (f - d, f + d, f):
                        q = (a[0] + u[0] * g, a[1] + u[1] * g)
                        if 0 <= g <= n and fits(s[0], q, c, s[1]):
                            hit = (i, q)
                            break
                    if hit:
                        break
                if hit and math.dist(hit[1], c) < length(s[2]) - 0.1:
                    i, q = hit
                    new = [x for x in new if x is not s and x is not t]
                    new += [[t[0], t[1], clean(t[2][:i + 1] + [q])], [t[0], t[1], clean([q] + t[2][i + 1:])], [s[0], s[1], [q, c]]]
                    break
    return [x for x in new if len(x[2]) > 1]


def meet(a, b, c, d):
    """(distance, point on a-b, point on c-d) where two pieces come closest."""
    if cross(a, b, c, d):
        n = (b[0] - a[0]) * (d[1] - c[1]) - (b[1] - a[1]) * (d[0] - c[0])
        u = ((c[0] - a[0]) * (d[1] - c[1]) - (c[1] - a[1]) * (d[0] - c[0])) / n
        p = (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]))
        return 0.0, p, p

    def foot(p, s, e):
        dx, dy = e[0] - s[0], e[1] - s[1]
        n = dx * dx + dy * dy
        u = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - s[0]) * dx + (p[1] - s[1]) * dy) / n))
        return s[0] + u * dx, s[1] + u * dy
    out = [(math.dist(p, foot(p, c, d)), p, foot(p, c, d)) for p in (a, b)]
    out += [(math.dist(p, foot(p, a, b)), foot(p, a, b), p) for p in (c, d)]
    return min(out)


def unring(pts, w, fits):
    """A stretch that comes back and touches itself is a closed ring of copper: leave the ring out."""
    pts = clean(pts)
    for _ in range(20):
        best = None
        for i in range(len(pts) - 1):
            for j in range(i + 2, len(pts) - 1):
                d, p, q = meet(pts[i], pts[i + 1], pts[j], pts[j + 1])
                if d > w + 0.02:
                    continue
                way = math.dist(p, pts[i + 1]) + length(pts[i + 1:j + 1]) + math.dist(pts[j], q)
                if way > max(0.6, 4 * d + 0.3) and (best is None or way > best[0]):
                    for x in links(p, q) if d > 1e-5 else [[p]]:
                        if all(fits(a, c) for a, c in zip(x, x[1:])):
                            best = (way, i, j, x)
                            break
        if best is None:
            return pts
        _w, i, j, x = best
        pts = clean(pts[:i + 1] + x + pts[j + 1:])
    return pts


def peel(new):
    """Where two stretches leave one point on top of each other, the common part becomes one track."""
    new = [[lay, w, list(pts)] for lay, w, pts in new if len(pts) > 1]
    for _ in range(400):
        at = collections.defaultdict(list)
        for s in new:
            at[s[0], s[1], s[2][0]].append((s, 0))
            at[s[0], s[1], s[2][-1]].append((s, -1))
        hit = None
        for (lay, w, p), es in at.items():
            for i in range(len(es)):
                for j in range(i + 1, len(es)):
                    (s, a), (t, c) = es[i], es[j]
                    if s is t:
                        continue
                    u, v = s[2][1 if a == 0 else -2], t[2][1 if c == 0 else -2]
                    if turn(u, p, v) < 0.5:
                        hit = (lay, w, p, s, a, u, t, c, v)
                        break
                if hit:
                    break
            if hit:
                break
        if hit is None:
            return new
        lay, w, p, s, a, u, t, c, v = hit
        q = u if math.dist(p, u) <= math.dist(p, v) else v
        for x, e, o in ((s, a, u), (t, c, v)):
            x[2][0 if e == 0 else -1] = q
            if math.dist(o, q) < 1e-4:
                x[2].pop(0 if e == 0 else -1)
        new = [x for x in new if len(x[2]) > 1]
        new.append([lay, w, [p, q]])
    return new


def joined(new, vias, pads):
    """True when the pieces, vias and pads of a net are one connected body of copper."""
    items = [("t", lay, a, c, w) for lay, w, pts in new for a, c in zip(pts, pts[1:])] + [("v", v) for v in vias] + [("p", q) for q in pads]
    up = list(range(len(items)))

    def find(i):
        while up[i] != i:
            up[i] = up[up[i]]
            i = up[i]
        return i

    def touch(x, y):
        if x[0] == "t" and y[0] == "t":
            return x[1] == y[1] and seg_seg(x[2], x[3], y[2], y[3]) < 0.4 * (x[4] + y[4])
        if x[0] == "t":
            if y[0] == "v":
                return pt_seg(y[1], x[2], x[3]) < 0.13
            n = max(1, int(math.dist(x[2], x[3]) / 0.1))
            way = [(x[2][0] + (x[3][0] - x[2][0]) * k / n, x[2][1] + (x[3][1] - x[2][1]) * k / n) for k in range(n + 1)]
            return y[1].IsOnLayer(x[1]) and any(y[1].HitTest(P.VECTOR2I(int(e[0] * M), int(e[1] * M))) for e in way)
        if x[0] == "v" and y[0] == "p":
            return y[1].HitTest(P.VECTOR2I(int(x[1][0] * M), int(x[1][1] * M)))
        return False
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            if find(i) != find(j) and touch(items[i], items[j]):
                up[find(i)] = find(j)
    return len({find(i) for i in range(len(items))}) == 1


def main(src, dst, leave=(), only=(), budget=1.5, chains=None):
    if not os.path.exists(os.path.splitext(src)[0] + ".kicad_dru"):
        raise SystemExit("no .kicad_dru next to %s: the zones would be filled without the custom rules" % src)
    b = P.LoadBoard(src)
    sp = Space(b)
    refs, padof = collections.defaultdict(list), collections.defaultdict(list)
    for f in b.GetFootprints():
        for p in f.Pads():
            refs[p.GetNetname()].append(f.GetReference())
            padof[p.GetNetname()].append(p)
    tracks = collections.defaultdict(list)
    for t in b.GetTracks():
        tracks[t.GetNetname()].append(t)
    n0 = sum(len(v) for v in tracks.values())
    done = skipped = bad = careful = 0
    saved = 0.0
    for net in sorted(tracks):
        r = refs[net]
        if SKIP.match(net) or net in leave or (only and net not in only) or len(set(r)) != len(r) or len(r) < 2:
            continue
        root = "U1" if "U1" in r and not net.startswith("D") else "J1" if "J1" in r else sorted(r)[0]
        order = (chains or {}).get(net)
        if order and (set(order) != set(r) or order[0] != root):
            raise SystemExit("%s: the chain does not list the parts of the net" % net)
        tree = T.extract(b, net, root, chain=order)
        if tree["missing"]:
            skipped += 1
            continue
        st0, used, fixed = stretches(tree)
        nc = tracks[net][0].GetNetCode()
        keep = [t for t in tracks[net] if t.Type() == P.PCB_VIA_T]
        widths = [t.GetWidth() for t in tracks[net] if t.Type() != P.PCB_VIA_T]
        cl = tracks[net][0].GetOwnClearance(P.F_Cu) / M
        sp.drop(nc)
        for level in range(3):                  # full clean-up, or a more careful one when a pad would come loose
            new = []
            gain, near = 0.0, 0
            st = join(st0, lambda lay, pts, w: all(sp.free(lay, nc, a, c, w / 2, cl) for a, c in zip(pts, pts[1:])), fixed)
            for lay, w, pts in st:
                w = w or min(widths) / M
                if level < 2:
                    pts = unring(pts, w, lambda a, c, lay=lay, w=w: sp.free(lay, nc, a, c, w / 2 - 0.0005, cl))
                for i in (0, -1):                                   # end on the via centre
                    for v in keep:
                        c = (v.GetPosition().x / M, v.GetPosition().y / M)
                        if 1e-5 < math.dist(c, pts[i]) <= 0.12:       # one more point, so that no long piece tilts
                            pts = [c] + pts if i == 0 else pts + [c]
                for i in (0, -1):                                   # well inside the pad, not on its rim
                    for q in padof[net]:
                        e = P.VECTOR2I(int(pts[i][0] * M), int(pts[i][1] * M))
                        if not q.IsOnLayer(lay) or not q.HitTest(e, 60000):
                            continue
                        bb = q.GetBoundingBox()
                        m = min(0.12, bb.GetWidth() / M / 2, bb.GetHeight() / M / 2)
                        p = (min(max(pts[i][0], bb.GetLeft() / M + m), bb.GetRight() / M - m),
                             min(max(pts[i][1], bb.GetTop() / M + m), bb.GetBottom() / M - m))
                        if 1e-5 < math.dist(p, pts[i]):
                            pts = [p] + pts if i == 0 else pts + [p]
                fits = lambda a, c, lay=lay, w=w: sp.free(lay, nc, a, c, w / 2 - 0.002, cl)          # noqa: E731
                for turned in (False, True) if level < 2 else ():
                    pts = pts[::-1] if turned else pts
                    for v in keep:
                        c = (v.GetPosition().x / M, v.GetPosition().y / M)
                        if math.dist(c, pts[-1]) < 1e-5:
                            pts = enter(pts, c, v.GetWidth(lay) / M / 2, fits)
                    for q in padof[net]:
                        e = P.VECTOR2I(int(pts[-1][0] * M), int(pts[-1][1] * M))
                        if q.IsOnLayer(lay) and q.HitTest(e) and not any(math.dist(pts[-1], h) < 1e-5 for h in (
                                (v.GetPosition().x / M, v.GetPosition().y / M) for v in keep)):
                            pts = stop(pts, lambda x, q=q: q.HitTest(P.VECTOR2I(int(x[0] * M), int(x[1] * M)), -100000))
                    pts = pts[::-1] if turned else pts
                step = [pts[0]]
                for n, q in enumerate(pts[1:], 1):                  # a tilted piece becomes straight plus 45 degrees
                    way = [x for hw in (w / 2, w / 2 - 0.002) for x in links(step[-1], q)
                           if all(sp.free(lay, nc, a, c, hw, cl) for a, c in zip(x, x[1:]))]
                    if way:                                         # the elbow that turns least against its neighbours
                        way = min(way, key=lambda x: (cost(clean(step[-2:-1] + x + pts[n + 1:n + 2])), x))
                    step += way[1:] if way else [q]
                pts = step
                old = length(pts)
                pts = tight(pts, lambda a, c, lay=lay, w=w: sp.free(lay, nc, a, c, w / 2, cl), min(0.25, budget) if TUNED.match(net) else budget,
                            2.0 if TUNED.match(net) else 1e9)
                gain += old - length(pts)
                near += sum(not sp.free(lay, nc, a, c, w / 2 - 0.0005, cl) for a, c in zip(pts, pts[1:]))
                new.append((lay, w, pts))
            if level < 2:
                new = weld([[lay, w, pts] for lay, w, pts in new], fixed,
                           lambda lay, a, c, w: sp.free(lay, nc, a, c, w / 2 - 0.0005, cl))
            if level < 1:
                new = short_way(new, [((v.GetPosition().x / M, v.GetPosition().y / M), v.GetWidth(P.F_Cu) / M / 2) for v in keep],
                                lambda lay, a, c, w: sp.free(lay, nc, a, c, w / 2 - 0.0005, cl))
                new = peel(new)
            hold = {(x / M, y / M) for x, y in used}
            while level < 1:                        # a tail that only led to the old branching point is not needed any more
                deg = collections.Counter((x[0], e) for x in new for e in (x[2][0], x[2][-1]))
                loose = [x for x in new if any(deg[x[0], e] == 1 and all(math.dist(e, h) > 0.1 for h in hold) and
                         not any(q.IsOnLayer(x[0]) and q.HitTest(P.VECTOR2I(int(e[0] * M), int(e[1] * M)), 60000) for q in padof[net]) and
                         not any(y is not x and y[0] == x[0] and any(pt_seg(e, a, c) < 0.03 for a, c in zip(y[2], y[2][1:])) for y in new)
                         for e in (x[2][0], x[2][-1])) and length(x[2]) < 1.5]
                if not loose:
                    break
                new = [x for x in new if x not in loose]
            if joined([(x[0], x[1], x[2]) for x in new], hold, padof[net]):
                break
        else:
            for t in tracks[net]:
                if t.Type() != P.PCB_VIA_T:
                    s, e = t.GetStart(), t.GetEnd()
                    sp.add(t.GetLayer(), nc, (s.x / M, s.y / M), (e.x / M, e.y / M), t.GetWidth() / M / 2, True, cl)
            print("%s stays as it was" % net, flush=True)
            skipped += 1
            continue
        careful += level > 0
        saved += gain
        bad += near
        for t in tracks[net]:
            if t.Type() != P.PCB_VIA_T or (t.GetPosition().x, t.GetPosition().y) not in used:
                b.Delete(t)
        twice = set()
        for lay, w, pts in new:
            for a, c in zip(pts, pts[1:]):
                k = (lay, tuple(sorted((a, c))))
                if k in twice:
                    continue
                twice.add(k)
                t = P.PCB_TRACK(b)
                t.SetStart(P.VECTOR2I(int(round(a[0] * M)), int(round(a[1] * M))))
                t.SetEnd(P.VECTOR2I(int(round(c[0] * M)), int(round(c[1] * M))))
                if t.GetLength() < 1000:
                    continue
                t.SetLayer(lay)
                t.SetWidth(int(round(w * M)))
                t.SetNetCode(nc)
                b.Add(t)
                sp.add(lay, nc, a, c, w / 2, True, cl)
        done += 1
        if done % 50 == 0:
            print("%d nets" % done, flush=True)
    pro = os.path.splitext(dst)[0] + ".kicad_pro"
    text = open(pro, "rb").read() if os.path.exists(pro) else None
    P.ZONE_FILLER(b).Fill(b.Zones())
    P.SaveBoard(dst, b)
    if text is not None:
        open(pro, "wb").write(text)
    print("%d nets tidied, %d left alone, items %d -> %d, %.1f mm less copper, %d nets with care, %d pieces too close" % (
        done, skipped, n0, len(b.GetTracks()), saved, careful, bad), flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--only", default="")
    ap.add_argument("--leave", default="")
    ap.add_argument("--budget", type=float, default=1.5, help="mm a stretch may get shorter, 0.25 at most for data and clocks")
    ap.add_argument("--chains", help="JSON {net/side: [ref|ball, ...]}: fly-by nets keep this order of parts")
    a = ap.parse_args()
    order = {k.split("/")[0]: [x.split("|")[0] for x in v] for k, v in json.load(open(a.chains)).items()} if a.chains else None
    main(a.src, a.dst, set(filter(None, a.leave.split(","))), set(filter(None, a.only.split(","))), a.budget, order)
