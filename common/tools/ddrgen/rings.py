"""Places where the copper of a net touches itself although the tracks are not joined there.

Two tracks of one net on one layer whose copper meets, while the way along the net between the two points is longer than
0.6 mm, form a closed ring or a doubled run. A channel model that takes such copper as a line in series gives a wrong
result, so the speed studies call `check` first. usage: rings.py <board.kicad_pcb>"""
import collections
import heapq
import math
import re
import sys

import pcbnew as P

M = 1e6
SUPPLY = re.compile(r"GND|VSS|VDD|VPP|VTT|VIN|VIO|SW[ABC]$|BOOT|.*VREF|$")


def _foot(p, a, c):
    dx, dy = c[0] - a[0], c[1] - a[1]
    n = dx * dx + dy * dy
    u = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return a[0] + u * dx, a[1] + u * dy


def _meet(a, c, e, f):
    """(distance, point on a-c, point on e-f) of two pieces."""
    u, v = (c[0] - a[0], c[1] - a[1]), (f[0] - e[0], f[1] - e[1])
    n = u[0] * v[1] - u[1] * v[0]
    if n:
        s = ((e[0] - a[0]) * v[1] - (e[1] - a[1]) * v[0]) / n
        t = ((e[0] - a[0]) * u[1] - (e[1] - a[1]) * u[0]) / n
        if 0 <= s <= 1 and 0 <= t <= 1:
            z = (a[0] + s * u[0], a[1] + s * u[1])
            return 0.0, z, z
    out = [(math.dist(p, _foot(p, e, f)), p, _foot(p, e, f)) for p in (a, c)]
    out += [(math.dist(p, _foot(p, a, c)), _foot(p, a, c), p) for p in (e, f)]
    return min(out)


def _graph(S, vias, pads):
    """Joints along the net: (layer, point), vias and pads as nodes. Returns the links and the points on each track."""
    adj, on = collections.defaultdict(list), []
    pts = collections.defaultdict(set)

    def link(a, b, mm):
        adj[a].append((b, mm))
        adj[b].append((a, mm))
    for lay, a, c, _h in S:
        pts[lay].update((a, c))
    for lay, a, c, _h in S:
        row = sorted({(math.dist(a, p), p) for p in pts[lay] | {v[:2] for v in vias} if math.dist(p, _foot(p, a, c)) < 0.002})
        on.append(row)
        for (u, p), (w, q) in zip(row, row[1:]):
            link((lay, p), (lay, q), w - u)
    for x, y, r in vias:                            # a track end inside the via pad is joined by it
        for lay in pts:
            for q in list(pts[lay]) + [(x, y)]:
                if (lay, q) in adj and math.dist(q, (x, y)) < r:
                    link((lay, q), ("via", x, y), 0.0)
    for j, p in enumerate(pads):
        for lay in pts:
            if p.IsOnLayer(lay):
                for q in pts[lay]:
                    if (lay, q) in adj and p.HitTest(P.VECTOR2I(int(q[0] * M), int(q[1] * M))):
                        link((lay, q), ("pad", j), 0.0)
    return adj, on


def _way(S, adj, on, i, z, j, w):
    """Length along the net from point z on track i to point w on track j."""
    lay = S[i][0]
    dist = {(lay, p): math.dist(p, z) for _u, p in on[i]}
    goal, best = {(lay, p): math.dist(p, w) for _u, p in on[j]}, 1e9
    n = 0
    heap = []
    for k, d in dist.items():
        n += 1
        heap.append((d, n, k))
    heapq.heapify(heap)
    while heap:
        d, _n, x = heapq.heappop(heap)
        if d > dist.get(x, 1e9) or d >= best:
            continue
        if x in goal:
            best = min(best, d + goal[x])
        for y, k in adj[x]:
            if d + k < min(dist.get(y, 1e9), 60.0):
                dist[y] = d + k
                n += 1
                heapq.heappush(heap, (d + k, n, y))
    return best


def rings(board, nets=None):
    """[(net, layer, x, y, mm of the ring)]: the longest ring of each net."""
    tracks, vias, pads = (collections.defaultdict(list) for _ in range(3))
    for t in board.GetTracks():
        n = t.GetNetname()
        if SUPPLY.match(n) or (nets is not None and n not in nets):
            continue
        if t.Type() == P.PCB_VIA_T:
            vias[n].append((t.GetPosition().x / M, t.GetPosition().y / M, t.GetWidth(P.F_Cu) / 2 / M))
        else:
            s, e = t.GetStart(), t.GetEnd()
            tracks[n].append((t.GetLayer(), (s.x / M, s.y / M), (e.x / M, e.y / M), t.GetWidth() / 2 / M))
    for f in board.GetFootprints():
        for p in f.Pads():
            pads[p.GetNetname()].append(p)
    found = []
    for n, S in tracks.items():
        adj, on = _graph(S, vias[n], pads[n])
        box = [(min(a[0], c[0]), min(a[1], c[1]), max(a[0], c[0]), max(a[1], c[1])) for _l, a, c, _h in S]
        worst = None
        for i in range(len(S)):
            for j in range(i + 1, len(S)):
                p, q = box[i], box[j]
                if S[i][0] != S[j][0] or p[0] - 0.3 > q[2] or q[0] - 0.3 > p[2] or p[1] - 0.3 > q[3] or q[1] - 0.3 > p[3]:
                    continue
                d, z, w = _meet(S[i][1], S[i][2], S[j][1], S[j][2])
                if d > S[i][3] + S[j][3] + 0.0005:
                    continue
                r = _way(S, adj, on, i, z, j, w)
                if r > max(0.6, 4 * d + 0.3) and (worst is None or r > worst[4]):
                    worst = (n, board.GetLayerName(S[i][0]), round(z[0], 2), round(z[1], 2), r)
        if worst:
            found.append(worst)
    return sorted(found, key=lambda q: -q[4])


def check(board, nets=None):
    """Stop when a net touches itself: its channel model would be wrong."""
    bad = rings(board, nets)
    if bad:
        raise SystemExit("copper touches itself: " + ", ".join("%s on %s at (%s, %s)" % q[:4] for q in bad))


if __name__ == "__main__":
    out = rings(P.LoadBoard(sys.argv[1]))
    for q in out:
        print("%s on %s at (%s, %s): " % q[:4] + ("open joint" if q[4] > 1e8 else "ring of %.2f mm" % q[4]))
    print("%d nets whose copper touches itself" % len(out))
    sys.exit(bool(out))
