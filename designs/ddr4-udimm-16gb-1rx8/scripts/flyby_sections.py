"""Fly-by section geometry read from the routed board.

Writes docs/flyby-sections.json for si_flyby.py: for every fly-by net the
copper path between consecutive chain nodes (contact, the fan-out via of each
DRAM in fly-by order, the termination pad) as runs of [layer, length mm] with
a ["via", 0] entry at every layer change. The geometry comes from the board
itself, so the command/address rebuild and track cleanup after route.py are included.

A node that does not sit on the path between its neighbours hangs on a stub:
the path to the next node runs back over copper that the previous segment
already used. That copper is taken out of both segments and written under
"stubs" (node index -> runs from the junction on the chain to the DRAM), the
form the fly-by model in ddrgen.si.flyby takes.

usage: flyby_sections.py [BOARD] [OUT_JSON]
"""

import heapq
import json
import math
import os
import sys

import pcbnew as P

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
from ddrgen import rings
import gen_pcb  # noqa: E402

LAYERS = {P.F_Cu: "F.Cu", P.In2_Cu: "In2.Cu", P.In4_Cu: "In4.Cu", P.In5_Cu: "In5.Cu", P.B_Cu: "B.Cu"}
TOL = 1000          # nm: a point on a track body closer than this splits the track
STUB_MIN = 0.5      # mm: shared copper shorter than this is the joint at a via rim
HW = 50000          # nm: half the narrowest track; an end this close to a via or pad touches it


def key(p):
    return (int(round(p[0] / 100)), int(round(p[1] / 100)))   # 0.1 um


def seg_t(p, a, b):
    """Projection parameter and distance of point p on segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    ll = dx * dx + dy * dy
    t = 0.0 if ll == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / ll))
    return t, math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


def net_graph(board, net):
    """Graph of one net's copper: nodes (layer name, point key) plus ("pad", ref,
    number); edges carry (length mm, layer name or None for a via or pad joint)."""
    tracks, vias, pads = [], [], []
    for t in board.GetTracks():
        if t.GetNetname() != net:
            continue
        if t.GetClass() == "PCB_VIA":
            p = t.GetPosition()
            vias.append(((p.x, p.y), t.GetWidth(P.F_Cu) / 2))
        elif t.GetLayer() in LAYERS:
            a, b = t.GetStart(), t.GetEnd()
            tracks.append((LAYERS[t.GetLayer()], (a.x, a.y), (b.x, b.y), t.GetWidth()))
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNetname() == net:
                pads.append((fp.GetReference(), pad.GetNumber(), pad))
    adj = {}

    def link(u, v, w, lay):
        if u == v:
            return
        adj.setdefault(u, []).append((v, w, lay))
        adj.setdefault(v, []).append((u, w, lay))
    # track ends per layer with the half width of the widest track ending there
    points = {}
    for lay, a, b, w in tracks:
        for p in (a, b):
            d = points.setdefault(lay, {})
            d[p] = max(d.get(p, 0), w / 2)
    for p, _ in vias:
        for lay in LAYERS.values():
            d = points.setdefault(lay, {})
            d.setdefault(p, 0)
    # copper joins where it overlaps, as in KiCad: an end touching a track body
    # splits that track at the foot point and joins it with a short link
    for lay, a, b, w in tracks:
        cuts = [(0.0, a), (1.0, b)]
        for p, hw in points.get(lay, {}).items():
            if p in (a, b):
                continue
            t, d = seg_t(p, a, b)
            if d <= w / 2 + hw:
                foot = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                cuts.append((t, foot))
                link((lay, key(foot)), (lay, key(p)), d / 1e6, lay)
        cuts.sort()
        for (t0, p0), (t1, p1) in zip(cuts, cuts[1:]):
            link((lay, key(p0)), (lay, key(p1)), math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / 1e6, lay)
    for p, r in vias:
        hub = ("via", key(p))
        for lay in LAYERS.values():
            for q, hw in points.get(lay, {}).items():
                if math.hypot(q[0] - p[0], q[1] - p[1]) <= r + max(hw, HW):
                    link(hub, (lay, key(q)), math.hypot(q[0] - p[0], q[1] - p[1]) / 1e6, None)
    for ref, num, pad in pads:
        hub = ("pad", ref, num)
        for lay, lid in ((n, l) for l, n in LAYERS.items()):
            if not pad.IsOnLayer(lid):
                continue
            for q, hw in points.get(lay, {}).items():
                if pad.HitTest(P.VECTOR2I(int(q[0]), int(q[1])), int(max(hw, HW))):
                    link(hub, (lay, key(q)), 0.0, None)
    return adj


def shortest(adj, src, dst, banned=()):
    dist, prev = {src: 0.0}, {}
    heap = [(0.0, 0, src)]
    n = 0
    while heap:
        d, _, u = heapq.heappop(heap)
        if u == dst:
            break
        if d > dist.get(u, 1e18):
            continue
        for v, w, lay in adj.get(u, []):
            if v in banned and v != dst:
                continue
            if d + w < dist.get(v, 1e18):
                dist[v] = d + w
                prev[v] = (u, w, lay)
                n += 1
                heapq.heappush(heap, (d + w, n, v))
    if dst not in dist:
        return None
    edges = []
    v = dst
    while v != src:
        u, w, lay = prev[v]
        edges.append((u, v, w, lay))
        v = u
    return list(reversed(edges))


def runs_of(edges):
    """[layer, mm] runs with ["via", 0] at each layer change along the path. A
    path that passes a via between copper on two layers changes layer there even
    without a track on the new layer (a via next to a pad)."""
    names = set(LAYERS.values())
    runs = []

    def enter(lay):
        if runs and runs[-1][0] == lay:
            return
        if runs:
            runs.append(["via", 0.0])
        runs.append([lay, 0.0])
    for u, v, w, lay in edges:
        if lay is not None:
            enter(lay)
            runs[-1][1] += w
        elif v[0] in names:
            enter(v[0])
    return [[n, round(x, 3)] for n, x in runs]


def chain(net):
    """Chain node ids of a fly-by net: contact pad, DRAM fan-out vias, termination pad."""
    nodes = []
    pin = [p for p, n in D.BY_REF["J1"].pins.items() if n == net][0]
    nodes.append(("pad", "J1", pin))
    for ref in D.FLYBY_ORDER:
        ball = [b for b, n in D.BY_REF[ref].pins.items() if n == net][0]
        bx, by = D.ball_xy(ref, ball)
        ox, oy = gen_pcb.fanout_offset(ball)
        nodes.append(("via", key((P.FromMM(gen_pcb.OX + bx + ox), P.FromMM(gen_pcb.OY + by + oy)))))
    term = [p for p in D.PARTS if p.ref.startswith("R") and net in p.pins.values()
            and ("VTT" in p.pins.values() or "CK_TERM" in p.pins.values())]
    if term:
        pn = [k for k, v in term[0].pins.items() if v == net][0]
        nodes.append(("pad", term[0].ref, pn))
    return nodes


def main():
    board_path = sys.argv[1] if len(sys.argv) > 1 else gen_pcb.PCB_PATH
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(D.HERE), "docs",
                                                            "flyby-sections.json")
    board = P.LoadBoard(board_path)
    rings.check(board, set(D.CA_FLYBY))
    nets, stubs, taps = {}, {}, {}
    for net in D.CA_FLYBY:
        adj = net_graph(board, net)
        nodes = chain(net)
        # a fan-out via that joined only one layer may have been removed by the
        # cleanup: the node is then the track joint at its place, or the ball
        fixed = []
        for k, nd in enumerate(nodes):
            if nd[0] == "via" and nd not in adj:
                pts = [u for u in adj if u[0] in LAYERS.values() and u[1] == nd[1]]
                if pts:
                    nd = pts[0]
                else:
                    ref = D.FLYBY_ORDER[k - 1]
                    ball = [b for b, n in D.BY_REF[ref].pins.items() if n == net][0]
                    nd = ("pad", ref, ball)
            fixed.append(nd)
        nodes = fixed
        paths = []
        for k in range(len(nodes) - 1):
            banned = set(nodes) - {nodes[k], nodes[k + 1]}
            paths.append(shortest(adj, nodes[k], nodes[k + 1], banned))
        # copper used by both segments around a DRAM node is a stub to that DRAM.
        # The junction is the first vertex of the segment before the node that the
        # segment after it also passes; from there the earlier segment runs on to
        # the DRAM (the stub) and the later one leaves.
        st = {}
        for k in range(1, len(paths)):
            a, b = paths[k - 1], paths[k]
            if not a or not b:
                continue
            va = [a[0][0]] + [x[1] for x in a]
            vb = [b[0][0]] + [x[1] for x in b]
            inb = {v: i for i, v in enumerate(vb)}
            ja = next(i for i, v in enumerate(va) if v in inb)
            stub = a[ja:]
            length = sum(w for _, _, w, lay in stub if lay is not None)
            if length > STUB_MIN:
                st[k] = runs_of(stub)
                paths[k - 1] = a[:ja]
                paths[k] = b[inb[va[ja]]:]
        nets[net] = {k: (runs_of(e) if e is not None else None) for k, e in enumerate(paths)}
        # way from the chain to the ball: the via of the DRAM and its dog-bone
        taps[net] = {}
        for k in range(1, len(nodes) - 1 if nodes[-1][0] == "pad" and nodes[-1][1][0] == "R" else len(nodes)):
            if nodes[k][0] != "via":
                continue                                    # the chain runs over the ball itself
            ref = D.FLYBY_ORDER[k - 1]
            ball = [b for b, n in D.BY_REF[ref].pins.items() if n == net][0]
            way = shortest(adj, nodes[k], ("pad", ref, ball))
            taps[net][k] = [["via", 0.0]] + (runs_of(way) if way else [])
        if st:
            stubs[net] = st
    with open(out, "w") as f:
        json.dump({"order": ["J1"] + D.FLYBY_ORDER + ["term"], "source": "board", "nets": nets,
                   "stubs": stubs, "taps": taps}, f, indent=0)
    opens = sorted(f"{n} {k}" for n, s in nets.items() for k, v in s.items() if v is None)
    print(f"{len(nets)} fly-by nets, segments with no chain path: {', '.join(opens) or 'none'}")
    for n, s in stubs.items():
        print(f"  {n}: stub " + ", ".join(
            f"{D.FLYBY_ORDER[k - 1]} {sum(x for t, x in r if t != 'via'):.2f} mm" for k, r in s.items()))


if __name__ == "__main__":
    main()
