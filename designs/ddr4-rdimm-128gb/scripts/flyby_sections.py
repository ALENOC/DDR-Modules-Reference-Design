"""Fly-by section geometry read from the routed board.

Writes docs/flyby-sections.json for si_flyby.py: for every register-driven
command/address net the copper path between consecutive chain nodes of each
of the two symmetric branches out of the register (the RDIMM dual-branch
fan-out: U1 -> left column chain and U1 -> right column chain, fly-by order
within each branch) as runs of [layer, length mm] with a ["via", 0] entry at
every layer change. The geometry comes from the board itself. There is no
contact or termination node on this board: the register drives both branches
and the DRAM inputs are high impedance.

JSON layout: {"nets": {net: {"L": {"refs": [...], "segments": [runs|null]},
                             "R": {...}}}, "stubs": {net: {side: {...}}}}.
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
import gen_pcb  # noqa: E402

LAYERS = {P.F_Cu: "F.Cu", P.In2_Cu: "In2.Cu", P.In3_Cu: "In3.Cu",
          P.In5_Cu: "In5.Cu", P.In6_Cu: "In6.Cu", P.In8_Cu: "In8.Cu",
          P.In9_Cu: "In9.Cu", P.B_Cu: "B.Cu"}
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


def load_fanout():
    """The fan-out via sites written by gen_pcb, in board mm."""
    import json
    path = os.path.join(os.path.dirname(D.HERE), "hardware", "fanout.json")
    with open(path) as f:
        raw = json.load(f)
    return {tuple(k.split("|")): (v[0] + gen_pcb.OX, v[1] + gen_pcb.OY)
            for k, v in raw.items()}


def chain(fanout, refs):
    """Chain node ids of one branch: the fan-out via of U1 and of every DRAM
    in fly-by order. Any pin without a fan-out via is not a fly-by node, so it
    is skipped."""
    nodes = []
    for ref, pin in refs:
        if (ref, pin) not in fanout:
            continue
        site = fanout[(ref, pin)]
        nodes.append(("via", key((P.FromMM(site[0]), P.FromMM(site[1])))))
    return nodes


def branch_sections(adj, fanout, refs):
    """Segments (copper runs) and stubs of one branch chain: the path between
    consecutive chain nodes with shared copper around an off-path node carved
    out as a stub, the form ddrgen.si.flyby takes."""
    nodes = chain(fanout, refs)
    kept = [(rp, nd) for rp, nd in zip(refs, nodes)]
    # a fan-out via that joined only one layer may have been removed: the
    # node is then the track joint at its place, or the ball pad
    fixed = []
    for (rp, nd) in kept:
        if nd[0] == "via" and nd not in adj:
            pts = [u for u in adj if u[0] in LAYERS.values() and u[1] == nd[1]]
            if pts:
                nd = pts[0]
            else:
                nd = ("pad", rp[0], rp[1])
        fixed.append(nd)
    nodes = fixed
    paths = []
    for k in range(len(nodes) - 1):
        banned = set(nodes) - {nodes[k], nodes[k + 1]}
        paths.append(shortest(adj, nodes[k], nodes[k + 1], banned))
    # copper used by both segments around a DRAM node is a stub to that DRAM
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
    return {"refs": [rp[0] for rp in refs],
            "segments": [runs_of(e) if e is not None else None for e in paths],
            "stubs": st}


def main():
    board_path = sys.argv[1] if len(sys.argv) > 1 else gen_pcb.PCB_PATH
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(D.HERE), "docs",
                                                            "flyby-sections.json")
    board = P.LoadBoard(board_path)
    fanout = load_fanout()
    nets, stubs = {}, {}
    n_complete = 0
    for net in D.CA_FLYBY:
        adj = net_graph(board, net)
        nets[net] = {}
        for side in ("L", "R"):
            br = branch_sections(adj, fanout, D.ca_branches(net)[side])
            n_complete += all(s is not None for s in br["segments"])
            nets[net][side] = {"refs": br["refs"], "segments": br["segments"]}
            if br["stubs"]:
                stubs.setdefault(net, {})[side] = br["stubs"]
    with open(out, "w") as f:
        json.dump({"source": "board", "topology": "rdimm-dual-branch",
                   "nets": nets, "stubs": stubs}, f, indent=0)
    n_branches = sum(len(brs) for brs in nets.values())
    opens = sorted(f"{n}/{s} seg {k}" for n, brs in nets.items() for s, b in brs.items()
                   for k, v in enumerate(b["segments"]) if v is None)
    print(f"{len(nets)} fly-by nets, {n_branches} branch chains "
          f"({n_complete} complete), "
          f"segments with no chain path: {', '.join(opens) or 'none'}")
    for n, sides in stubs.items():
        for side, s in sides.items():
            refs = nets[n][side]["refs"]
            print(f"  {n}/{side}: stub " + ", ".join(
                f"{refs[k - 1]} {sum(x for t, x in r if t != 'via'):.2f} mm"
                for k, r in s.items()))


if __name__ == "__main__":
    main()
