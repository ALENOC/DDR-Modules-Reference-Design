"""Fly-by section geometry read from the routed board.

Writes docs/flyby-sections.json for si_flyby.py and si_audit.py. A chain is a
list of ref|ball pads: the register ball, the DRAM balls in fly-by order and, for
a terminated net, pad 1 of the termination resistor (design.TERMINATIONS, 28R7 to
VTT) or, for a clock pair, the 82R across P and N (design.CLOCK_TERMINATIONS).
The chain order comes from --chains (routed_chains.json: "net/side" or
"Y0_P" -> ["ref|ball", ...], the order route.py actually routed) when given,
else from design.ca_branches / design.clock_branches. Only the populated sides
exist: QA_* on the left, QB_* on the right, QRST_n and DRAM_ALERT_n on both.

For every chain the copper path between consecutive pads is measured on the
board as runs of [layer, length mm] with a ["via", 0] entry at every layer
change; a section with no copper path is written as null (open) and the SI
scripts skip that chain and count it.

JSON layout: {"nets": {net: {"L": {"refs": [...], "pads": [...], "terminated": bool,
                                    "segments": [runs|null], "stubs": {...}},
                             "R": {...}}},
              "clocks": {"Y0": {"side": "R", "P": {chain}, "N": {chain}}},
              "stubs": {net: {side: {node index: runs}}}}.
A node that does not sit on the path between its neighbours hangs on a stub:
the path to the next node runs back over copper that the previous segment
already used. That copper is taken out of both segments and written under
"stubs" (node index -> runs from the junction on the chain to the DRAM), the
form the fly-by model in ddrgen.si.flyby takes.

usage: flyby_sections.py [--board PCB] [--chains JSON] [--out JSON]
"""

import argparse
import heapq
import json
import math
import os
import sys

import pcbnew as P

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
import gen_pcb  # noqa: E402

LAYERS = {P.F_Cu: "F.Cu", P.In2_Cu: "In2.Cu", P.In4_Cu: "In4.Cu",
          P.In6_Cu: "In6.Cu", P.In7_Cu: "In7.Cu", P.In9_Cu: "In9.Cu",
          P.In11_Cu: "In11.Cu", P.B_Cu: "B.Cu"}
TOL = 1000          # nm: a point on a track body closer than this splits the track
STUB_MIN = 0.5      # mm: shared copper shorter than this is the joint at a via rim
STUB_LONG = 2.0     # mm: stubs longer than this are listed by main()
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


def default_chains():
    """Chain order from the design data: (net, side) -> [(ref, ball), ...] for the
    CA nets with the termination pad 1 last, and "Y0_P" style keys for clocks."""
    term = {(n, s): r for r, n, s, _, _ in D.TERMINATIONS}
    out = {}
    for net in D.CA_FLYBY:
        for side, refs in D.ca_branches(net).items():
            chain = list(refs)
            if (net, side) in term:
                chain.append((term[(net, side)], "1"))
            out[f"{net}/{side}"] = chain
    for ref, k, side, _ in D.CLOCK_TERMINATIONS:
        _, cp, cn = D.clock_branches(k)
        out[f"Y{k}_P"] = list(cp) + [(ref, "1")]
        out[f"Y{k}_N"] = list(cn) + [(ref, "2")]
    return out


def load_chains(path):
    """routed_chains.json -> {"net/side" or "Y0_P": [(ref, ball), ...]}.
    route.py writes the wrapped shape {"chains": {...}, "stubs": {...}}; a flat
    mapping is also accepted."""
    raw = json.load(open(path))
    if isinstance(raw, dict) and "chains" in raw:
        raw = raw["chains"]
    return {k: [tuple(v.split("|", 1)) for v in vs] for k, vs in raw.items()}


def pad_chain(adj, pads):
    """Segments and stubs of one chain of (ref, ball) pads: the shortest copper path
    between consecutive pads, with the shared copper around an off-path DRAM carved
    out as a stub, the form ddrgen.si.flyby takes."""
    nodes = [("pad", r, p) for r, p in pads]
    paths = []
    for k in range(len(nodes) - 1):
        if nodes[k] not in adj or nodes[k + 1] not in adj:
            paths.append(None)
            continue
        banned = set(nodes) - {nodes[k], nodes[k + 1]}
        paths.append(shortest(adj, nodes[k], nodes[k + 1], banned))
    st = {}
    for k in range(1, len(paths)):
        a, b = paths[k - 1], paths[k]
        if not a or not b:
            continue
        va = [a[0][0]] + [x[1] for x in a]
        vb = [b[0][0]] + [x[1] for x in b]
        inb = {v: i for i, v in enumerate(vb)}
        ja = next((i for i, v in enumerate(va) if v in inb), None)
        if ja is None:
            continue
        stub = a[ja:]
        length = sum(w for _, _, w, lay in stub if lay is not None)
        if length > STUB_MIN:
            st[k] = runs_of(stub)
            paths[k - 1] = a[:ja]
            paths[k] = b[inb[va[ja]]:]
    segs = [runs_of(e) if e is not None else None for e in paths]
    return {"refs": [r for r, _ in pads], "pads": [f"{r}|{p}" for r, p in pads],
            "segments": segs, "stubs": st}


def run_len(runs):
    return sum(x for t, x in runs if t != "via")


def measure(board_path, chains_path=None, out=None, board=None):
    """Measure every chain on the board; returns the JSON dict (and writes it to out).
    A pcbnew board already loaded from board_path can be passed in."""
    board = board or P.LoadBoard(board_path)
    chains = load_chains(chains_path) if chains_path else default_chains()
    term_net = {(n, s) for _, n, s, _, _ in D.TERMINATIONS}
    nets, stubs, clocks = {}, {}, {}
    graphs = {}

    def graph(net):
        if net not in graphs:
            graphs[net] = net_graph(board, net)
        return graphs[net]
    for key, pads in sorted(chains.items()):
        if "/" in key:
            net, side = key.split("/")
            br = pad_chain(graph(net), pads)
            br["terminated"] = (net, side) in term_net
            nets.setdefault(net, {})[side] = br
            if br["stubs"]:
                stubs.setdefault(net, {}).setdefault(side, br["stubs"])
        else:
            k = key[:2]
            br = pad_chain(graph(key), pads)
            ent = clocks.setdefault(k, {})
            ent[key[3]] = br
            ent["side"] = D.branch_of(pads[1][0])
    data = {"source": "board", "board": os.path.abspath(board_path),
            "topology": "rdimm-dual-branch", "nets": nets, "clocks": clocks, "stubs": stubs}
    if out:
        with open(out, "w") as f:
            json.dump(data, f, indent=0)
    return data


def main():
    ap = argparse.ArgumentParser(description="measure fly-by sections on the routed board")
    ap.add_argument("--board", default=gen_pcb.PCB_PATH)
    ap.add_argument("--chains", default=None, help="routed_chains.json (default: design order)")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(D.HERE), "docs", "flyby-sections.json"))
    args = ap.parse_args()
    data = measure(args.board, args.chains, args.out)
    nets, clocks, stubs = data["nets"], data["clocks"], data["stubs"]
    n_complete = sum(all(s is not None for s in br["segments"])
                     for brs in nets.values() for br in brs.values())
    n_branches = sum(len(brs) for brs in nets.values())
    opens = sorted(f"{n}/{s} seg {k}" for n, brs in nets.items() for s, b in brs.items()
                   for k, v in enumerate(b["segments"]) if v is None)
    c_opens = sorted(f"{k}_{leg} seg {i}" for k, e in clocks.items() for leg in "PN"
                     for i, v in enumerate(e[leg]["segments"]) if v is None)
    print(f"{len(nets)} fly-by nets, {n_branches} branch chains "
          f"({n_complete} complete, {n_branches - n_complete} with open sections), "
          f"{len(opens)} open sections")
    print(f"{len(clocks)} clock pairs, {len(c_opens)} open clock sections")
    tot = sum(run_len(r) for b in nets.values() for br in b.values()
              for r in br["segments"] if r is not None)
    print(f"routed CA copper in the sections: {tot:.0f} mm")
    # every DRAM hangs on a short fan-out stub (ball to via); list the long ones
    long_stubs = [f"{n}/{side} {nets[n][side]['refs'][k]} {run_len(r):.2f} mm"
                  for n, sides in stubs.items() for side, s in sides.items()
                  for k, r in s.items() if run_len(r) > STUB_LONG]
    print(f"stubs over {STUB_LONG} mm ({len(long_stubs)}): " + ", ".join(long_stubs))
    print("open: " + (", ".join(opens + c_opens) or "none"))


if __name__ == "__main__":
    main()
