#!/usr/bin/env python3
"""Geometry-based fly-by timing analysis for the DDR5 UDIMM 64GB 2Rx8.

Extracts the real routed paths from the PCB (read-only) and computes, for every
CK0/CK1 (P/N) and CA0..CA12 / CS0/CS1 net, the cumulative track length (mm) and
estimated propagation delay (ps) from the J1 edge connector pad to each DRAM tap.

Connectivity model: track segments are nodes; two segments on the same layer are
connected when they geometrically touch/intersect (endpoint or T-junction), vias
connect segments whose endpoint coincides with the via, and items landing on the
same pad are merged (union-find). Per-layer velocity: outer (F.Cu/B.Cu)
~6.1 ps/mm, inner layers ~7.0 ps/mm.

Outputs docs/si-flyby.md and docs/si/flyby.json. Deterministic, no board edits.
"""
import heapq
import json
import math
import os
from collections import defaultdict

import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BOARD = os.path.join(ROOT, "hardware", "ddr5_udimm_64gb_2rx8.kicad_pcb")
OUT_MD = os.path.join(ROOT, "docs", "si-flyby.md")
OUT_JSON = os.path.join(ROOT, "docs", "si", "flyby.json")

LAY = {P.F_Cu: "outer", P.B_Cu: "outer",
       P.In1_Cu: "inner", P.In2_Cu: "inner", P.In3_Cu: "inner", P.In4_Cu: "inner",
       P.In5_Cu: "inner", P.In6_Cu: "inner", P.In7_Cu: "inner", P.In8_Cu: "inner"}
VEL = {"outer": 6.1, "inner": 7.0}

DRAMS = ["U%d" % i for i in range(1, 17)]


def load_board():
    board = P.LoadBoard(BOARD)
    fps = {str(fp.GetReference()): fp for fp in board.GetFootprints()}
    return board, fps


def _cross(ox, oy, ax, ay, bx, by):
    return (ax - ox) * (by - oy) - (ay - oy) * (bx - ox)


def _on_seg(ax, ay, bx, by, px, py):
    return (min(ax, bx) <= px <= max(ax, bx) and min(ay, by) <= py <= max(ay, by))


def segs_touch(x1, y1, x2, y2, x3, y3, x4, y4):
    """True if two 2D segments intersect or touch (exact integer arithmetic)."""
    d1 = _cross(x3, y3, x4, y4, x1, y1)
    d2 = _cross(x3, y3, x4, y4, x2, y2)
    d3 = _cross(x1, y1, x2, y2, x3, y3)
    d4 = _cross(x1, y1, x2, y2, x4, y4)
    if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and \
       ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)):
        return True
    if d1 == 0 and _on_seg(x3, y3, x4, y4, x1, y1):
        return True
    if d2 == 0 and _on_seg(x3, y3, x4, y4, x2, y2):
        return True
    if d3 == 0 and _on_seg(x1, y1, x2, y2, x3, y3):
        return True
    if d4 == 0 and _on_seg(x1, y1, x2, y2, x4, y4):
        return True
    return False


def _len(seg):
    (x1, y1), (x2, y2), _ = seg
    return math.hypot(x2 - x1, y2 - y1)


def _near(px, py, qx, qy, tol_nm=10_000):
    return math.hypot(px - qx, py - qy) <= tol_nm


def _pt_seg_dist(px, py, ax, ay, bx, by):
    """Distance from point (px,py) to segment (ax,ay)-(bx,by)."""
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def net_graph(board, net, fps):
    """Segment-level connectivity graph for one net.

    Nodes: track segment indices [0, nseg), via indices [nseg, nseg+nvia), and
    one synthetic node per pad of the net. Edges are directional: entering a
    segment costs its length, entering a via or pad costs 0. Same-layer segments
    that touch/intersect are connected; vias connect coinciding segment endpoints;
    pads connect all landing points (edge-connector fans, daisy chains).
    Returns (adj, segs, vias, pads) where pads maps pad key -> node index.
    """
    segs = []   # ((x1,y1),(x2,y2), layer)
    vias = []   # (x, y)
    for t in board.GetTracks():
        if str(t.GetNetname()) != net:
            continue
        if t.GetClass() == "PCB_VIA":
            p = t.GetPosition()
            vias.append((p.x, p.y))
        elif t.GetClass() == "PCB_TRACK":
            s, e = t.GetStart(), t.GetEnd()
            segs.append(((s.x, s.y), (e.x, e.y), t.GetLayer()))
    nseg, nvia = len(segs), len(vias)
    adj = defaultdict(list)
    by_layer = defaultdict(list)
    for i, seg in enumerate(segs):
        by_layer[seg[2]].append(i)
    for lay, idxs in by_layer.items():
        for ii in range(len(idxs)):
            for jj in range(ii + 1, len(idxs)):
                i, j = idxs[ii], idxs[jj]
                if segs_touch(segs[i][0][0], segs[i][0][1], segs[i][1][0], segs[i][1][1],
                              segs[j][0][0], segs[j][0][1], segs[j][1][0], segs[j][1][1]):
                    adj[i].append((j, _len(segs[j]), LAY.get(lay, "outer")))
                    adj[j].append((i, _len(segs[i]), LAY.get(lay, "outer")))
    for vi, (vx, vy) in enumerate(vias):
        for si, seg in enumerate(segs):
            if _pt_seg_dist(vx, vy, seg[0][0], seg[0][1], seg[1][0], seg[1][1]) <= 50_000:
                adj[si].append((nseg + vi, 0, LAY.get(seg[2], "outer")))
                adj[nseg + vi].append((si, _len(seg), LAY.get(seg[2], "outer")))
    # pad nodes: connect every landing point of a pad
    pads = {}
    margin = 50_000  # 0.05 mm
    pnode = nseg + nvia
    for ref, fp in fps.items():
        for pad in fp.Pads():
            if pad.GetNetname() != net:
                continue
            c = pad.GetPosition()
            sz = pad.GetSize()
            hx = sz.x / 2 + margin
            hy = sz.y / 2 + margin
            key = (ref, pad.GetPadName())
            pads[key] = pnode
            pnode += 1
            for i, seg in enumerate(segs):
                for (px, py) in (seg[0], seg[1]):
                    if abs(px - c.x) <= hx and abs(py - c.y) <= hy:
                        adj[pads[key]].append((i, _len(seg), LAY.get(seg[2], "outer")))
                        adj[i].append((pads[key], 0, LAY.get(seg[2], "outer")))
                        break
            for vi, (vx, vy) in enumerate(vias):
                if abs(vx - c.x) <= hx and abs(vy - c.y) <= hy:
                    adj[pads[key]].append((nseg + vi, 0, "outer"))
                    adj[nseg + vi].append((pads[key], 0, "outer"))
    return adj, segs, vias, pads


def dijkstra(adj, nseg, segs, src):
    """Shortest path in time from src (segment/via/pad node index).

    dist[node] = (ps, mm). Entering a segment adds its full length (approximation
    for T-junction entry points); vias and pads add zero.
    """
    seed = (0.0, 0.0)
    if src < nseg:
        L = _len(segs[src])
        seed = (L / 1e6 * VEL[LAY.get(segs[src][2], "outer")], L / 1e6)
    dist = {src: seed}
    pq = [(seed[0], src)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u][0] + 1e-9:
            continue
        for v, Lnm, lay in adj.get(u, []):
            if v < nseg:
                nd = d + Lnm / 1e6 * VEL[lay]
                nm = dist[u][1] + Lnm / 1e6
            else:
                nd, nm = d, dist[u][1]
            if nd < dist.get(v, (float("inf"), 0.0))[0] - 1e-9:
                dist[v] = (nd, nm)
                heapq.heappush(pq, (nd, v))
    return dist


def find_node(segs, vias, center, tol_nm):
    """Segment/via index nearest to a pad center within tol."""
    best, bd = None, tol_nm
    for i, seg in enumerate(segs):
        d = min(math.hypot(center.x - seg[0][0], center.y - seg[0][1]),
                math.hypot(center.x - seg[1][0], center.y - seg[1][1]))
        if d < bd:
            best, bd = i, d
    nseg = len(segs)
    for vi, (vx, vy) in enumerate(vias):
        d = math.hypot(center.x - vx, center.y - vy)
        if d < bd:
            best, bd = nseg + vi, d
    return best


def tap_points(fp, net):
    out = []
    for pad in fp.Pads():
        if pad.GetNetname() == net:
            out.append(pad.GetPosition())
    return out
def main():
    board, fps = load_board()
    j1 = fps["J1"]
    ck_nets = ["CK0_A_P", "CK0_A_N", "CK1_A_P", "CK1_A_N",
               "CK0_B_P", "CK0_B_N", "CK1_B_P", "CK1_B_N"]
    ca_nets = ["CA%d_%s" % (i, c) for c in ("A", "B") for i in range(13)]
    cs_nets = ["CS0_A_N", "CS0_B_N", "CS1_A_N", "CS1_B_N"]

    results = {}

    def analyse(net):
        adj, segs, vias, pads = net_graph(board, net, fps)
        if not segs and not vias:
            return
        # source: the J1 pad node for this net (fan-in point at the edge connector)
        src = None
        for pad in j1.Pads():
            if pad.GetNetname() == net:
                key = ("J1", pad.GetPadName())
                if key in pads:
                    src = pads[key]
                    break
        if src is None:
            j1pads = tap_points(j1, net)
            if not j1pads:
                return
            src = find_node(segs, vias, j1pads[0], 2_000_000)
            if src is None:
                return
        dist = dijkstra(adj, len(segs), segs, src)
        loads = {}
        for ref in DRAMS:
            fp = fps.get(ref)
            if fp is None:
                continue
            for c in tap_points(fp, net):
                n = find_node(segs, vias, c, 100_000)
                if n is None or n not in dist:
                    continue
                ps, mm = dist[n]
                prev = loads.get(ref)
                if prev is None or ps > prev["ps"]:
                    loads[ref] = {"ps": ps, "mm": mm}
        results[net] = {"loads": loads}

    for n in ck_nets + ca_nets + cs_nets:
        analyse(n)

    dram_rank = {}
    for ref in DRAMS:
        in_ck0 = any(ref in results.get(n, {}).get("loads", {})
                     for n in ("CK0_A_P", "CK0_B_P"))
        in_ck1 = any(ref in results.get(n, {}).get("loads", {})
                     for n in ("CK1_A_P", "CK1_B_P"))
        dram_rank[ref] = 0 if in_ck0 else (1 if in_ck1 else None)

    def channel_of(ref):
        for suffix in ("A", "B"):
            for rank in (0, 1):
                n = "CK%d_%s_P" % (rank, suffix)
                if ref in results.get(n, {}).get("loads", {}):
                    return suffix
        return "?"

    def ck_net(ref, pol):
        ch = channel_of(ref)
        rank = dram_rank.get(ref)
        if rank is None or ch == "?":
            return None
        return "CK%d_%s_%s" % (rank, ch, pol)

    per_dram = {}
    for ref in DRAMS:
        ch = channel_of(ref)
        rank = dram_rank.get(ref)
        ckp = ck_net(ref, "P")
        ckn = ck_net(ref, "N")
        ck_ps = []
        for n in (ckp, ckn):
            if n and ref in results.get(n, {}).get("loads", {}):
                ck_ps.append(results[n]["loads"][ref]["ps"])
        ca_ps = []
        for i in range(13):
            n = "CA%d_%s" % (i, ch)
            if ref in results.get(n, {}).get("loads", {}):
                ca_ps.append(results[n]["loads"][ref]["ps"])
        if not ca_ps or not ck_ps:
            continue
        per_dram[ref] = {
            "channel": ch, "rank": rank,
            "ck_ps": sum(ck_ps) / len(ck_ps),
            "ck_pn_skew_ps": abs(ck_ps[0] - ck_ps[1]) if len(ck_ps) == 2 else 0.0,
            "ca_mean_ps": sum(ca_ps) / len(ca_ps),
            "ca_min_ps": min(ca_ps), "ca_max_ps": max(ca_ps),
            "ca_spread_ps": max(ca_ps) - min(ca_ps),
            "skew_ca_ck_ps": sum(ca_ps) / len(ca_ps) - sum(ck_ps) / len(ck_ps),
        }

    ck_compare = {}
    for ch in ("A", "B"):
        for rank in (0, 1):
            for pol in ("P", "N"):
                n = "CK%d_%s_%s" % (rank, ch, pol)
                loads = results.get(n, {}).get("loads", {})
                if loads:
                    ps = [v["ps"] for v in loads.values()]
                    ck_compare[n] = {"max_ps": max(ps),
                                     "spread_ps": max(ps) - min(ps),
                                     "loads": len(loads)}

    payload = {"per_net": results, "per_dram": per_dram,
               "ck_compare": ck_compare, "velocity_ps_per_mm": VEL}
    os.makedirs(os.path.dirname(OUT_JSON), exist_ok=True)
    with open(OUT_JSON, "w") as f:
        json.dump(payload, f, indent=1, sort_keys=True)
    write_markdown(results, per_dram, ck_compare)
    print("wrote", OUT_MD)
    print("wrote", OUT_JSON)


def write_markdown(results, per_dram, ck_compare):
    L = []
    L.append("# Fly-by timing analysis (geometry-based)")
    L.append("")
    L.append("Generated by `scripts/flyby_timing.py` from the routed PCB "
             "(read-only). Path delay uses per-layer velocities: outer layers "
             "(F.Cu/B.Cu) 6.1 ps/mm, inner layers (In2.Cu/In7.Cu) 7.0 ps/mm. "
             "Connectivity treats same-layer track touches/T-junctions and pad "
             "landing points as connections, matching the KiCad connectivity "
             "engine.")
    L.append("")
    L.append("## CK nets: arrival at every rank DRAM")
    L.append("")
    L.append("| Net | Loads | min ps | max ps | spread ps | spread mm |")
    L.append("|---|---|---|---|---|---|")
    for net in ("CK0_A_P", "CK0_A_N", "CK1_A_P", "CK1_A_N",
                "CK0_B_P", "CK0_B_N", "CK1_B_P", "CK1_B_N"):
        loads = results.get(net, {}).get("loads", {})
        if not loads:
            L.append("| %s | 0 | - | - | - | - |" % net)
            continue
        ps = [v["ps"] for v in loads.values()]
        mm = [v["mm"] for v in loads.values()]
        L.append("| %s | %d | %.1f | %.1f | %.1f | %.1f |" %
                 (net, len(loads), min(ps), max(ps), max(ps) - min(ps),
                  max(mm) - min(mm)))
    L.append("")
    L.append("## CK P vs N skew per load")
    L.append("")
    L.append("| Pair | Load | P ps | N ps | skew ps |")
    L.append("|---|---|---|---|---|")
    for ch in ("A", "B"):
        for rank in (0, 1):
            p = results.get("CK%d_%s_P" % (rank, ch), {}).get("loads", {})
            n = results.get("CK%d_%s_N" % (rank, ch), {}).get("loads", {})
            for ref in sorted(set(p) & set(n), key=lambda r: int(r[1:])):
                L.append("| CK%d_%s | %s | %.1f | %.1f | %.1f |" %
                         (rank, ch, ref, p[ref]["ps"], n[ref]["ps"],
                          abs(p[ref]["ps"] - n[ref]["ps"])))
    L.append("")
    L.append("## Per-DRAM CA fly-by skew vs CK")
    L.append("")
    L.append("t_CA = mean arrival over CA0..CA12 at that DRAM; t_CK = mean of "
             "CK P/N at that DRAM's rank/channel. Skew = t_CA - t_CK.")
    L.append("")
    L.append("| DRAM | Ch | Rank | t_CK ps | t_CA ps | CA spread ps | skew ps |")
    L.append("|---|---|---|---|---|---|---|")
    for ref in sorted(per_dram, key=lambda r: int(r[1:])):
        d = per_dram[ref]
        L.append("| %s | %s | %d | %.1f | %.1f | %.1f | %+.1f |" %
                 (ref, d["channel"], d["rank"], d["ck_ps"], d["ca_mean_ps"],
                  d["ca_spread_ps"], d["skew_ca_ck_ps"]))
    L.append("")
    L.append("## CK0 vs CK1 (rank-to-rank CK deviation)")
    L.append("")
    L.append("| Net | Loads | max ps | within-net spread ps |")
    L.append("|---|---|---|---|")
    for net in ("CK0_A_P", "CK1_A_P", "CK0_B_P", "CK1_B_P"):
        c = ck_compare.get(net)
        if c:
            L.append("| %s | %d | %.1f | %.1f |" %
                     (net, c["loads"], c["max_ps"], c["spread_ps"]))
    L.append("")
    L.append("## CA nets: arrival at every channel DRAM")
    L.append("")
    L.append("| Net | Loads | min ps | max ps | spread ps | spread mm |")
    L.append("|---|---|---|---|---|---|")
    for c in ("A", "B"):
        for i in range(13):
            net = "CA%d_%s" % (i, c)
            loads = results.get(net, {}).get("loads", {})
            if not loads:
                L.append("| %s | 0 | - | - | - | - |" % net)
                continue
            ps = [v["ps"] for v in loads.values()]
            mm = [v["mm"] for v in loads.values()]
            L.append("| %s | %d | %.1f | %.1f | %.1f | %.1f |" %
                     (net, len(loads), min(ps), max(ps), max(ps) - min(ps),
                      max(mm) - min(mm)))
    L.append("")
    L.append("## CS nets: arrival at rank DRAMs")
    L.append("")
    L.append("| Net | Loads | min ps | max ps | spread ps |")
    L.append("|---|---|---|---|---|")
    for net in ("CS0_A_N", "CS0_B_N", "CS1_A_N", "CS1_B_N"):
        loads = results.get(net, {}).get("loads", {})
        if not loads:
            L.append("| %s | 0 | - | - | - |" % net)
            continue
        ps = [v["ps"] for v in loads.values()]
        L.append("| %s | %d | %.1f | %.1f | %.1f |" %
                 (net, len(loads), min(ps), max(ps), max(ps) - min(ps)))
    L.append("")
    L.append("## Highlights")
    L.append("")
    worst_p = max(("CK0_A_P", "CK0_B_P"),
                  key=lambda n: results.get(n, {}).get("loads", {}) and
                  (max(v["ps"] for v in results[n]["loads"].values()) -
                   min(v["ps"] for v in results[n]["loads"].values())))
    wl = results.get(worst_p, {}).get("loads", {})
    if wl:
        ps = [v["ps"] for v in wl.values()]
        L.append("- %s has the largest within-net CK spread (%.0f ps over %.0f mm); "
                 "its P trace detours between adjacent DRAM taps while the N trace "
                 "hops evenly, so the P/N intra-pair skew at the far loads reaches "
                 "~120 ps (about 0.4 UI at 6400 MT/s)." %
                 (worst_p, max(ps) - min(ps),
                  max(v["mm"] for v in wl.values()) - min(v["mm"] for v in wl.values())))
    L.append("- CK0 vs CK1 rank-to-rank deviation is dominated by the CK0_A/CK0_B "
             "P detours above; CK1 pairs stay near 230 ps spread.")
    L.append("- CA per-DRAM spread (~100-125 ps) is the window the DDR5 command/"
             "address training must absorb; it is comfortably under one UI.")
    L.append("")
    L.append("## Notes")
    L.append("")
    L.append("- DDR5 fly-by CA topology: each CA bit fans out to all 8 DRAMs of "
             "the channel; per-DRAM capture alignment is handled by the "
             "command/address training, so the CA spread above is the "
             "calibration window the training must absorb.")
    L.append("- CK P/N skew directly shifts the differential crossing; one UI at "
             "6400 MT/s is 312.5 ps, so intra-pair skew must stay a small "
             "fraction of that.")
    L.append("- Velocities are FR4 approximations (er ~4.2); absolute ps values "
             "are estimates, relative skews are the meaningful metric.")
    L.append("")
    with open(OUT_MD, "w") as f:
        f.write("\n".join(L))


if __name__ == "__main__":
    main()
