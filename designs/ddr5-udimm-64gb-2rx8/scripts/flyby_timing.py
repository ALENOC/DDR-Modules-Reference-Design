#!/usr/bin/env python3
"""Geometry-based fly-by timing analysis for the DDR5 UDIMM 64GB 2Rx8.

Extracts the real routed paths from the PCB (read-only) and computes, for every
CK0/CK1 (P/N) and CA0..CA12 / CS0/CS1 net, the cumulative track length (mm) and
estimated propagation delay (ps) from the J1 edge connector pad to each DRAM tap.

Connectivity model: ddrgen.si.nettree, tracks split at every junction, so a path
length is the copper between the two pads and nothing more. Per-layer velocity:
outer (F.Cu/B.Cu) ~6.1 ps/mm, inner layers ~7.0 ps/mm.

Outputs docs/si-flyby.md and docs/si/flyby.json. Deterministic, no board edits.
"""
import json
import os
import sys

import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import design  # noqa: E402,F401  (puts common/tools on the path)
from ddrgen.si import nettree as T  # noqa: E402

ROOT = os.path.dirname(HERE)
BOARD = os.path.join(ROOT, "hardware", "ddr5_udimm_64gb_2rx8.kicad_pcb")
OUT_MD = os.path.join(ROOT, "docs", "si-flyby.md")
OUT_JSON = os.path.join(ROOT, "docs", "si", "flyby.json")

VEL = {"outer": 6.1, "inner": 7.0}

DRAMS = ["U%d" % i for i in range(1, 17)]


def path_ps(tree, ref):
    """(delay ps, length mm) of the copper path from the card edge to one DRAM pad."""
    parent = {v: (u, lay, mm) for u, lst in tree["edges"].items() for v, lay, mm in lst}
    node, ps, mm = tree["pads"][ref], 0.0, 0.0
    while node != tree["root"]:
        node, lay, seg = parent[node]
        if lay:
            ps += seg * VEL["outer" if lay.startswith(("F.Cu", "B.Cu")) else "inner"]
            mm += seg
    return ps, mm


def main():
    board = P.LoadBoard(BOARD)
    ck_nets = ["CK0_A_P", "CK0_A_N", "CK1_A_P", "CK1_A_N",
               "CK0_B_P", "CK0_B_N", "CK1_B_P", "CK1_B_N"]
    ca_nets = ["CA%d_%s" % (i, c) for c in ("A", "B") for i in range(13)]
    cs_nets = ["CS0_A_N", "CS0_B_N", "CS1_A_N", "CS1_B_N"]

    results = {}

    def analyse(net):
        tree = T.extract(board, net, "J1")
        if tree["missing"]:
            raise SystemExit("%s is open at %s" % (net, tree["missing"]))
        loads = {}
        for ref in DRAMS:
            if ref in tree["pads"]:
                ps, mm = path_ps(tree, ref)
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
             "Tracks are split at every junction, so a length is the copper "
             "between the card edge pad and the DRAM pad.")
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
    pn = max(d["ck_pn_skew_ps"] for d in per_dram.values())
    lo, hi = min(d["skew_ca_ck_ps"] for d in per_dram.values()), max(d["skew_ca_ck_ps"] for d in per_dram.values())
    sp = [d["ca_spread_ps"] for d in per_dram.values()]
    L.append("- Largest CK P to N difference at a DRAM: %.1f ps." % pn)
    L.append("- Mean CA arrival against the clock: %+.0f to %+.0f ps over all DRAMs." % (lo, hi))
    L.append("- CA arrival spread inside one DRAM: %.0f to %.0f ps. The eye windows in "
             "[si-eye.md](si-eye.md) include this spread." % (min(sp), max(sp)))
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
