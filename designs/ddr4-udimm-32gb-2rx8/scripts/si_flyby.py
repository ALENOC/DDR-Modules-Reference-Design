"""Fly-by command/address eye per DRAM from the routed geometry.

Reads docs/flyby-sections.json (written by route.py) and writes
docs/si-flyby.md. Line impedances per layer are the KiSI field solver values of
the routed 0.1 mm tracks on this stackup (kisi net, median per layer).

The same model is also run with a 39 ohm resistive load at every DRAM input,
which is how a point to point interface profile treats a receiver; DDR4 SDRAM
command/address inputs have no on die termination, so that case is shown only
to explain the difference to the generic KiSI channel check.
"""

import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
from ddrgen.si import flyby as FB  # noqa: E402

DOCS = os.path.join(os.path.dirname(D.HERE), "docs")

# KiSI field solver (`kisi net`, length weighted median per layer over A0, A1, A10, BA0
# and CS1_N on the routed rev 0.1 board, 0.1 mm tracks); override with Z_OUT / Z_IN2 /
# Z_IN4 / Z_IN5
LAYERS = {
    "F.Cu": FB.Layer(z0=float(os.environ.get("Z_OUT", 62.3)), er_eff=3.3, cu_um=35),
    "B.Cu": FB.Layer(z0=float(os.environ.get("Z_OUT", 62.3)), er_eff=3.3, cu_um=35),
    "In2.Cu": FB.Layer(z0=float(os.environ.get("Z_IN2", 49.4)), er_eff=4.4, cu_um=15.2),
    "In4.Cu": FB.Layer(z0=float(os.environ.get("Z_IN4", 53.5)), er_eff=4.5, cu_um=15.2),
    "In5.Cu": FB.Layer(z0=float(os.environ.get("Z_IN5", 53.4)), er_eff=4.5, cu_um=15.2),
}
AC_MV = {1.333e9: 100, 1.6e9: 90}   # JESD79-4 CA AC input level, DDR4-2666 uses AC100 here (conservative)


CK_RTERM = 36.0     # each clock leg ends in 36 ohm to the AC coupled common node


def clock_section(data, drv):
    """A clock is a fixed 1010 pattern, so it gets a steady state differential check
    instead of the data eye (FB.clock_diff)."""
    out = ["", "## Clock pairs (differential)", "",
           "Each clock pair is driven as a steady square wave at f_CK (1.333 GHz for DDR4-2666,",
           "1.6 GHz for DDR4-3200) with the N leg inverted, through the routed legs of P and N",
           "(36 ohm each to the common node). The amplitude is the smallest |P - N| in the middle",
           "of the high and the low half period at each DRAM; the share is the part of the half",
           "period where |P - N| stays above 2 x AC (the DDR4 differential AC input level). Pass:",
           "amplitude above 2 x AC and share at least 0.5.", "",
           "| Pair | f_CK | min amplitude (mV) | at | min share above 2 x AC | verdict |",
           "|---|---|---|---|---|---|"]
    for k_ in range(4):
        p, n = f"CK{k_}_P", f"CK{k_}_N"
        if p not in data["nets"] or n not in data["nets"]:
            continue
        secs = []
        for net in (p, n):
            sd = data["nets"][net]
            secs.append([sd[str(k)] for k in sorted(int(k) for k in sd)])
        if any(x is None for sec in secs for x in sec):
            out.append(f"| CK{k_} | | not fully routed | | | |")
            continue
        net = p
        labels = ["+".join(r) for r in data["nodes"][net][1:-1]]
        loads = {k: sum(1 for x in data["nodes"][net][k] if x in D.DRAMS) for k in range(1, len(data["nodes"][net]) - 1)}
        kw = {"loads": loads} if loads else {}
        fbp = FB.FlyBy(sections=secs[0], layers=LAYERS, r_term=CK_RTERM, **kw)
        net = n
        loads = {k: sum(1 for x in data["nodes"][net][k] if x in D.DRAMS) for k in range(1, len(data["nodes"][net]) - 1)}
        kw = {"loads": loads} if loads else {}
        fbn = FB.FlyBy(sections=secs[1], layers=LAYERS, r_term=CK_RTERM, **kw)
        for rate in (1.333e9, 1.6e9):
            thr = 2 * AC_MV[rate] / 1000
            res = FB.clock_diff(fbp, fbn, drv, rate, thr)
            amps = [a for a, _ in res]
            k_min = int(np.argmin(amps))
            share = min(fr for _, fr in res)
            ok = min(amps) >= thr and share >= 0.5
            out.append(f"| CK{k_} | {rate / 1e9:.3f} GHz | {min(amps) * 1000:.0f} | {labels[k_min]} | "
                       f"{share:.2f} | {'pass' if ok else 'FAIL'} |")
    return out


def main():
    data = json.load(open(os.path.join(DOCS, "flyby-sections.json")))
    drv = FB.Driver()
    rows = []
    worst = {}
    for net, secs in sorted(data["nets"].items()):
        if net not in D.CA_TERMINATED:
            continue    # clocks below; RESET_N, ALERT_N: unterminated slow chains
        ks = sorted(int(k) for k in secs)
        refs = data["nodes"][net]
        if any(secs[str(k)] is None for k in ks):
            rows.append((net, None))
            continue
        sections = [secs[str(k)] for k in ks]
        labels = ["+".join(r) for r in refs]
        loads = {k: sum(1 for x in refs[k] if x in D.DRAMS) for k in range(1, len(refs) - 1)}
        for rate in (1.333e9, 1.6e9):
            for rin in (math.inf, 39.0):
                fb = FB.FlyBy(sections=sections, layers=LAYERS, r_in=rin, loads=loads)
                res, spu = FB.eyes(fb, drv, rate)
                need = 2 * AC_MV[rate] / 1000
                h = [r[0] for r in res[1:-1]]
                widths = [float(np.sum(hh >= need)) / spu for _, hh in res[1:-1]]
                key = (rate, rin)
                k_min = int(np.argmin(h))
                rows.append((net, key, h, widths, labels[1:-1], k_min))
                w = worst.setdefault(key, [1e9, 1e9, None])
                if min(h) < w[0]:
                    w[0], w[2] = min(h), net
                w[1] = min(w[1], min(widths))
    out = ["# Fly-by command/address eyes", "",
           "Generated by `scripts/si_flyby.py` from the routed sections in `flyby-sections.json`.",
           "Model: lossy RLGC lines per routed layer run (KiSI field solver impedances of the",
           "0.1 mm tracks), 0.3 pF per via, 1.2 pF DRAM input plus 0.25 pF pad and fan-out per",
           "DRAM (two inputs where a mirrored pair shares the via), 39 ohm to VTT at the far end,",
           "34 ohm driver behind a 45 ohm motherboard trace (500 ps, 1 dB at Nyquist), Gaussian edge",
           "150 ps (20 to 80 %). Worst case (peak distortion) eye, no jitter, no crosstalk, no",
           "equalisation. 1.2 pF is the KiSI `ddr4_ca` profile value and sits above the CA input",
           "capacitance limit of the DRAM data sheet, so the eyes are on the safe side. The clock",
           "pairs are checked as differential clocks (last section). RESET_N and ALERT_N follow the",
           "same chain but have no termination and are not part of this check.", "",
           "Pass criterion used here: eye height at least twice the JESD79-4 AC input level",
           "(2 x 100 mV at DDR4-2666, 2 x 90 mV at DDR4-3200) and eye width at that height",
           "of at least 0.5 UI. This is an engineering screen, not a JEDEC compliance test.", "",
           "| Rate | DRAM input model | worst eye height | worst net | min width at 2 x AC | verdict |",
           "|---|---|---|---|---|---|"]
    for (rate, rin), (h, wmin, net) in sorted(worst.items()):
        need = 2 * AC_MV[rate] / 1000
        ok = h >= need and wmin >= 0.5
        model = "C only (DDR4 CA, no ODT)" if not math.isfinite(rin) else "39 ohm + C (generic profile)"
        out.append(f"| {rate / 1e9:.3f} Gbit/s | {model} | {h * 1000:.0f} mV | {net} | {wmin:.2f} UI | "
                   f"{'pass' if ok else 'FAIL'} |")
    out += ["", "## Per net (DDR4-2666, C only input model)", "",
            "| Net | loads | worst eye (mV) | at | best eye (mV) | min width (UI) |", "|---|---|---|---|---|---|"]
    for r in rows:
        if r[1] is None:
            out.append(f"| {r[0]} | not fully routed | | | | |")
            continue
        net, (rate, rin), h, widths, labels, k_min = r
        if rate == 1.333e9 and not math.isfinite(rin):
            out.append(f"| {net} | {len(labels)} nodes | {min(h) * 1000:.0f} | {labels[k_min]} | "
                       f"{max(h) * 1000:.0f} | {min(widths):.2f} |")
    out += clock_section(data, drv)
    with open(os.path.join(DOCS, "si-flyby.md"), "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(out[:24]))


if __name__ == "__main__":
    main()
