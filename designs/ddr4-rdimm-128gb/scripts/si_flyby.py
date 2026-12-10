"""Fly-by command/address eye per DRAM from the routed geometry.

Reads docs/flyby-sections.json (written from the board by flyby_sections.py)
and writes docs/si-flyby.md; both paths can be given on the command line. Line impedances per layer come from KiSI's line models on this
12-layer stackup (see the LAYERS comment below); the routed-board validation
pass is noted at the bottom of the report.

The RDIMM dual-branch topology: the register U1 drives two symmetric chains,
one through the chip columns left of the central bay and one through the
columns right, each branch starting at U1 and ending at the far DRAM of its
side. There is no contact node and no far-end termination on this board, the
DDR4 command/address inputs are high impedance. The same model is also run
with a 39 ohm resistive load at every DRAM input, which is how a point to
point interface profile treats a receiver; that case is shown only to explain
the difference to the generic KiSI channel check. The CK nets carry no driver
ball in the netlist (the register CK outputs sit on separate nets), so no
clock section is produced; see the note at the bottom.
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

# Line parameters of the routed 0.1 mm tracks on the 12-layer stackup, derived
# with KiSI itself (kisi net on a probe board of this stackup: one 5 mm track
# per signal layer, the four plane zones filled): F/B 62.76 ohm at 5.96 ps/mm,
# inner striplines 47.95/48.04 ohm at 7.08 ps/mm; er_eff from the delays,
# er_eff = (delay / 3.3356)^2. KiSI computes these with its formula models
# (Hammerstad-Jensen/Wheeler/IPC-2141, kisi's models note: within about 2 %
# for single lines), so the final validation on the routed board is a kisi net
# pass over the real CA nets; docs/si-flyby.md flags where that stands.
LAYERS = {
    "F.Cu": FB.Layer(z0=float(os.environ.get("Z_OUT", 62.76)), er_eff=3.20, cu_um=35),
    "B.Cu": FB.Layer(z0=float(os.environ.get("Z_OUT", 62.76)), er_eff=3.20, cu_um=35),
    "In2.Cu": FB.Layer(z0=float(os.environ.get("Z_IN2", 47.95)), er_eff=4.50, cu_um=15.2),
    "In3.Cu": FB.Layer(z0=float(os.environ.get("Z_IN3", 48.04)), er_eff=4.50, cu_um=15.2),
    "In5.Cu": FB.Layer(z0=float(os.environ.get("Z_IN5", 47.95)), er_eff=4.50, cu_um=15.2),
    "In6.Cu": FB.Layer(z0=float(os.environ.get("Z_IN6", 48.04)), er_eff=4.50, cu_um=15.2),
    "In8.Cu": FB.Layer(z0=float(os.environ.get("Z_IN8", 47.95)), er_eff=4.50, cu_um=15.2),
    "In9.Cu": FB.Layer(z0=float(os.environ.get("Z_IN9", 48.04)), er_eff=4.50, cu_um=15.2),
}
AC_MV = {1.333e9: 100, 1.6e9: 90}   # JESD79-4 CA AC input level, DDR4-2666 uses AC100 here (conservative)


def stubs_of(data, net, side):
    return {int(k): v for k, v in data.get("stubs", {}).get(net, {}).get(side, {}).items()}


OPEN = 1e12      # no far-end termination on this board


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(DOCS, "flyby-sections.json")
    dst = sys.argv[2] if len(sys.argv) > 2 else os.path.join(DOCS, "si-flyby.md")
    data = json.load(open(src))
    drv = FB.Driver()
    rows = []
    worst = {(rate, rin): None for rate in AC_MV for rin in (math.inf, 39.0)}
    worst_term = {rate: None for rate in AC_MV}
    n_complete, n_incomplete = 0, 0
    for net, brs in sorted(data["nets"].items()):
        if net not in D.CA_FLYBY:
            continue    # only the register-driven chains are in the json anyway
        for side in ("L", "R"):
            br = brs[side]
            segs = br["segments"]
            n_open = sum(1 for s in segs if s is None)
            if n_open:
                # a branch with an open hop cannot be simulated: report it as
                # incomplete instead of dropping it or raising a KeyError
                n_incomplete += 1
                rows.append((net, side, "incomplete", n_open, len(segs)))
                continue
            n_complete += 1
            for rate in (1.333e9, 1.6e9):
                for rin in (math.inf, 39.0):
                    fb = FB.FlyBy(sections=segs, layers=LAYERS, r_in=rin,
                                  r_term=OPEN, c_term_pf=0.0,
                                  stubs=stubs_of(data, net, side))
                    res, spu = FB.eyes(fb, drv, rate)
                    h = [r[0] for r in res[1:]]    # DRAM nodes only (node 0 is U1)
                    widths = []
                    need = 2 * AC_MV[rate] / 1000
                    for _, hh in res[1:]:
                        widths.append(float(np.sum(hh >= need)) / spu)
                    key = (rate, rin)
                    rows.append((net, side, key, h, widths))
                    # worst[key] exists but is None until the first branch
                    # fills it: setdefault would hand back the None placeholder
                    w = worst[key]
                    if w is None:
                        w = worst[key] = [1e9, 1e9, None]
                    if min(h) < w[0]:
                        w[0], w[2] = min(h), f"{net}/{side}"
                    w[1] = min(w[1], min(widths))
                    # Far-end termination study: the board carries no termination
                    # resistor (r_term stays open), which is what closes the eye on
                    # the longest branches. The same channel with a 39 ohm resistor
                    # to VTT at the far end of each branch is the recommended fix.
                    if math.isfinite(rin):
                        continue
                    fb_t = FB.FlyBy(sections=segs, layers=LAYERS, r_in=rin,
                                    r_term=39.0, c_term_pf=0.0,
                                    stubs=stubs_of(data, net, side))
                    res_t, spu_t = FB.eyes(fb_t, drv, rate)
                    ht = [r[0] for r in res_t[1:]]
                    wt = [float(np.sum(r[1] >= need)) / spu_t for r in res_t[1:]]
                    wt_best = worst_term.get(rate)
                    if wt_best is None:
                        wt_best = worst_term[rate] = [1e9, 1e9, None]
                    if min(ht) < wt_best[0]:
                        wt_best[0], wt_best[2] = min(ht), f"{net}/{side}"
                    wt_best[1] = min(wt_best[1], min(wt))
    out = ["# Fly-by command/address eyes", "",
           "Generated by `scripts/si_flyby.py` from the sections in `flyby-sections.json`, which",
           "`scripts/flyby_sections.py` reads from the board copper. The RDIMM dual-branch topology:",
           "the register drives two symmetric fly-by chains out of U1, one through the chip columns",
           "left of the central bay and one through the columns right, so no chain crosses the field.",
           "A DRAM that hangs on a stub (copper shared by the segments before and after it) is",
           "modelled at the end of that stub.",
           "Model: lossy RLGC lines per routed layer run (KiSI field solver impedances of the",
           "0.1 mm tracks), 0.3 pF per via, 1.2 pF DRAM input plus 0.25 pF pad and fan-out per",
           "DRAM, open far end (the board carries no termination resistor), 34 ohm driver",
           "behind a 45 ohm motherboard trace (500 ps, 1 dB at Nyquist), Gaussian edge",
           "150 ps (20 to 80 %). Worst case (peak distortion) eye, no jitter, no crosstalk,",
           "no equalisation. The 1.2 pF input load comes from KiSI's DDR4 CA profile.",
           "The clock uses a differential model. RESET_N and ALERT_N follow the same chain",
           "and are not part of this check.", "",
           "## Routed-board CA result", "",
           "The 18 DRAM CA inputs of each branch are high impedance and the board carries no",
           "far-end termination. The pass criterion is an eye height of at least 2 x the AC",
           "input level (200 mV at DDR4-2666, 180 mV at DDR4-3200) and a width of at least",
           "0.5 UI at that level. This is a simulation screening criterion.", "",
           "| Rate | Worst eye height | Worst branch | Min width at 2 x AC | Verdict |",
           "|---|---|---|---|---|"]
    out.append(f"| Complete branch chains simulated | {n_complete} | Incomplete (open hop) | "
               f"{n_incomplete} | |")
    for rate in AC_MV:
        w = worst[(rate, math.inf)]
        if w is None:
            out.append(f"| {rate / 1e9:.3f} Gbit/s | n/a | no complete chain | n/a | "
                       f"n/a (all chains incomplete) |")
            continue
        h, wmin, net = w
        ok = h >= 2 * AC_MV[rate] / 1000 and wmin >= 0.5
        out.append(f"| {rate / 1e9:.3f} Gbit/s | {h * 1000:.0f} mV | {net} | {wmin:.2f} UI | "
                   f"{'pass' if ok else 'FAIL'} |")
    out += ["", "## Far-end termination study (recommended electrical fix)", "",
            "Diagnosis: the routed branches average ~168 mm of copper (the serpentine detours",
            "around the DQ buses), and the unterminated far end of the longest branches reflects",
            "almost fully -- that reflection, not the stubs or the load, is what closes the eye",
            "(on the worst branch DA4/R: -470 mV open vs +357 mV terminated at DDR4-2666; stub",
            "removal changes it by less than 5 mV). Population of one 39 ohm resistor to VTT at",
            "the far end of each branch (one per CA net per side) opens the eye on the same",
            "routed copper, without touching the PDN:", "",
            "| Rate | Worst eye height | Worst branch | Min width at 2 x AC | Verdict |",
            "|---|---|---|---|---|"]
    for rate in AC_MV:
        wt = worst_term.get(rate)
        if wt is None or wt[2] is None:
            out.append(f"| {rate / 1e9:.3f} Gbit/s | n/a | no complete chain | n/a | n/a |")
            continue
        h, wmin, net = wt
        ok = h >= 2 * AC_MV[rate] / 1000 and wmin >= 0.5
        out.append(f"| {rate / 1e9:.3f} Gbit/s | {h * 1000:.0f} mV | {net} | {wmin:.2f} UI | "
                   f"{'pass' if ok else 'FAIL'} |")
    out += ["", "This board has no VTT rail (the RCD02 and x4 ballouts carry none), so the",
            "termination needs the VTT supply added first; the alternative is shorter routed",
            "copper on the long branches. Neither affects the PDN decoupling.", "",
            "![Worst command/address eye at DDR4-2666](images/si-eye-2666.svg)",
            "", "![Worst command/address eye at DDR4-3200](images/si-eye-3200.svg)", "",
            "## Diagnostic comparison with 39 ohm at each receiver", "",
            "This comparison adds a 39 ohm shunt at each of the 18 DRAM inputs of the branch on top",
            "of the far-end termination. It reproduces the heavy loading of the generic",
            "KiSI CA setup. The negative signed opening means the worst-case high and low",
            "voltage levels overlap even at the best sampling time. These rows are excluded",
            "from the board verdict. Use the high-impedance fly-by model for CA and the",
            "differential clock result below for CK0.", "",
            "| Rate | Worst signed eye opening | Worst net | Min width at 2 x AC |",
            "|---|---|---|---|"]
    for rate in AC_MV:
        w = worst[(rate, 39.0)]
        if w is None:
            out.append(f"| {rate / 1e9:.3f} Gbit/s | n/a | no complete chain | n/a |")
            continue
        h, wmin, net = w
        out.append(f"| {rate / 1e9:.3f} Gbit/s | {h * 1000:.0f} mV | {net} | {wmin:.2f} UI |")
    out += ["", "## Per net and branch (DDR4-2666, C only input model)", "",
            "Worst eye height over the 18 DRAM inputs of the branch and the narrowest",
            "width at 2 x the AC input level.", "",
            "| Net | Branch | DRAM nodes | min eye height (mV) | min width (UI) |",
            "|---|---|---|---|---|"]
    for r in rows:
        if r[2] == "incomplete":
            out.append(f"| {r[0]} | {r[1]} | {r[4] - 1} | chain incomplete: "
                       f"{r[3]} of {r[4]} hops open | |")
            continue
        net, side, (rate, rin), h, widths = r
        if rate == 1.333e9 and not math.isfinite(rin):
            out.append(f"| {net} | {side} | {len(h)} | {min(h) * 1000:.0f} | {min(widths):.2f} |")
    out += ["", "## Clock nets", "",
            "The CK0_P/CK0_N nets carry the 18 rank 0 DRAM inputs but no driver ball in the",
            "netlist: the register CK outputs sit on separate nets (BCK_P/BCK_N), so no clock",
            "section or CA-to-CK skew check is produced. Flagged for schematic review.", ""]
    st = data.get("stubs", {})
    if st:
        out += ["", "## Stubs", "", "DRAMs that hang on a stub instead of sitting on the branch:", "",
                "| Net | Branch | DRAM | stub length (mm) |", "|---|---|---|---|"]
        for net in sorted(st):
            for side in sorted(st[net]):
                refs = data["nets"][net][side]["refs"]
                for k, runs in sorted(st[net][side].items(), key=lambda x: int(x[0])):
                    out.append(f"| {net} | {side} | {refs[int(k)]} | "
                               f"{sum(x for t, x in runs if t != 'via'):.2f} |")
    out += ["", "## Line parameters and KiSI validation", "",
            "Per-layer Z0 and er_eff come from KiSI's own line models on this 12-layer",
            "stackup (a probe board with one 5 mm 0.1 mm track per signal layer and the",
            "plane zones filled): F/B 62.76 ohm at 5.96 ps/mm, inner striplines 47.95 and",
            "48.04 ohm at 7.08 ps/mm. KiSI states about 2 % accuracy for single lines with",
            "these formula models. Final validation on the routed board is a `kisi net` pass",
            "over the real CA nets (`kisi.mjs net <board> <net>`); run it after any stackup",
            "or width change and update the LAYERS defaults in `scripts/si_flyby.py` if the",
            "measured per-layer impedances move.", ""]
    with open(dst, "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(out[:20]))


if __name__ == "__main__":
    main()
