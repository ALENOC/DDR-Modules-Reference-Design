"""Fly-by command/address eye per DRAM from the routed geometry.

Reads docs/flyby-sections.json (written from the board by flyby_sections.py)
and writes docs/si-flyby.md; both paths can be given on the command line. Line impedances per layer are the KiSI field solver values of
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

# KiSI field solver, routed 0.1 mm tracks (kisi net on A2, A3, ACT_N and CK0_P,
# 8-layer stackup): length weighted median per layer; er_eff from the field
# solver delay per mm (ca_bus.VEL: 6.06 ps/mm outer, 6.95 In2, 7.0 In4 and In5)
LAYERS = {
    "F.Cu": FB.Layer(z0=float(os.environ.get("Z_OUT", 50.0)), er_eff=3.38, cu_um=35),
    "B.Cu": FB.Layer(z0=float(os.environ.get("Z_OUT", 50.0)), er_eff=3.38, cu_um=35),
    "In2.Cu": FB.Layer(z0=float(os.environ.get("Z_IN2", 49.4)), er_eff=4.34, cu_um=15.2),
    "In4.Cu": FB.Layer(z0=float(os.environ.get("Z_IN4", 51.1)), er_eff=4.35, cu_um=15.2),
    "In5.Cu": FB.Layer(z0=float(os.environ.get("Z_IN", 53.4)), er_eff=4.40, cu_um=15.2),
}
AC_MV = {1.333e9: 100, 1.6e9: 90}   # JESD79-4 CA AC input level, DDR4-2666 uses AC100 here (conservative)


CK_RTERM = 36.0     # each clock leg ends in 36 ohm to the AC coupled common node


def stubs_of(data, net):
    return {int(k): v for k, v in data.get("stubs", {}).get(net, {}).items()}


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
        labels = data["order"][1:-1]
        loads = None
        kw = {"loads": loads} if loads else {}
        fbp = FB.FlyBy(sections=secs[0], layers=LAYERS, r_term=CK_RTERM, stubs=stubs_of(data, p), **kw)
        net = n
        loads = None
        kw = {"loads": loads} if loads else {}
        fbn = FB.FlyBy(sections=secs[1], layers=LAYERS, r_term=CK_RTERM, stubs=stubs_of(data, n), **kw)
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


def arrival_section(data, drv, widths, rate):
    """CA against CK0 flight time at every DRAM: the CK0 edge has to land inside
    the CA eye, so the skew is compared with half the eye width."""
    ui = 1.0 / rate
    ck = []
    for leg in ("CK0_P", "CK0_N"):
        sd = data["nets"].get(leg)
        if not sd or any(v is None for v in sd.values()):
            return ["", "## CA arrival against CK0", "", "CK0 is not fully routed."]
        fb = FB.FlyBy(sections=[sd[k] for k in sorted(sd, key=int)], layers=LAYERS, r_term=CK_RTERM,
                      stubs=stubs_of(data, leg))
        ck.append(FB.arrivals(fb, drv, rate))
    t_ck = [(a + b) / 2 for a, b in zip(*ck)]
    labels = data["order"][1:-1]
    out = ["", f"## CA arrival against CK0 (DDR4-{round(2e-6 * rate)})", "",
           "Flight time from the contact to every DRAM input (half way point of the step response,",
           "loading included) for each command/address net minus the mean of CK0_P and CK0_N at the",
           "same DRAM. With 1T timing the controller centres CA on the clock as seen at the contact, so",
           "a DRAM sees CK0 off the CA eye centre by this skew. Margin: half the eye width at 2 x AC",
           "minus the largest skew; below zero the clock edge falls outside the CA eye at that DRAM.", "",
           "| Net | largest skew (ps) | at | half eye width (ps) | margin (ps) |",
           "|---|---|---|---|---|"]
    for net, secs in sorted(data["nets"].items()):
        if net not in D.CA_TERMINATED:
            continue
        if any(v is None for v in secs.values()):
            out.append(f"| {net} | not a fly-by chain | | | |")
            continue
        fb = FB.FlyBy(sections=[secs[k] for k in sorted(secs, key=int)], layers=LAYERS,
                      stubs=stubs_of(data, net))
        t = FB.arrivals(fb, drv, rate)
        sk = [(t[k] - t_ck[k]) * 1e12 for k in range(1, len(t) - 1)]
        i = int(np.argmax(np.abs(sk)))
        half = widths.get(net, 0) * ui * 1e12 / 2
        out.append(f"| {net} | {sk[i]:+.0f} | {labels[i]} | {half:.0f} | {half - abs(sk[i]):+.0f} |")
    return out


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(DOCS, "flyby-sections.json")
    dst = sys.argv[2] if len(sys.argv) > 2 else os.path.join(DOCS, "si-flyby.md")
    data = json.load(open(src))
    order = data["order"]
    drv = FB.Driver()
    rows = []
    worst = {}
    ca_widths = {rate: {} for rate in AC_MV}
    for net, secs in sorted(data["nets"].items()):
        if net not in D.CA_TERMINATED:
            continue    # clocks below; RESET_N, ALERT_N: unterminated slow chains
        ks = sorted(int(k) for k in secs)
        if any(secs[str(k)] is None for k in ks):
            rows.append((net, None))
            continue
        sections = [secs[str(k)] for k in ks]
        for rate in (1.333e9, 1.6e9):
            for rin in (math.inf, 39.0):
                fb = FB.FlyBy(sections=sections, layers=LAYERS, r_in=rin, stubs=stubs_of(data, net))
                res, spu = FB.eyes(fb, drv, rate)
                h = [r[0] for r in res[1:-1]]          # DRAM nodes only
                widths = []
                need = 2 * AC_MV[rate] / 1000
                for _, hh in res[1:-1]:
                    widths.append(float(np.sum(hh >= need)) / spu)
                key = (rate, rin)
                rows.append((net, key, h, widths))
                if not math.isfinite(rin):
                    ca_widths[rate][net] = min(widths)
                w = worst.setdefault(key, [1e9, 1e9, None])
                if min(h) < w[0]:
                    w[0], w[2] = min(h), net
                w[1] = min(w[1], min(widths))
    out = ["# Fly-by command/address eyes", "",
           "Generated by `scripts/si_flyby.py` from the sections in `flyby-sections.json`, which",
           "`scripts/flyby_sections.py` reads from the board copper. A DRAM that hangs on a stub",
           "(copper shared by the segments before and after it) is modelled at the end of that stub.",
           "Model: lossy RLGC lines per routed layer run (KiSI field solver impedances of the",
           "0.1 mm tracks), 0.3 pF per via, 1.2 pF DRAM input plus 0.25 pF pad and fan-out per",
           "DRAM, 39 ohm to VTT at the far end, 34 ohm driver behind a 45 ohm motherboard trace",
           "(500 ps, 1 dB at Nyquist), Gaussian edge 150 ps (20 to 80 %). Worst case (peak",
           "distortion) eye, no jitter, no crosstalk, no equalisation. The 1.2 pF input",
           "load comes from KiSI's DDR4 CA profile. The clock uses a differential model.",
           "RESET_N and ALERT_N follow the same chain without end termination and are",
           "not part of this check.", "",
           "## Routed-board CA result", "",
           "The eight DRAM CA inputs are high impedance and the bus has one 39 ohm resistor",
           "to VTT per signal at the far end. The pass criterion is an eye height of at",
           "least 2 x the AC input level (200 mV at DDR4-2666, 180 mV at DDR4-3200) and",
           "a width of at least 0.5 UI at that level. This is a simulation screening criterion.", "",
           "| Rate | Worst eye height | Worst net | Min width at 2 x AC | Verdict |",
           "|---|---|---|---|---|"]
    for rate in AC_MV:
        h, wmin, net = worst[(rate, math.inf)]
        ok = h >= 2 * AC_MV[rate] / 1000 and wmin >= 0.5
        out.append(f"| {rate / 1e9:.3f} Gbit/s | {h * 1000:.0f} mV | {net} | {wmin:.2f} UI | "
                   f"{'pass' if ok else 'FAIL'} |")
    out += ["", "![Worst command/address eye at DDR4-2666](images/si-eye-2666.svg)",
            "", "![Worst command/address eye at DDR4-3200](images/si-eye-3200.svg)", "",
            "## Diagnostic comparison with 39 ohm at each receiver", "",
            "This comparison adds a 39 ohm shunt at each of the eight DRAM inputs on top",
            "of the far-end termination. It reproduces the heavy loading of the generic",
            "KiSI CA setup. The negative signed opening means the worst-case high and low",
            "voltage levels overlap even at the best sampling time. These rows are excluded",
            "from the board verdict. Use the high-impedance fly-by model for CA and the",
            "differential clock result below for CK0.", "",
            "| Rate | Worst signed eye opening | Worst net | Min width at 2 x AC |",
            "|---|---|---|---|"]
    for rate in AC_MV:
        h, wmin, net = worst[(rate, 39.0)]
        out.append(f"| {rate / 1e9:.3f} Gbit/s | {h * 1000:.0f} mV | {net} | {wmin:.2f} UI |")
    out += ["", "## Per net (DDR4-2666, C only input model)", "",
            "| Net | " + " | ".join(order[1:-1]) + " | min width UI |",
            "|---|" + "---|" * (len(order) - 2) + "---|"]
    for r in rows:
        if r[1] is None:
            out.append(f"| {r[0]} | not a fly-by chain |" + " |" * (len(order) - 2))
            continue
        net, (rate, rin), h, widths = r
        if rate == 1.333e9 and not math.isfinite(rin):
            out.append(f"| {net} | " + " | ".join(f"{x * 1000:.0f}" for x in h) + f" | {min(widths):.2f} |")
    out += clock_section(data, drv)
    for rate, name in ((1.333e9, "si-ca-skew.svg"), (1.6e9, "si-ca-skew-3200.svg")):
        out += arrival_section(data, drv, ca_widths[rate], rate)
        out += ["", f"![Loaded CA to CK0 skew at DDR4-{round(2e-6 * rate)}](images/{name})"]
    st = data.get("stubs", {})
    if st:
        out += ["", "## Stubs", "", "DRAMs that hang on a stub instead of sitting on the chain:", "",
                "| Net | DRAM | stub length (mm) |", "|---|---|---|"]
        for net in sorted(st):
            for k, runs in sorted(st[net].items(), key=lambda x: int(x[0])):
                out.append(f"| {net} | {order[int(k)]} | {sum(x for t, x in runs if t != 'via'):.2f} |")
    with open(dst, "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(out[:20]))


if __name__ == "__main__":
    main()
