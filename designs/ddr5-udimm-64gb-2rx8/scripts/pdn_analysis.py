#!/usr/bin/env python3
"""Geometry/BOM-based PDN AC impedance screening for the DDR5 UDIMM 64GB 2Rx8.

Rails: VDD (1.1 V), VDDQ (1.1 V), VPP (1.8 V). Builds a lumped + distributed
RLC admittance model (10 kHz - 1 GHz) from the decoupling BOM in design.py and
the 10-layer stackup in gen_pcb.py, including MLCC DC-bias derating, ESR/ESL,
mounting pad+via loop inductance, plane cavity capacitance (In1/In3/In4/In5/
In6/In8 planes) and PMIC feed impedance.

Outputs docs/si-pdn.md, docs/si/pdn.json and docs/images/si-pdn.svg.
Deterministic, read-only with respect to the PCB.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import design as D  # noqa: E402

ROOT = os.path.dirname(HERE)
DOCS = os.path.join(ROOT, "docs")
IMG_DIR = os.path.join(DOCS, "images")
OUT_MD = os.path.join(DOCS, "si-pdn.md")
OUT_JSON = os.path.join(DOCS, "si", "pdn.json")
OUT_SVG = os.path.join(IMG_DIR, "si-pdn.svg")

# 10-layer stackup (gen_pcb.py): dielectric thickness between adjacent layers
LAYER_NAMES = ("F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "In5.Cu",
               "In6.Cu", "In7.Cu", "In8.Cu", "B.Cu")
DIELECTRIC_MM = (0.052, 0.075, 0.115, 0.185, 0.190, 0.185, 0.115, 0.075, 0.052)
ER = 4.1
CU_INNER_MM = 0.017

# plane layer index (in LAYER_NAMES) for each rail / gnd
PLANE_LAYER = {"VDD": 3, "VDDQ": 6, "VPP": 4}   # In3, In6, In4
GND_LAYERS = (1, 5, 8)                           # In1, In5, In8

# MLCC specs with DC-bias derating (typical X5R/X7R values)
MLCC_SPECS = {
    ("100n", "C_0402"): dict(c_eff=80e-9, esr=0.015, esl=0.35e-9, loop=0.45e-9,
                             desc="0402 100nF X7R"),
    # 0402 parts of the distributed capacitance the PMIC data sheet asks for, at 1.1 to 1.8 V bias
    ("22u 6.3V", "C_0402"): dict(c_eff=8e-6, esr=0.005, esl=0.40e-9, loop=0.48e-9, desc="0402 22uF X5R"),
    ("10u 6.3V", "C_0402"): dict(c_eff=4e-6, esr=0.006, esl=0.40e-9, loop=0.48e-9, desc="0402 10uF X5R"),
    ("1u", "C_0402"): dict(c_eff=650e-9, esr=0.008, esl=0.40e-9, loop=0.48e-9,
                           desc="0402 1uF X5R"),
    ("47u 6.3V", "C_0805"): dict(c_eff=20e-6, esr=0.006, esl=0.75e-9, loop=0.85e-9,
                                 desc="0805 47uF X5R (derated)"),
}

# PMIC feed: RTQ5132 buck outputs through L1/L2/L3; above the loop bandwidth
# the feed impedance is trace+via level (estimate, as in the DDR4 reference).
VRM = {"VDD": (0.004, 0.5e-9), "VDDQ": (0.004, 0.5e-9), "VPP": (0.010, 1.0e-9)}


def cap_key(p):
    fp = "C_0805" if "0805" in p.footprint else ("C_0603" if "0603" in p.footprint else "C_0402")
    return p.value, fp


def count_rail_caps(rail):
    counts = {}
    for p in D.PARTS:
        if not p.ref.startswith("C"):
            continue
        pins = set(p.pins.values())
        if pins == {rail, "GND"}:
            k = cap_key(p)
            counts[k] = counts.get(k, 0) + 1
    return counts


def cap_admittance(w, c_eff, esr, esl_tot, count):
    if count <= 0:
        return np.zeros_like(w, dtype=complex)
    z = esr + 1j * (w * esl_tot - 1.0 / (w * c_eff))
    return count / z


def _dielectric_gap(top_layer, bot_layer):
    """Sum of dielectric thicknesses + inner copper between two layer indices."""
    lo, hi = sorted((top_layer, bot_layer))
    d = sum(DIELECTRIC_MM[lo:hi])
    return (d + CU_INNER_MM) * 1e-3


def plane_cavity_c(rail, area_mm2):
    """Parallel-plate cavity capacitance from the rail plane to nearest GND planes."""
    e0 = 8.854e-12
    rl = PLANE_LAYER[rail]
    area_m2 = area_mm2 * 1e-6
    c = 0.0
    for g in GND_LAYERS:
        if g == rl:
            continue
        d = _dielectric_gap(rl, g)
        c += e0 * ER * area_m2 / d
    return c


def simulate_rail(f, rail, area_mm2):
    w = 2 * np.pi * f
    counts = count_rail_caps(rail)
    vrm_r, vrm_l = VRM[rail]
    y = 1.0 / (vrm_r + 1j * w * vrm_l)
    mount_l_sum = 0.0
    mount_n = 0
    for k, n in counts.items():
        sp = MLCC_SPECS[k]
        y = y + cap_admittance(w, sp["c_eff"], sp["esr"], sp["esl"] + sp["loop"], n)
        mount_l_sum += n * (sp["esl"] + sp["loop"])
        mount_n += n
    cp = plane_cavity_c(rail, area_mm2)
    l_spr = 12e-12
    y = y + 1.0 / (0.015 + 1j * (w * l_spr - 1.0 / (w * cp)))
    z = 1.0 / y
    avg_mount_l = mount_l_sum / mount_n if mount_n else 0.0
    return z, counts, cp, avg_mount_l


def band_max(z, f, f0, f1):
    m = (f >= f0) & (f <= f1)
    idx = int(np.argmax(np.abs(z[m])))
    return float(np.abs(z[m])[idx]), float(f[m][idx])


def peak_overall(z, f):
    idx = int(np.argmax(np.abs(z)))
    return float(np.abs(z)[idx]), float(f[idx])


def cavity_resonance_mhz():
    """Dominant half-wave resonance of the plane cavity (long card dimension)."""
    v = 3e8 / math.sqrt(ER)
    return v / (2 * D.CARD_W * 1e-3) / 1e6


def save_svg(f, zs, path):
    w, h = 760, 440
    x0, y0, x1, y1 = 78, 42, 735, 390
    xr = (4.0, 9.0)
    yr = (-3.0, 0.5)

    def px(x, y):
        fx = (x - xr[0]) / (xr[1] - xr[0])
        fy = (y - yr[0]) / (yr[1] - yr[0])
        return x0 + fx * (x1 - x0), y1 - fy * (y1 - y0)

    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<defs><clipPath id="plot"><rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}"/></clipPath></defs>',
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
    ]
    xticks = [(4, "10k"), (5, "100k"), (6, "1M"), (7, "10M"), (8, "100M"), (9, "1G")]
    yticks = [(-3, "1 mOhm"), (-2, "10 mOhm"), (-1, "100 mOhm"), (0, "1 Ohm")]
    for xv, lab in xticks:
        xp, _ = px(xv, yr[0])
        out.append(f'<path d="M{xp:.1f} {y0:.1f} L{xp:.1f} {y1:.1f}" fill="none" stroke="#e5e5e5"/>')
        out.append(f'<text x="{xp:.1f}" y="{y1 + 18:.1f}" font-size="12" text-anchor="middle" fill="#222"> {lab}</text>')
    for yv, lab in yticks:
        _, yp = px(xr[0], yv)
        out.append(f'<path d="M{x0:.1f} {yp:.1f} L{x1:.1f} {yp:.1f}" fill="none" stroke="#e5e5e5"/>')
        out.append(f'<text x="{x0 - 8:.1f}" y="{yp + 4:.1f}" font-size="12" text-anchor="end" fill="#222">{lab}</text>')
    out.append(f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" fill="none" stroke="#555"/>')
    colours = {"VDD": "#1f77b4", "VDDQ": "#2ca02c", "VPP": "#d62728"}
    for rail, z in zs.items():
        pts = " ".join(
            f"{px(math.log10(fv), max(yr[0], min(yr[1], math.log10(max(zv, 1e-6)))))[0]:.1f},"
            f"{px(math.log10(fv), max(yr[0], min(yr[1], math.log10(max(zv, 1e-6)))))[1]:.1f}"
            for fv, zv in zip(f, np.abs(z)))
        out.append(f'<polyline points="{pts}" fill="none" stroke="{colours[rail]}" stroke-width="2.2" clip-path="url(#plot)"/>')
    out.append(f'<text x="{(x0 + x1) / 2:.1f}" y="{h - 10}" font-size="13" text-anchor="middle" fill="#222">frequency (Hz)</text>')
    ym = (y0 + y1) / 2
    out.append(f'<text x="16" y="{ym:.1f}" font-size="13" text-anchor="middle" fill="#222" transform="rotate(-90 16 {ym:.1f})">PDN impedance |Z|</text>')
    out.append(f'<text x="{w / 2:.1f}" y="24" font-size="15" font-weight="bold" text-anchor="middle" fill="#222">DDR5 UDIMM PCB PDN impedance (VDD / VDDQ / VPP, 10 kHz - 1 GHz)</text>')
    lx, ly = 96, 62
    items = [(colours[r], f"{r} PCB PDN |Z|") for r in ("VDD", "VDDQ", "VPP")]
    out.append(f'<rect x="{lx - 8}" y="{ly - 14}" width="220" height="{18 * len(items) + 8}" fill="#fff" fill-opacity="0.9" stroke="#ccc"/>')
    for i, (col, lab) in enumerate(items):
        yy = ly + 18 * i
        out.append(f'<path d="M{lx} {yy - 4} L{lx + 24} {yy - 4}" fill="none" stroke="{col}" stroke-width="2"/>')
        out.append(f'<text x="{lx + 32}" y="{yy}" font-size="12" fill="#222">{lab}</text>')
    out.append("</svg>")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fp:
        fp.write("\n".join(out) + "\n")


def main():
    f = np.logspace(4, 9, 500)
    area_mm2 = D.CARD_W * D.CARD_H * 0.8
    rails = ("VDD", "VDDQ", "VPP")
    zs, inv = {}, {}
    for rail in rails:
        z, counts, cp, avg_l = simulate_rail(f, rail, area_mm2)
        zs[rail] = z
        inv[rail] = {"counts": {f"{k[0]} {k[1]}": v for k, v in counts.items()},
                     "cavity_c_nf": cp * 1e9, "avg_mount_l_nh": avg_l * 1e9}

    # target impedance from stated assumptions: 5% ripple on a 1 A (VDD/VDDQ)
    # or 0.2 A (VPP) transient step
    zt = {"VDD": 0.055, "VDDQ": 0.055, "VPP": 0.45}

    os.makedirs(DOCS, exist_ok=True)
    save_svg(f, zs, OUT_SVG)

    lines = [
        "# Power distribution network (PDN) impedance screening",
        "",
        "Generated by `scripts/pdn_analysis.py` from the decoupling BOM in "
        "`scripts/design.py` and the 10-layer stackup in `scripts/gen_pcb.py`. "
        "Lumped + distributed RLC model, 10 kHz - 1 GHz, with MLCC DC-bias "
        "derating (`8 uF` for 0402 `22u`, `4 uF` for 0402 `10u`, `20 uF` for "
        "0805 `47u`), ESR/ESL and pad/via loop inductance (`0.45-0.85 nH`), in "
        "parallel with the plane cavity capacitance of the In1/In3/In4/In5/In6/In8 "
        "planes (FR4, er 4.1).",
        "",
        "> Pre-production lumped+cavity model (no motherboard VRM impedance, no "
        "DRAM on-die capacitance); on-die C further damps the >200 MHz "
        "PCB/package resonance on the real DRAM.",
        "",
        "## Decoupling inventory",
        "",
        "| Rail | 0402 10uF | 0402 22uF | 0805 47uF | Inter-plane C | Avg mounting L | Target Z |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for rail in rails:
        c = inv[rail]["counts"]
        lines.append(
            f"| {rail} | {c.get('10u 6.3V C_0402', 0)} | {c.get('22u 6.3V C_0402', 0)} | "
            f"{c.get('47u 6.3V C_0805', 0)} | {inv[rail]['cavity_c_nf']:.2f} nF | "
            f"{inv[rail]['avg_mount_l_nh']:.2f} nH | {zt[rail] * 1000:.0f} mOhm |")
    lines.append("")
    lines.append("Target Z assumption: +/-5% ripple on a 1 A step (VDD/VDDQ, "
                 "1.1 V) or 0.2 A step (VPP, 1.8 V).")
    lines.append("")
    lines.append("## Impedance summary")
    lines.append("")
    lines.append("| Rail | Peak abs(Z) (100 kHz - 100 MHz) | Peak abs(Z) (100 MHz - 500 MHz) | Peak abs(Z) overall | Cavity half-wave |")
    lines.append("| --- | ---: | ---: | ---: | ---: |")
    for rail in rails:
        z = zs[rail]
        lo, lo_f = band_max(z, f, 1e5, 1e8)
        hi, hi_f = band_max(z, f, 1e8, 5e8)
        ov, ov_f = peak_overall(z, f)
        res = cavity_resonance_mhz()
        lines.append(
            f"| {rail} | {lo * 1000:.1f} mOhm @ {lo_f / 1e6:.1f} MHz | "
            f"{hi * 1000:.1f} mOhm @ {hi_f / 1e6:.0f} MHz | "
            f"{ov * 1000:.1f} mOhm @ {ov_f / 1e6:.0f} MHz | {res:.0f} MHz |")
    lines.append("")
    lines.append("![PDN impedance profile](images/si-pdn.svg)")
    lines.append("")
    lines.append("Above ~200 MHz the profile is dominated by the lumped cavity/"
                 "ESL anti-resonance of this screening model; treat those peaks as "
                 "indicative, not as measured impedance.")
    lines.append("")
    lines.append("## Weak points")
    lines.append("")
    # PMIC-to-DRAM distance (board coordinates: ORIGIN offset + design placement)
    ux, uy = D.PLACEMENT["U17"][0], D.PLACEMENT["U17"][1]
    dists = []
    for i in range(1, 17):
        ref = f"U{i}"
        x, y = D.PLACEMENT[ref][0], D.PLACEMENT[ref][1]
        dists.append((ref, math.hypot(x - ux, y - uy)))
    dists.sort(key=lambda t: -t[1])
    far = dists[:4]
    lines.append(
        f"The PMIC (U17) sits at design x={ux:.1f}; the farthest DRAM loads are "
        + ", ".join(f"{r} ({d:.1f} mm)" for r, d in far)
        + ". U1/U9 (Channel A, rank 0/1) are the weak points: their local decaps "
        "must supply the transient current across the longest plane spreading "
        "path, so the effective mounting + spreading inductance there is the "
        "highest on the module. Channel B U8/U16 are the next-farthest loads.")
    lines.append("")
    with open(OUT_MD, "w") as fp:
        fp.write("\n".join(lines) + "\n")
    payload = {"rails": {r: {"z_peak_lo_mohm": band_max(zs[r], f, 1e5, 1e8)[0] * 1000,
                             "z_peak_lo_mhz": band_max(zs[r], f, 1e5, 1e8)[1] / 1e6,
                             "z_peak_hi_mohm": band_max(zs[r], f, 1e8, 5e8)[0] * 1000,
                             "z_peak_hi_mhz": band_max(zs[r], f, 1e8, 5e8)[1] / 1e6,
                             "z_peak_overall_mohm": peak_overall(zs[r], f)[0] * 1000,
                             "z_peak_overall_mhz": peak_overall(zs[r], f)[1] / 1e6}
                          for r in rails},
               "inventory": inv, "target_z_mohm": {r: zt[r] * 1000 for r in rails},
               "plane_area_mm2": area_mm2,
               "cavity_halfwave_mhz": cavity_resonance_mhz()}
    os.makedirs(os.path.dirname(OUT_JSON), exist_ok=True)
    with open(OUT_JSON, "w") as fp:
        json.dump(payload, fp, indent=1, sort_keys=True)
    for rail in rails:
        lo, lo_f = band_max(zs[rail], f, 1e5, 1e8)
        print(f"{rail} peak 0.1-100 MHz: {lo * 1000:.1f} mOhm @ {lo_f / 1e6:.1f} MHz "
              f"(target {zt[rail] * 1000:.0f} mOhm)")


if __name__ == "__main__":
    main()
