"""Power distribution network (PDN) AC impedance analysis for VDD and VTT.

Builds a lumped+distributed RLC impedance model (10 kHz to 1 GHz) directly from
the capacitor BOM in design.py and the 8-layer stackup in gen_pcb.py, including
MLCC voltage derating, ESR, ESL, mounting pad+via loop inductance, plane
cavity capacitance (In1 GND - In3 VDD - In6 GND), and host socket/VRM feed
inductance.

Outputs docs/si-pdn.md and docs/images/si-pdn.svg.
"""

import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import design as D  # noqa: E402
import gen_pcb as G  # noqa: E402

DOCS = os.path.join(os.path.dirname(D.HERE), "docs")
IMG_DIR = os.path.join(DOCS, "images")
FONT = 'font-family="Helvetica, Arial, sans-serif"'

MLCC_SPECS = {
    ("100n", "C_0402"): dict(
        c_eff=80e-9,
        esr=0.015,
        esl=0.35e-9,
        loop=0.45e-9,
        desc="0402 100nF X7R",
    ),
    ("1u", "C_0402"): dict(
        c_eff=0.65e-6,
        esr=0.008,
        esl=0.40e-9,
        loop=0.48e-9,
        desc="0402 1uF X5R",
    ),
    ("10u", "C_0603"): dict(
        c_eff=5.5e-6,
        esr=0.004,
        esl=0.60e-9,
        loop=0.65e-9,
        desc="0603 10uF X5R",
    ),
}


def cap_key(p):
    fp = "C_0603" if "0603" in p.footprint else "C_0402"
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


def plane_cavity_c():
    e0 = 8.854e-12
    er = 4.4
    area_m2 = (133.35 * 26.0 * 1e-6) * 0.82
    d_top = (0.10 + 0.0152 + 0.20) * 1e-3
    d_bot = (0.09 + 0.0152 + 0.613 + 0.0152 + 0.10) * 1e-3
    return e0 * er * area_m2 * (1.0 / d_top + 1.0 / d_bot)


def simulate_rail(f, rail, vrm_r, vrm_l):
    w = 2 * np.pi * f
    counts = count_rail_caps(rail)
    y = 1.0 / (vrm_r + 1j * w * vrm_l)
    for k, n in counts.items():
        sp = MLCC_SPECS[k]
        y = y + cap_admittance(w, sp["c_eff"], sp["esr"], sp["esl"] + sp["loop"], n)
    if rail == "VDD":
        cp = plane_cavity_c()
        l_spr = 12e-12
        y = y + 1.0 / (0.015 + 1j * (w * l_spr - 1.0 / (w * cp)))
    else:
        cp = 0.0
    return 1.0 / y, counts, cp


def save_svg(f, z_vdd, z_vtt, zt_vdd, zt_vtt, path):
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
        out.append(f'<text x="{xp:.1f}" y="{y1 + 18:.1f}" font-size="12" text-anchor="middle" fill="#222" {FONT}>{lab}</text>')
    for yv, lab in yticks:
        _, yp = px(xr[0], yv)
        out.append(f'<path d="M{x0:.1f} {yp:.1f} L{x1:.1f} {yp:.1f}" fill="none" stroke="#e5e5e5"/>')
        out.append(f'<text x="{x0 - 8:.1f}" y="{yp + 4:.1f}" font-size="12" text-anchor="end" fill="#222" {FONT}>{lab}</text>')
    out.append(f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" fill="none" stroke="#555"/>')

    def pline(vals, colour, width=2.0, dash=None):
        pts = " ".join(f"{px(math.log10(fv), max(yr[0], min(yr[1], math.log10(zv))))[0]:.1f},"
                       f"{px(math.log10(fv), max(yr[0], min(yr[1], math.log10(zv))))[1]:.1f}"
                       for fv, zv in zip(f, vals))
        ex = f' stroke-dasharray="{dash}"' if dash else ""
        out.append(f'<polyline points="{pts}" fill="none" stroke="{colour}" stroke-width="{width}" stroke-opacity="1.0"{ex} clip-path="url(#plot)"/>')

    pline(np.full_like(f, zt_vdd), "#1f77b4", 1.3, "6 4")
    pline(np.full_like(f, zt_vtt), "#ff7f0e", 1.3, "6 4")
    pline(np.abs(z_vdd), "#1f77b4", 2.2)
    pline(np.abs(z_vtt), "#ff7f0e", 2.2)

    out.append(f'<text x="{(x0 + x1) / 2:.1f}" y="{h - 10}" font-size="13" text-anchor="middle" fill="#222" {FONT}>frequency (Hz)</text>')
    ym = (y0 + y1) / 2
    out.append(f'<text x="16" y="{ym:.1f}" font-size="13" text-anchor="middle" fill="#222" transform="rotate(-90 16 {ym:.1f})" {FONT}>PDN impedance |Z|</text>')
    out.append(f'<text x="{w / 2:.1f}" y="24" font-size="15" font-weight="bold" text-anchor="middle" fill="#222" {FONT}>DIMM PCB PDN impedance profile (VDD and VTT, 10 kHz - 1 GHz)</text>')

    lx, ly = 96, 62
    items = [
        ("#1f77b4", None, "VDD PCB PDN |Z| (40 MLCCs + In1/In3/In6 planes)"),
        ("#1f77b4", "6 4", f"VDD Z_target ({zt_vdd * 1000:.0f} mOhm, +/-5% at 1.2 A step)"),
        ("#ff7f0e", None, "VTT PCB PDN |Z| (8 MLCCs)"),
        ("#ff7f0e", "6 4", f"VTT Z_target ({zt_vtt * 1000:.0f} mOhm, +/-5% at 0.35 A step)"),
    ]
    out.append(f'<rect x="{lx - 8}" y="{ly - 14}" width="355" height="{18 * len(items) + 8}" fill="#fff" fill-opacity="0.9" stroke="#ccc"/>')
    for i, (col, dsh, lab) in enumerate(items):
        yy = ly + 18 * i
        ex = f' stroke-dasharray="{dsh}"' if dsh else ""
        out.append(f'<path d="M{lx} {yy - 4} L{lx + 24} {yy - 4}" fill="none" stroke="{col}" stroke-width="2"{ex}/>')
        out.append(f'<text x="{lx + 32}" y="{yy}" font-size="12" fill="#222" {FONT}>{lab}</text>')
    out.append("</svg>")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fp:
        fp.write("\n".join(out) + "\n")


def main():
    f = np.logspace(4, 9, 500)
    zt_vdd = 0.050
    z_vdd, c_vdd, cp_vdd = simulate_rail(f, "VDD", 0.004, 0.35e-9)
    zt_vtt = 0.085
    z_vtt, c_vtt, _ = simulate_rail(f, "VTT", 0.025, 1.8e-9)

    os.makedirs(DOCS, exist_ok=True)
    save_svg(f, z_vdd, z_vtt, zt_vdd, zt_vtt, os.path.join(IMG_DIR, "si-pdn.svg"))

    def band_max(z, f0, f1):
        m = (f >= f0) & (f <= f1)
        idx = np.argmax(np.abs(z[m]))
        return float(np.abs(z[m])[idx]), float(f[m][idx])

    vdd_lo, vdd_lo_f = band_max(z_vdd, 1e5, 1e8)
    vdd_hi, vdd_hi_f = band_max(z_vdd, 1e8, 5e8)
    vtt_lo, vtt_lo_f = band_max(z_vtt, 1e5, 1e8)
    vtt_hi, vtt_hi_f = band_max(z_vtt, 1e8, 5e8)

    lines = [
        "# Power distribution network (PDN) impedance screening",
        "",
        "Generated by `scripts/si_pdn.py` from the decoupling BOM in `scripts/design.py` and the",
        "8-layer stackup in `scripts/gen_pcb.py`. Uses typical X5R/X7R MLCC parasitics with DC-bias",
        "capacitance derating (`80 nF` for 0402 `100n`, `650 nF` for 0402 `1u`, `5.5 uF` for 0603 `10u`)",
        "and estimated pad/via loop inductance (`0.45 to 0.65 nH` per capacitor) in parallel with the",
        "In1 to In3 to In6 plane cavity capacitance.",
        "",
        "> Pre-production lumped+cavity model (without motherboard VRM impedance or DRAM on-die `C_die`);",
        "> on-die capacitance further damps `> 200 MHz` PCB/package resonance on the real DRAM.",
        "",
        "## Decoupling inventory",
        "",
        "| Rail | 0402 100nF | 0402 1uF | 0603 10uF | Inter-plane C | Target Z (`<= 100 MHz`) |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
        f"| VDD (1.2 V) | {c_vdd.get(('100n', 'C_0402'), 0)} | {c_vdd.get(('1u', 'C_0402'), 0)} | {c_vdd.get(('10u', 'C_0603'), 0)} | {cp_vdd * 1e9:.2f} nF | {zt_vdd * 1000:.0f} mOhm |",
        f"| VTT (0.6 V) | {c_vtt.get(('100n', 'C_0402'), 0)} | {c_vtt.get(('1u', 'C_0402'), 0)} | {c_vtt.get(('10u', 'C_0603'), 0)} | - | {zt_vtt * 1000:.0f} mOhm |",
        "",
        "## Impedance summary",
        "",
        "| Rail | Z_target | Peak |Z| (100 kHz - 100 MHz) | Peak |Z| (100 MHz - 500 MHz) | 100 kHz - 100 MHz |",
        "| --- | ---: | ---: | ---: | --- |",
        f"| VDD | {zt_vdd * 1000:.0f} mOhm | {vdd_lo * 1000:.1f} mOhm @ {vdd_lo_f / 1e6:.1f} MHz | {vdd_hi * 1000:.1f} mOhm @ {vdd_hi_f / 1e6:.0f} MHz | {'pass' if vdd_lo <= zt_vdd else 'WARN'} |",
        f"| VTT | {zt_vtt * 1000:.0f} mOhm | {vtt_lo * 1000:.1f} mOhm @ {vtt_lo_f / 1e6:.1f} MHz | {vtt_hi * 1000:.1f} mOhm @ {vtt_hi_f / 1e6:.0f} MHz | {'pass' if vtt_lo <= zt_vtt else 'WARN'} |",
        "",
        "![PDN impedance profile](images/si-pdn.svg)",
    ]
    with open(os.path.join(DOCS, "si-pdn.md"), "w") as fp:
        fp.write("\n".join(lines) + "\n")
    print(f"VDD peak 0.1-100 MHz: {vdd_lo * 1000:.1f} mOhm @ {vdd_lo_f / 1e6:.1f} MHz (target {zt_vdd * 1000:.0f} mOhm)")
    print(f"VTT peak 0.1-100 MHz: {vtt_lo * 1000:.1f} mOhm @ {vtt_lo_f / 1e6:.1f} MHz (target {zt_vtt * 1000:.0f} mOhm)")


if __name__ == "__main__":
    main()
