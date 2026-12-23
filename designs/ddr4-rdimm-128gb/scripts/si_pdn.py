"""Power distribution network (PDN) AC impedance and DC checks for VDD, VTT, VPP and VDDSPD.

Builds a lumped+distributed RLC impedance model (10 kHz to 1 GHz) from the
capacitors actually on the board (C1..C48 on VDD/GND, counted from the pads), the
12-layer stackup of gen_pcb.STACKUP and the plane areas. VDD is on In4 only, so
there are two cavities: In1 GND to In4 VDD and In4 VDD to In7 GND2; their
capacitance uses the series permittivity of the dielectrics between the planes.
In10 carries VPP with VTT regions. The VTT DC resistance is gen_pcb.vtt_resistance
evaluated on the VTT regions found on the board.

usage: si_pdn.py [--board PCB] [--out DIR]
Outputs si-pdn.md, si-pdn.json and images/si-pdn.svg in DIR (default docs/).
"""

import argparse
import io
import json
import math
import os
import re
import sys
from contextlib import redirect_stdout

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import design as D  # noqa: E402
import gen_pcb as G  # noqa: E402
import si_flyby as S  # noqa: E402
import pcbnew as P  # noqa: E402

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


def cap_key(value, footprint):
    fp = "C_0603" if "0603" in footprint else "C_0402"
    return value, fp


def board_caps(board):
    """Capacitors on the board by rail: {rail: {(value, footprint): count}, ...} and
    the reference lists, from the pad nets of every Cn footprint."""
    counts, refs = {}, {}
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if not re.fullmatch(r"C\d+", ref):
            continue
        nets = {p.GetNetname() for p in fp.Pads()}
        rail = (nets - {"GND"})
        if len(rail) != 1 or "GND" not in nets:
            continue
        rail = rail.pop()
        k = cap_key(fp.GetValue(), str(fp.GetFPID().GetLibItemName()))
        counts.setdefault(rail, {})
        counts[rail][k] = counts[rail].get(k, 0) + 1
        refs.setdefault(rail, []).append(ref)
    return counts, refs


def design_caps():
    """The same inventory from design.PARTS (used when no board is given)."""
    counts, refs = {}, {}
    for p in D.PARTS:
        if not p.ref.startswith("C"):
            continue
        nets = set(p.pins.values())
        rail = nets - {"GND"}
        if len(rail) != 1 or "GND" not in nets:
            continue
        rail = rail.pop()
        k = cap_key(p.value, p.footprint)
        counts.setdefault(rail, {})
        counts[rail][k] = counts[rail].get(k, 0) + 1
        refs.setdefault(rail, []).append(p.ref)
    return counts, refs


def stackup_between(a, b):
    """Dielectric thickness (mm) and series permittivity between two planes: the
    sum of d_i over the sum of d_i / er_i of the dielectric layers in between
    (copper layers of the signal planes in between are left out of the sum)."""
    rows = [r for r in S.stackup_layers()]
    names = [r["name"] for r in rows]
    seg = [r for r in rows[names.index(a) + 1:names.index(b)] if r["er"]]
    d = sum(r["t"] for r in seg)
    er = d / sum(r["t"] / r["er"] for r in seg)
    return d, er


def plane_cavities(area_m2):
    """[(name, d mm, er, C F)] for In3-In5 and In5-In8. VDD is on In5 only."""
    e0 = 8.854e-12
    out = []
    for name, a, b in (("In3 GND - In5 VDD", "In3.Cu", "In5.Cu"), ("In5 VDD - In8 GND", "In5.Cu", "In8.Cu")):
        d, er = stackup_between(a, b)
        out.append((name, d, er, e0 * er * area_m2 / (d * 1e-3)))
    return out


def zone_area_m2(board, net, layer_name):
    """Filled copper area of the zones of a net on a layer (m2), or None if unfilled."""
    lid = board.GetLayerID(layer_name)
    tot = 0.0
    filled = False
    for z in board.Zones():
        if z.GetNetname() == net and z.IsOnLayer(lid):
            ps = z.GetFilledPolysList(lid)
            if ps.OutlineCount():
                filled = True
                tot += ps.Area() / 1e12     # nm2 to mm2
    return tot * 1e-6 if filled else None


def cap_admittance(w, c_eff, esr, esl_tot, count):
    if count <= 0:
        return np.zeros_like(w, dtype=complex)
    z = esr + 1j * (w * esl_tot - 1.0 / (w * c_eff))
    return count / z


def plane_cavity_c():
    # Two GND-VDD cavities in the 14-layer stackup: In3-In5 over one signal layer and
    # In5-In8 over two, so the plate distance is the
    # full dielectric stack between the planes (screening estimate).
    e0 = 8.854e-12
    er = 4.4
    area_m2 = (133.35 * 31.25 * 1e-6) * 0.82
    d_top = (0.10 + 0.0152 + 0.075) * 1e-3                    # In3 GND - In5 VDD
    d_bot = (0.10 + 0.0152 + 0.075 + 0.0152 + 0.10) * 1e-3    # In5 VDD - In8 GND
    return e0 * er * area_m2 * (1.0 / d_top + 1.0 / d_bot)


def simulate_rail(f, counts, vrm_r, vrm_l, cavity_c=0.0):
    w = 2 * np.pi * f
    y = 1.0 / (vrm_r + 1j * w * vrm_l)
    for k, n in counts.items():
        sp = MLCC_SPECS[k]
        y = y + cap_admittance(w, sp["c_eff"], sp["esr"], sp["esl"] + sp["loop"], n)
    if cavity_c:
        l_spr = 12e-12
        y = y + 1.0 / (0.015 + 1j * (w * l_spr - 1.0 / (w * cavity_c)))
    return 1.0 / y


def save_svg(f, z_vdd, zt_vdd, n_caps, path, step_a=3.62):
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
    pline(np.abs(z_vdd), "#1f77b4", 2.2)

    out.append(f'<text x="{(x0 + x1) / 2:.1f}" y="{h - 10}" font-size="13" text-anchor="middle" fill="#222" {FONT}>frequency (Hz)</text>')
    ym = (y0 + y1) / 2
    out.append(f'<text x="16" y="{ym:.1f}" font-size="13" text-anchor="middle" fill="#222" transform="rotate(-90 16 {ym:.1f})" {FONT}>PDN impedance |Z|</text>')
    out.append(f'<text x="{w / 2:.1f}" y="24" font-size="15" font-weight="bold" text-anchor="middle" fill="#222" {FONT}>RDIMM PCB PDN impedance profile (VDD, 10 kHz - 1 GHz)</text>')

    lx, ly = 96, 62
    items = [
        ("#1f77b4", None, f"VDD PCB PDN |Z| ({n_caps} MLCCs + In1/In4/In7 planes)"),
        ("#1f77b4", "6 4", f"VDD Z_target ({zt_vdd * 1000:.1f} mOhm, 5% at {step_a:.2f} A step)"),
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


# Z target derivation (assumptions, not datasheet limits): the VDD window is 1.2 V +/- 5 %
# (JESD79-4), all of it given to the module PDN (60 mV); the transient is one package
# rank (18 x4 3DS stacks) stepping from precharge standby to burst write. Currents are
# the 4-high x4 limits at DDR4-3200, Micron 3DS datasheet Table 40 (m3ds.txt line 3553:
# IDD4W 270 mA, line 3545: IDD2N 69 mA).
VDD_NOM, VDD_TOL = 1.2, 0.05
IDD4W_MA, IDD2N_MA, PKG_PER_RANK = 270.0, 69.0, 18
# VTT: 64 terminations of 28.7 ohm to VTT 0.6 V behind the register driver (14 ohm, strong output)
R_TERM, R_DRV, VTT_NOM = 28.7, 14.0, 0.6


def board_vtt_regions(board, snap=0.6):
    """The VTT rectangles as built: gen_pcb.VTT_REGIONS with every edge snapped to the
    nearest vertex coordinate of the VTT zone outline on the board (within snap mm).
    The regions in gen_pcb can move at build time (fix_vtt_regions); the board holds
    the final outline, one polygon that is the union of the rectangles."""
    xs, ys, nverts = set(), set(), 0
    for z in board.Zones():
        if z.GetNetname() == "VTT":
            ol = z.Outline()
            for i in range(ol.OutlineCount()):
                for p in ol.COutline(i).CPoints():
                    xs.add(round(p.x / 1e6 - G.OX, 3))
                    ys.add(round(p.y / 1e6 - G.OY, 3))
                    nverts += 1

    def near(v, cands):
        if not cands:
            return v
        c = min(cands, key=lambda c: abs(c - v))
        return c if abs(c - v) <= snap else v
    out = {n: (near(r[0], xs), near(r[1], ys), near(r[2], xs), near(r[3], ys))
           for n, r in G.VTT_REGIONS.items()}
    return out, nverts


def vtt_dc(board):
    """gen_pcb.vtt_resistance on the board's VTT vias and regions, and the drop at the
    worst static current of the 64 terminations."""
    class Shim:
        b = board
    saved = dict(G.VTT_REGIONS)
    regions, nbox = board_vtt_regions(board)
    G.VTT_REGIONS.update(regions)
    buf = io.StringIO()
    try:
        with redirect_stdout(buf):
            res = G.vtt_resistance(Shim)
    finally:
        G.VTT_REGIONS.clear()
        G.VTT_REGIONS.update(saved)
    i_term = max(VTT_NOM, 1.2 - VTT_NOM) / (R_DRV + R_TERM)      # 0.6 V across driver + 28.7 ohm
    out = {"print": buf.getvalue().strip(), "i_per_term_mA": i_term * 1e3, "regions": regions,
           "zone_outlines": nbox}
    for side in ("left", "right"):
        if side in res:
            r_mohm, far, sq = res[side]
            i_side = 32 * i_term
            out[side] = {"r_mohm": r_mohm, "squares": sq, "far_via_mm": far, "i_side_A": i_side,
                         "drop_worst_mV": i_side * r_mohm,     # all current at the far end
                         "drop_uniform_mV": i_side * r_mohm / 2}
    return out


def main():
    ap = argparse.ArgumentParser(description="PDN impedance and DC checks")
    ap.add_argument("--board", default=G.PCB_PATH)
    ap.add_argument("--out", default=DOCS)
    args = ap.parse_args()
    out_dir = args.out
    board = P.LoadBoard(args.board)
    counts, refs = board_caps(board)
    f = np.logspace(4, 9, 500)

    area = zone_area_m2(board, "VDD", "In5.Cu")
    area_note = "filled VDD zone on In4"
    if area is None:
        bb = board.GetBoardEdgesBoundingBox()
        area = bb.GetWidth() * 1e-6 * bb.GetHeight() * 1e-6 * 1e-6 * 0.82
        area_note = "zone not filled: outline area x 0.82"
    cavs = plane_cavities(area)
    cp_vdd = sum(c[3] for c in cavs)
    c_vdd = counts.get("VDD", {})
    z_vdd = simulate_rail(f, c_vdd, 0.004, 0.35e-9, cp_vdd)
    n_caps = sum(c_vdd.values())
    d_i = PKG_PER_RANK * (IDD4W_MA - IDD2N_MA) * 1e-3
    zt_vdd = VDD_NOM * VDD_TOL / d_i

    os.makedirs(os.path.join(out_dir, "images"), exist_ok=True)
    save_svg(f, z_vdd, zt_vdd, n_caps, os.path.join(out_dir, "images", "si-pdn.svg"), d_i)

    def band_max(z, f0, f1):
        m = (f >= f0) & (f <= f1)
        idx = np.argmax(np.abs(z[m]))
        return float(np.abs(z[m])[idx]), float(f[m][idx])

    vdd_lo, vdd_lo_f = band_max(z_vdd, 1e5, 1e8)
    vdd_hi, vdd_hi_f = band_max(z_vdd, 1e8, 5e8)
    dc = vtt_dc(board)
    cnt = lambda rail: sum(counts.get(rail, {}).values())    # noqa: E731
    vtt_c, vpp_c = cnt("VTT"), cnt("VPP")
    vdd_pass = vdd_lo <= zt_vdd
    # VDDSPD (3.3 V SPD/register rail): no plane, no cavity capacitance -- the
    # screening is the module-side caps (2x 100 n + 1 u since the respin) in
    # parallel with the J1-to-load trace loop. Step: one 34AA04 page write plus
    # the register VDDSPD pin ~ 10 mA; target: 3.3 V +/-5 % all given to the PDN.
    vspd_counts = counts.get("VDDSPD", {})
    vspd_z = simulate_rail(f, vspd_counts, 0.05, 1.0e-9)
    vspd_zt = 3.3 * 0.05 / 0.010
    vspd_lo, vspd_lo_f = band_max(vspd_z, 1e5, 1e8)
    vspd_hi, vspd_hi_f = band_max(vspd_z, 1e8, 5e8)
    vspd_pass = vspd_lo <= vspd_zt
    vspd_c = cnt("VDDSPD")
    res = {"vdd": {"caps": {f"{k[0]} {k[1]}": v for k, v in c_vdd.items()}, "n_caps": n_caps,
                   "refs": sorted(refs.get("VDD", []), key=lambda r: int(r[1:])),
                   "cavities": [{"name": n, "d_mm": d, "er": e, "c_nF": c * 1e9} for n, d, e, c in cavs],
                   "plane_area_mm2": area * 1e6, "area_note": area_note,
                   "z_target_mohm": zt_vdd * 1e3, "step_A": d_i,
                   "peak_0.1_100MHz_mohm": vdd_lo * 1e3, "peak_f_MHz": vdd_lo_f / 1e6,
                   "peak_100_500MHz_mohm": vdd_hi * 1e3, "pass": bool(vdd_pass)},
           "vspd": {"caps": {f"{k[0]} {k[1]}": v for k, v in vspd_counts.items()}, "n_caps": vspd_c,
                    "refs": refs.get("VDDSPD", []), "z_target_ohm": vspd_zt, "step_A": 0.010,
                    "peak_0.1_100MHz_ohm": vspd_lo, "peak_f_MHz": vspd_lo_f / 1e6,
                    "peak_100_500MHz_ohm": vspd_hi, "pass": bool(vspd_pass)},
           "vtt": {"caps": vtt_c, "refs": refs.get("VTT", [])}, "vpp": {"caps": vpp_c, "refs": refs.get("VPP", [])},
           "vtt_dc": dc}
    with open(os.path.join(out_dir, "si-pdn.json"), "w") as fp:
        json.dump(res, fp, indent=1, default=float)

    lines = [
        "# Power distribution network (PDN) screening",
        "",
        "Generated by `scripts/si_pdn.py` from the capacitors on the board and the 14-layer stackup in",
        "`scripts/gen_pcb.py`. Typical X5R/X7R MLCC parasitics with DC-bias derating (`80 nF` for 0402 `100n`,",
        "`650 nF` for 0402 `1u`, `5.5 uF` for 0603 `10u`) and 0.45-0.65 nH pad/via loop inductance, in parallel",
        "with the VDD plane cavities. VDD is on In5 only: the cavities are In3 GND to In5 VDD and In5 VDD to",
        "In8 GND. No VRM or on-die capacitance is modelled (screening).",
        "",
        "## Decoupling inventory (counted from the board)",
        "",
        "| Rail | 0402 100nF | 0402 1uF | 0603 10uF | total |",
        "| --- | ---: | ---: | ---: | ---: |",
        f"| VDD (C1..C48) | {c_vdd.get(('100n', 'C_0402'), 0)} | {c_vdd.get(('1u', 'C_0402'), 0)} | {c_vdd.get(('10u', 'C_0603'), 0)} | {n_caps} |",
        f"| VTT | {counts.get('VTT', {}).get(('100n', 'C_0402'), 0)} | {counts.get('VTT', {}).get(('1u', 'C_0402'), 0)} | 0 | {vtt_c} |",
        f"| VPP | {counts.get('VPP', {}).get(('100n', 'C_0402'), 0)} | {counts.get('VPP', {}).get(('1u', 'C_0402'), 0)} | 0 | {vpp_c} |",
        f"| VDDSPD | {vspd_counts.get(('100n', 'C_0402'), 0)} | {vspd_counts.get(('1u', 'C_0402'), 0)} | 0 | {vspd_c} |",
        "",
        "## VDD plane cavities", "",
        f"Plane area {area * 1e6:.0f} mm2 ({area_note}).", "",
        "| Cavity | dielectric (mm) | series er | C |", "| --- | ---: | ---: | ---: |"]
    for n, d, e, c in cavs:
        lines.append(f"| {n} | {d:.3f} | {e:.2f} | {c * 1e9:.2f} nF |")
    lines += ["", f"Total inter-plane C {cp_vdd * 1e9:.2f} nF.", "",
              "## Z target", "",
              f"VDD 1.2 V +/- {VDD_TOL * 100:.0f} % = {VDD_NOM * VDD_TOL * 1e3:.0f} mV (JESD79-4), all of it given to the module PDN. "
              f"Transient: one package rank of {PKG_PER_RANK} x4 4H stacks stepping from precharge standby to burst write, "
              f"{IDD4W_MA:.0f} mA - {IDD2N_MA:.0f} mA each at DDR4-3200 (Micron 3DS datasheet Table 40, m3ds.txt lines "
              f"3553 and 3545) = {d_i:.2f} A. Z_target = {zt_vdd * 1e3:.1f} mOhm, judged from 100 kHz to 100 MHz "
              "(above that the package and die capacitance carry the current).", "",
              "## Impedance summary", "",
              "| Rail | Z_target | Peak |Z| (100 kHz - 100 MHz) | Peak |Z| (100 MHz - 500 MHz) | verdict |",
              "| --- | ---: | ---: | ---: | --- |",
              f"| VDD | {zt_vdd * 1000:.1f} mOhm | {vdd_lo * 1000:.1f} mOhm @ {vdd_lo_f / 1e6:.1f} MHz | "
              f"{vdd_hi * 1000:.1f} mOhm @ {vdd_hi_f / 1e6:.0f} MHz | {'pass' if vdd_pass else 'FAIL'} |",
              f"| VDDSPD | {vspd_zt:.1f} Ohm | {vspd_lo:.3f} Ohm @ {vspd_lo_f / 1e6:.1f} MHz | "
              f"{vspd_hi:.3f} Ohm @ {vspd_hi_f / 1e6:.0f} MHz | {'pass' if vspd_pass else 'FAIL'} |", "",
              "![PDN impedance profile](images/si-pdn.svg)", "",
              "## VTT DC", "",
              f"`gen_pcb.vtt_resistance` on the board: {dc['print']}", ""]
    lines += ["| Side | R (mOhm) | squares | terminations | I per termination | worst drop (all at far end) | uniform drop |",
              "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for side in ("left", "right"):
        if side in dc:
            d = dc[side]
            lines.append(f"| {side} | {d['r_mohm']:.1f} | {d['squares']:.1f} | 32 | {dc['i_per_term_mA']:.1f} mA | "
                         f"{d['drop_worst_mV']:.2f} mV | {d['drop_uniform_mV']:.2f} mV |")
    lines += ["", f"Current: 0.6 V across the 28.7 ohm termination and the 14 ohm strong output, {dc['i_per_term_mA']:.1f} mA per "
              "termination, all 64 in the same direction (static worst case); a side carries 32 of them. "
              f"VTT caps {vtt_c}, VPP caps {vpp_c}."]
    with open(os.path.join(out_dir, "si-pdn.md"), "w") as fp:
        fp.write("\n".join(lines) + "\n")
    print(f"VDD caps {n_caps}; cavities {cp_vdd * 1e9:.2f} nF; peak 0.1-100 MHz: {vdd_lo * 1000:.1f} mOhm @ "
          f"{vdd_lo_f / 1e6:.1f} MHz (target {zt_vdd * 1000:.1f} mOhm) {'pass' if vdd_pass else 'FAIL'}")
    print(dc["print"])
    for side in ("left", "right"):
        if side in dc:
            print(f"VTT {side}: {dc[side]['r_mohm']:.1f} mOhm, drop {dc[side]['drop_worst_mV']:.2f} mV worst, "
                  f"{dc[side]['drop_uniform_mV']:.2f} mV uniform")
    print(f"VTT caps {vtt_c}, VPP caps {vpp_c}")
    print(f"VDDSPD caps {vspd_c} ({', '.join(refs.get('VDDSPD', []))}); peak 0.1-100 MHz: {vspd_lo:.3f} Ohm "
          f"(target {vspd_zt:.1f} Ohm) {'pass' if vspd_pass else 'FAIL'}")


if __name__ == "__main__":
    main()
