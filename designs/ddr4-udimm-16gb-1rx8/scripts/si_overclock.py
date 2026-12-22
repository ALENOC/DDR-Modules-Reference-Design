"""Overclocking headroom simulation and charts (DDR4-3200 to DDR4-4400).

Evaluates the routed PCB (docs/flyby-sections.json + docs/si/current-check.json)
using the parsed Alliance Memory AS4C2G8D4A-62BCN IBIS 5.0 model (Micron 16Gb
Rev. F silicon equivalent) plus the conservative 1.2 pF lumped input, behind the routed via and dog-bone of each DRAM.

Compares:
  - JEDEC 1.20 V (VTT = 0.60 V) vs XMP/OC 1.35 V (VTT = 0.675 V)
  - Standard FR-4 (tan delta = 0.020) vs low-loss laminate (tan delta = 0.008)
  - Command Rate 1T vs 2T / Gear Down Mode timing margin (against routed -48 ps skew)
  - CK0 differential amplitude and worst-case DQ Write eye up to 4400 MT/s

Writes docs/overclocking.md and three SVG figures:
  - docs/images/si-oc-headroom.svg
  - docs/images/si-oc-eye-4000.svg
  - docs/images/si-oc-timing.svg
"""

import json
import multiprocessing
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import design as D  # noqa: E402
import si_figures as FIG  # noqa: E402
import si_flyby as SF  # noqa: E402
import si_ibis as SI  # noqa: E402
from ddrgen.si import flyby as FB  # noqa: E402

DOCS = os.path.join(os.path.dirname(D.HERE), "docs")
IMG_DIR = os.path.join(DOCS, "images")
IBIS_PATH = os.path.join(os.path.dirname(D.HERE), "models", "ibis", "as4c1g16d4a-ibis.ibs")
FONT = 'font-family="Helvetica, Arial, sans-serif"'

SPEEDS_MT = (3200, 3600, 3800, 4000, 4266, 4400)
CA_NETS = sorted(D.CA_TERMINATED)      # every terminated command, address and control net
XT = 0.14          # KiSI: worst backward crosstalk of the command nets, part of the swing (docs/si-report.md)
AC_MV = 90.0  # JESD79-4 AC90 threshold for >= DDR4-3200 (2 x AC90 = 180 mV)


def xt_mv(v):
    """Peak crosstalk in mV on one side of a command eye at the supply v: XT of the swing on the terminated line."""
    return 1000.0 * XT * v * 39.0 / (39.0 + 34.0)


def layers_with_tand(tand):
    return {
        k: FB.Layer(z0=v.z0, er_eff=v.er_eff, width_mm=v.width_mm, cu_um=v.cu_um, tand=tand)
        for k, v in SF.LAYERS.items()
    }


def prbs7(n):
    state, bits = 0x7F, []
    for _ in range(n):
        b = ((state >> 6) ^ (state >> 5)) & 1
        state = ((state << 1) | b) & 0x7F
        bits.append(b)
    return bits


def worst_ca_skew_ps(data, layers, drv, rate):
    ck = [FB.arrivals(SF.model(data, leg, layers=layers, r_term=SF.CK_RTERM), drv, rate) for leg in ("CK0_P", "CK0_N")]
    t_ck = [(a + b) / 2 for a, b in zip(*ck)]
    worst = (0.0, "", "")
    for net in CA_NETS:
        t = FB.arrivals(SF.model(data, net, layers=layers), drv, rate)
        for k in range(1, len(t) - 1):
            worst = max(worst, (abs((t[k] - t_ck[k]) * 1e12), net, data["order"][k]))
    return worst


def save_headroom_svg(rows, path):
    w, h = 760, 450
    x0, y0, x1, y1 = 72, 46, 735, 392
    xr = (3150.0, 4450.0)
    yr = (100.0, 640.0)

    def px(x, y):
        return x0 + (x - xr[0]) / (xr[1] - xr[0]) * (x1 - x0), y1 - (y - yr[0]) / (yr[1] - yr[0]) * (y1 - y0)

    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<defs><clipPath id="plot"><rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}"/></clipPath></defs>',
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
        f'<text x="{w / 2:.1f}" y="24" font-size="15" font-weight="bold" text-anchor="middle" fill="#222" {FONT}>'
        'DDR4-3200 to DDR4-4400 overclocking headroom (CA eye &amp; CK0 amplitude)</text>',
    ]
    for mt in SPEEDS_MT:
        xp, _ = px(mt, yr[0])
        out.append(f'<path d="M{xp:.1f} {y0} L{xp:.1f} {y1}" fill="none" stroke="#e6e6e6"/>')
        out.append(f'<text x="{xp:.1f}" y="{y1 + 18}" font-size="12" text-anchor="middle" fill="#222" {FONT}>{mt}</text>')
    for yv in range(100, 641, 50):
        _, yp = px(xr[0], yv)
        out.append(f'<path d="M{x0} {yp:.1f} L{x1} {yp:.1f}" fill="none" stroke="#e6e6e6"/>')
        out.append(f'<text x="{x0 - 8}" y="{yp + 4:.1f}" font-size="12" text-anchor="end" fill="#222" {FONT}>{yv}</text>')

    _, y_thr = px(xr[0], 180.0)
    out.append(f'<rect x="{x0}" y="{y_thr:.1f}" width="{x1 - x0}" height="{y1 - y_thr:.1f}" fill="#d62728" fill-opacity="0.06"/>')
    out.append(f'<polyline points="{x0},{y_thr:.1f} {x1},{y_thr:.1f}" fill="none" stroke="#d62728" stroke-width="1.6" stroke-opacity="1.0" stroke-dasharray="6 4"/>')
    out.append(f'<text x="{x1 - 8}" y="{y_thr - 6:.1f}" font-size="11" text-anchor="end" fill="#d62728" {FONT}>2 x AC90 minimum screen (180 mV)</text>')
    out.append(f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" fill="none" stroke="#555"/>')

    series = [
        ("ca_ibis_135_ll", "#1b7837", None, "CA IBIS 1.35 V (low-loss tan d=0.008)"),
        ("ca_ibis_135", "#2ca02c", None, "CA IBIS 1.35 V (std FR-4 tan d=0.020)"),
        ("ca_ibis_120", "#1f77b4", None, "CA IBIS 1.20 V (std FR-4)"),
        ("ck_135", "#ff7f0e", "6 3", "CK0 diff 1.35 V (std FR-4)"),
        ("ca_lump_120", "#7f7f7f", "4 4", "CA 1.2 pF lumped input 1.20 V"),
        ("ck_120", "#9467bd", "3 3", "CK0 diff 1.20 V (std FR-4)"),
    ]
    for key, col, dash, _ in series:
        pts = [px(r["mt"], r[key]) for r in rows]
        pstr = " ".join(f"{a:.1f},{b:.1f}" for a, b in pts)
        ex = f' stroke-dasharray="{dash}"' if dash else ""
        out.append(f'<polyline points="{pstr}" fill="none" stroke="{col}" stroke-width="2.1" stroke-opacity="1.0"{ex} clip-path="url(#plot)"/>')
        for a, b in pts:
            out.append(f'<circle cx="{a:.1f}" cy="{b:.1f}" r="3.2" fill="{col}" clip-path="url(#plot)"/>')

    out.append(f'<text x="{(x0 + x1) / 2:.1f}" y="{h - 10}" font-size="13" text-anchor="middle" fill="#222" {FONT}>data rate (MT/s)</text>')
    ym = (y0 + y1) / 2
    out.append(f'<text x="18" y="{ym:.1f}" font-size="13" text-anchor="middle" fill="#222" transform="rotate(-90 18 {ym:.1f})" {FONT}>worst eye height / CK0 amplitude (mV)</text>')

    lx, ly = 468, 58
    out.append(f'<rect x="{lx - 8}" y="{ly - 13}" width="266" height="{16 * len(series) + 7}" fill="#ffffff" fill-opacity="0.92" stroke="#cccccc"/>')
    for i, (_, col, dash, lab) in enumerate(series):
        yy = ly + 16 * i
        ex = f' stroke-dasharray="{dash}"' if dash else ""
        out.append(f'<polyline points="{lx},{yy - 4} {lx + 24},{yy - 4}" fill="none" stroke="{col}" stroke-width="2.2" stroke-opacity="1.0"{ex}/>')
        out.append(f'<text x="{lx + 30}" y="{yy}" font-size="11" fill="#222" {FONT}>{lab}</text>')

    out.append("</svg>")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fp:
        fp.write("\n".join(out) + "\n")


def save_timing_svg(rows, path):
    w, h = 760, 410
    x0, y0, x1, y1 = 72, 46, 735, 355
    xr = (3150.0, 4450.0)
    yr = (0.0, 560.0)

    def px(x, y):
        return x0 + (x - xr[0]) / (xr[1] - xr[0]) * (x1 - x0), y1 - (y - yr[0]) / (yr[1] - yr[0]) * (y1 - y0)

    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<defs><clipPath id="plot"><rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}"/></clipPath></defs>',
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
        f'<text x="{w / 2:.1f}" y="24" font-size="15" font-weight="bold" text-anchor="middle" fill="#222" {FONT}>'
        'CA-to-CK0 timing margin vs data rate: Command Rate 1T vs 2T / GDM</text>',
    ]
    for mt in SPEEDS_MT:
        xp, _ = px(mt, yr[0])
        out.append(f'<path d="M{xp:.1f} {y0} L{xp:.1f} {y1}" fill="none" stroke="#e6e6e6"/>')
        out.append(f'<text x="{xp:.1f}" y="{y1 + 18}" font-size="12" text-anchor="middle" fill="#222" {FONT}>{mt}</text>')
    for yv in range(0, 561, 100):
        _, yp = px(xr[0], yv)
        out.append(f'<path d="M{x0} {yp:.1f} L{x1} {yp:.1f}" fill="none" stroke="#e6e6e6"/>')
        out.append(f'<text x="{x0 - 8}" y="{yp + 4:.1f}" font-size="12" text-anchor="end" fill="#222" {FONT}>{yv}</text>')
    out.append(f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" fill="none" stroke="#555"/>')

    series = [
        ("m2t_135", "#2ca02c", None, "2T / GDM at 1.35 V (IBIS Typ)"),
        ("m2t_120", "#1f77b4", "6 4", "2T / GDM at 1.20 V (IBIS Typ)"),
        ("m1t_135", "#ff7f0e", None, "1T at 1.35 V (IBIS Typ)"),
        ("m1t_120", "#d62728", "6 4", "1T at 1.20 V (IBIS Typ)"),
    ]
    for key, col, dash, _ in series:
        pts = [px(r["mt"], r[key]) for r in rows]
        pstr = " ".join(f"{a:.1f},{b:.1f}" for a, b in pts)
        ex = f' stroke-dasharray="{dash}"' if dash else ""
        out.append(f'<polyline points="{pstr}" fill="none" stroke="{col}" stroke-width="2.2" stroke-opacity="1.0"{ex} clip-path="url(#plot)"/>')
        for (a, b), r in zip(pts, rows):
            out.append(f'<circle cx="{a:.1f}" cy="{b:.1f}" r="3.4" fill="{col}" clip-path="url(#plot)"/>')
            if key in ("m2t_135", "m1t_135"):
                out.append(f'<text x="{a:.1f}" y="{b - 8:.1f}" font-size="10.5" text-anchor="middle" fill="{col}" {FONT}>+{r[key]:.0f}</text>')

    out.append(f'<text x="{(x0 + x1) / 2:.1f}" y="{h - 10}" font-size="13" text-anchor="middle" fill="#222" {FONT}>data rate (MT/s)</text>')
    ym = (y0 + y1) / 2
    out.append(f'<text x="18" y="{ym:.1f}" font-size="13" text-anchor="middle" fill="#222" transform="rotate(-90 18 {ym:.1f})" {FONT}>CA timing margin to CK0 (ps)</text>')

    lx, ly = 485, 60
    out.append(f'<rect x="{lx - 8}" y="{ly - 14}" width="242" height="{18 * len(series) + 8}" fill="#ffffff" fill-opacity="0.92" stroke="#cccccc"/>')
    for i, (_, col, dash, lab) in enumerate(series):
        yy = ly + 18 * i
        ex = f' stroke-dasharray="{dash}"' if dash else ""
        out.append(f'<polyline points="{lx},{yy - 4} {lx + 24},{yy - 4}" fill="none" stroke="{col}" stroke-width="2.2" stroke-opacity="1.0"{ex}/>')
        out.append(f'<text x="{lx + 30}" y="{yy}" font-size="12" fill="#222" {FONT}>{lab}</text>')

    out.append("</svg>")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fp:
        fp.write("\n".join(out) + "\n")


def save_eye_4000_svg(data, ibis, path):
    """Centered PRBS7 + worst-case eye diagram at DDR4-4000 (1.35 V, IBIS Typ, std FR-4)."""
    rate = 2.0e9
    ui = 1.0 / rate
    v_hi = 1.35
    v_tt = v_hi / 2.0
    drv = FB.Driver(r=34.0, v_high=v_hi, v_low=0.0, rise_ps=125.0)
    f, df = FB.grid_for(rate)
    N = 2 * (len(f) - 1)
    dt = 1.0 / (N * df)
    spu = int(round(ui / dt))
    ac = AC_MV / 1000.0

    worst = None
    for net in CA_NETS:
        sd = data["nets"][net]
        secs = [sd[k] for k in sorted(sd, key=int)]
        rlc = SI.pin_rlc(ibis, net, 0)
        cc = ibis["c_comp"]["INPUT"][0]
        H = SI.transfer_pkg(secs, SF.stubs_of(data, net), SF.LAYERS, drv, f, rate, rlc, cc)
        for k in range(1, H.shape[0] - 1):
            eh, _ = SI.eye_from_transfer(H, drv, rate, k, AC_MV, f, df)
            if worst is None or eh < worst[0]:
                worst = (eh, net, k, H[k])
    h_worst, net, k_node, Hk = worst
    dram_label = data["order"][k_node]

    gs, gt = 1.0 / drv.r, 1.0 / 39.0
    lo = (0.0 * gs + v_tt * gt) / (gs + gt)
    hi = (v_hi * gs + v_tt * gt) / (gs + gt)

    Hk[0] = Hk[0].real
    sigma = drv.rise_ps * 1e-12 / 1.683
    edge = np.exp(-0.5 * (2 * np.pi * f * sigma) ** 2)
    spec = (1 - np.exp(-2j * np.pi * f * ui)) / (2j * np.pi * f)
    spec[0] = ui
    pk = np.fft.irfft(Hk * spec * edge * v_hi, N) / dt

    i_peak = int(np.argmax(pk))

    def bounds(i0):
        if not (0 <= i0 < len(pk)):
            return lo, hi
        isi = np.array([pk[i0 + m * spu] for m in range(-40, 41) if m and 0 <= i0 + m * spu < len(pk)])
        return lo + pk[i0] + isi[isi < 0].sum(), lo + isi[isi > 0].sum()

    wide_offs = list(range(-spu, spu + 1))
    hs = [bounds(i_peak + o)[0] - bounds(i_peak + o)[1] for o in wide_offs]
    ac_offs = [o for o, hv in zip(wide_offs, hs) if hv >= 2 * ac]
    open_offs = [o for o, hv in zip(wide_offs, hs) if hv > 0]
    if ac_offs:
        center_off = int(round(0.5 * (ac_offs[0] + ac_offs[-1])))
    elif open_offs:
        center_off = int(round(0.5 * (open_offs[0] + open_offs[-1])))
    else:
        center_off = wide_offs[int(np.argmax(hs))]
    i_c = i_peak + center_off

    bits = prbs7(127) * 3
    u = np.zeros(len(bits) * spu)
    u[::spu] = bits
    w_sig = lo + np.convolve(u, pk)[:len(u)]
    ui_ps = ui * 1e12

    g = FIG.Svg(760, 440, (70, 40, 740, 395), (-ui_ps, ui_ps), (0.0, 1.35))
    g.axes(
        [(x * ui_ps, f"{x:g}") for x in np.arange(-1, 1.01, 0.25)],
        [(v, f"{v:.2f}") for v in np.arange(0, 1.36, 0.25)],
        f"time from the eye centre (UI, 1 UI = {ui_ps:.0f} ps)",
        "voltage at the DRAM ball (V)",
        f"{net} at {dram_label}, DDR4-4000 OC (1.35 V, IBIS Typ): PRBS7 &amp; worst-case eye",
    )
    tt = np.arange(-spu, spu + 1) * dt * 1e12
    for m in range(127, 254):
        i0 = m * spu + i_c
        g.line(list(zip(tt, w_sig[i0 - spu:i0 + spu + 1])), "#1f6fb2", 0.8, 0.22)

    vals = [(o * dt * 1e12, *bounds(i_c + o)) for o in range(-spu // 2, spu // 2 + 1)]
    idx = [j for j, (_, a, b) in enumerate(vals) if a > b]
    if idx:
        up = [(vals[j][0], vals[j][1]) for j in idx]
        dn = [(vals[j][0], vals[j][2]) for j in idx]
        if idx[0] > 0:
            x0, a0, b0 = vals[idx[0] - 1]
            x1, a1, b1 = vals[idx[0]]
            h0, h1 = a0 - b0, a1 - b1
            frac = -h0 / (h1 - h0)
            up.insert(0, (x0 + frac * (x1 - x0), a0 + frac * (a1 - a0)))
        if idx[-1] < len(vals) - 1:
            x0, a0, b0 = vals[idx[-1]]
            x1, a1, b1 = vals[idx[-1] + 1]
            h0, h1 = a0 - b0, a1 - b1
            frac = h0 / (h0 - h1)
            up.append((x0 + frac * (x1 - x0), a0 + frac * (a1 - a0)))
        g.polygon(up + dn[::-1], "#2ca02c", 0.30, "#2ca02c")

    half = 0.25 * ui_ps
    g.polygon([(-half, v_tt - ac), (half, v_tt - ac), (half, v_tt + ac), (-half, v_tt + ac)],
              "#d62728", 0.10, "#d62728")
    g.line([(-ui_ps, v_tt), (ui_ps, v_tt)], "#555555", 1.1, 0.85, "4 4")
    g.legend(84, 62, [
        ("line", "#1f6fb2", "PRBS7 traces (DDR4-4000, 1.35 V)"),
        ("box", "#2ca02c", f"worst case opening ({h_worst * 1000:.0f} mV)"),
        ("box", "#d62728", "screen: 2 x AC90 (180 mV) by 0.5 UI"),
        ("dash", "#555555", f"VREFCA {v_tt:.3f} V (VDD/2)"),
    ])
    g.save(path)
    return net, dram_label, h_worst * 1000.0


VOLTS = (1.35, 1.45, 1.50)
JOB = None


def volt_point(a):
    """Worst command eye of all nets at one rate and supply: (rate, V, eye mV, after crosstalk mV, 2T margin ps or None, CK0 mV)."""
    mt, v = a
    data, ibis, skew = JOB
    rate = mt * 0.5e6
    f, df = FB.grid_for(rate)
    drv = FB.Driver(r=34.0, v_high=v, rise_ps=125.0)
    h, wx = 1e9, 1e9
    for net in CA_NETS:
        sd = data["nets"][net]
        H = SI.transfer_pkg([sd[k] for k in sorted(sd, key=int)], SF.stubs_of(data, net), SF.LAYERS, drv, f, rate,
                            SI.pin_rlc(ibis, net, 0), ibis["c_comp"]["INPUT"][0])
        for k in range(1, H.shape[0] - 1):
            h = min(h, SI.eye_from_transfer(H, drv, rate, k, AC_MV, f, df)[0])
            wx = min(wx, SI.eye_from_transfer(H, drv, rate, k, AC_MV + xt_mv(v), f, df)[1])
    ck = min(x for x, _ in FB.clock_diff(*(SF.model(data, n, r_term=SF.CK_RTERM) for n in ("CK0_P", "CK0_N")), drv, rate, 2 * AC_MV / 1000))
    return mt, v, h * 1e3, h * 1e3 - 2 * xt_mv(v), 0.5 * (wx + 1) * 1e12 / rate - skew if wx > 0 else None, ck * 1e3


def main():
    if not os.path.isfile(IBIS_PATH):
        print(f"IBIS model not found at {IBIS_PATH}; run fetch_ibis.py first")
        return
    data = json.load(open(os.path.join(DOCS, "flyby-sections.json")))
    ibis = SI.parse_ibis(IBIS_PATH)

    check_path = os.path.join(DOCS, "si", "current-check.json")
    dq_z_min = 36.4
    if os.path.isfile(check_path):
        ck = json.load(open(check_path))
        dq_zs = [c["value"] for r in ck["rows"] if r["class"] == "DDR_DATA"
                 for c in r["criteria"] if c["key"] == "z" and c["value"] is not None]
        if dq_zs:
            dq_z_min = min(dq_zs)

    drv_120 = FB.Driver(r=34.0, v_high=1.20, rise_ps=140.0)
    drv_135 = FB.Driver(r=34.0, v_high=1.35, rise_ps=125.0)
    lay_std = SF.LAYERS
    lay_ll = layers_with_tand(0.008)

    fbp_std, fbn_std = (SF.model(data, n, r_term=SF.CK_RTERM) for n in ("CK0_P", "CK0_N"))
    fbp_ll, fbn_ll = (SF.model(data, n, layers=lay_ll, r_term=SF.CK_RTERM) for n in ("CK0_P", "CK0_N"))

    skew_ps, skew_net, skew_ref = worst_ca_skew_ps(data, lay_std, drv_120, 1.6e9)
    thr = 2 * AC_MV / 1000.0
    rows = []

    for mt in SPEEDS_MT:
        rate = mt * 0.5e6
        ui_ps = 1e12 / rate
        f, df = FB.grid_for(rate)
        wh_l, ww_l = 1e9, 1e9
        wh_12, ww_12 = 1e9, 1e9
        wh_135, ww_135 = 1e9, 1e9
        wh_ll, ww_ll = 1e9, 1e9
        wx_12, wx_135 = 1e9, 1e9            # width with the crosstalk taken off the eye

        for net in CA_NETS:
            sd = data["nets"][net]
            secs = [sd[k] for k in sorted(sd, key=int)]
            stubs = SF.stubs_of(data, net)
            res_l, spu_l = FB.eyes(SF.model(data, net), drv_120, rate)
            for hv, hh in res_l[1:-1]:
                wh_l = min(wh_l, hv)
                ww_l = min(ww_l, float(np.sum(hh >= thr)) / spu_l)

            rlc = SI.pin_rlc(ibis, net, 0)
            cc = ibis["c_comp"]["INPUT"][0]
            H12 = SI.transfer_pkg(secs, stubs, lay_std, drv_120, f, rate, rlc, cc)
            H135 = SI.transfer_pkg(secs, stubs, lay_std, drv_135, f, rate, rlc, cc)
            Hll = SI.transfer_pkg(secs, stubs, lay_ll, drv_135, f, rate, rlc, cc)
            for k in range(1, H12.shape[0] - 1):
                e1, w1 = SI.eye_from_transfer(H12, drv_120, rate, k, AC_MV, f, df)
                e2, w2 = SI.eye_from_transfer(H135, drv_135, rate, k, AC_MV, f, df)
                e3, w3 = SI.eye_from_transfer(Hll, drv_135, rate, k, AC_MV, f, df)
                wx_12 = min(wx_12, SI.eye_from_transfer(H12, drv_120, rate, k, AC_MV + xt_mv(1.20), f, df)[1])
                wx_135 = min(wx_135, SI.eye_from_transfer(H135, drv_135, rate, k, AC_MV + xt_mv(1.35), f, df)[1])
                wh_12, ww_12 = min(wh_12, e1), min(ww_12, w1)
                wh_135, ww_135 = min(wh_135, e2), min(ww_135, w2)
                wh_ll, ww_ll = min(wh_ll, e3), min(ww_ll, w3)

        ck12 = min(a for a, _ in FB.clock_diff(fbp_std, fbn_std, drv_120, rate, thr)) * 1000.0
        ck135 = min(a for a, _ in FB.clock_diff(fbp_std, fbn_std, drv_135, rate, thr)) * 1000.0
        ckll = min(a for a, _ in FB.clock_diff(fbp_ll, fbn_ll, drv_135, rate, thr)) * 1000.0

        dq_h, dq_w = SI.dq_p2p_eye(
            18.3, dq_z_min, 34.0, 90.0, ibis["odt40_r"][0],
            ibis["pins"]["DQ0"]["c"], ibis["c_comp"]["DQ_IN_ODT40_3200"][0],
            mt * 1e6, v_high=1.35,
        )

        rows.append({
            "mt": mt,
            "f_ck": rate / 1e9,
            "ca_lump_120": wh_l * 1000.0,
            "ca_lump_w": ww_l,
            "ca_ibis_120": wh_12 * 1000.0,
            "ca_ibis_120_w": ww_12,
            "ca_ibis_135": wh_135 * 1000.0,
            "ca_ibis_135_w": ww_135,
            "ca_ibis_135_ll": wh_ll * 1000.0,
            "ca_ibis_135_ll_w": ww_ll,
            "ck_120": ck12,
            "ck_135": ck135,
            "ck_ll": ckll,
            "m1t_120": 0.5 * ww_12 * ui_ps - skew_ps,
            "m1t_135": 0.5 * ww_135 * ui_ps - skew_ps,
            "m2t_120": 0.5 * (ww_12 + 1.0) * ui_ps - skew_ps,
            "m2t_135": 0.5 * (ww_135 + 1.0) * ui_ps - skew_ps,
            "left_120": wh_12 * 1000.0 - 2 * xt_mv(1.20),
            "left_135": wh_135 * 1000.0 - 2 * xt_mv(1.35),
            "left_ll": wh_ll * 1000.0 - 2 * xt_mv(1.35),
            "x1t_135": 0.5 * wx_135 * ui_ps - skew_ps if wx_135 > 0 else None,
            "x2t_135": 0.5 * (wx_135 + 1.0) * ui_ps - skew_ps if wx_135 > 0 else None,
            "dq_h": dq_h * 1000.0,
            "dq_w": dq_w,
        })

    save_headroom_svg(rows, os.path.join(IMG_DIR, "si-oc-headroom.svg"))
    save_timing_svg(rows, os.path.join(IMG_DIR, "si-oc-timing.svg"))
    net4k, dram4k, h4k = save_eye_4000_svg(data, ibis, os.path.join(IMG_DIR, "si-oc-eye-4000.svg"))

    def last(key):
        """Highest rate up to which every rate keeps 2 x AC90."""
        ok = 0
        for r in rows:
            if r[key] < 2 * AC_MV:
                break
            ok = r["mt"]
        return ok
    by = {r["mt"]: r for r in rows}
    top_12, top_135, top_ll = (last(k) for k in ("left_120", "left_135", "left_ll"))
    name = lambda mt: "DDR4-%d" % mt if mt else "no rate of this table"       # noqa: E731
    md = [
        "# Overclocking headroom analysis (DDR4-3600 to DDR4-4400)",
        "",
        "Generated by `scripts/si_overclock.py` from the routed board geometry (`docs/flyby-sections.json`,",
        "`docs/si/current-check.json`) and the Alliance Memory `AS4C2G8D4A-62BCN` IBIS 5.0 model",
        "(Micron 16 Gb Rev. F silicon equivalent), alongside a conservative lumped input of `1.2 pF`. Every value is",
        f"the worst of all {len(CA_NETS)} command, address and control nets at all eight DRAMs, with the via and the dog-bone",
        "of each DRAM as routed.",
        "",
        "> **Scope & caveats:** These simulations evaluate the **PCB channel headroom** (lossy RLGC traces,",
        "> package RLC, far-end termination, and routed skew) without clock jitter or",
        "> motherboard IMC/DRAM silicon overclocking guarantees. Real-world stability above DDR4-3200 depends",
        "> equally on DRAM die binning, CPU IMC quality, motherboard topology (1DPC vs 2DPC), and cooling.",
        ">",
        f"> Crosstalk: KiSI finds up to {XT * 100:.0f} % backward crosstalk on the command/address nets (35 ps edge, all neighbours",
        f"> summed). Taken off both sides of an eye at its peak, that is {2 * xt_mv(1.20):.0f} mV at `1.20 V` and {2 * xt_mv(1.35):.0f} mV at `1.35 V`. The",
        f"> 180 mV screen then still holds up to **{name(top_12)}** at `1.20 V` and up to **{name(top_135)}** at `1.35 V`",
        f"> ({name(top_ll)} with low-loss laminate). The rates above it pass only without crosstalk.",
        "",
        "## Summary tiers",
        "",
        "| Tier | Target speed | Recommended mode | PCB channel outlook |",
        "| --- | --- | --- | --- |",
        f"| **JEDEC** | **DDR4-3200** | `1.20 V`, 1DPC | CA `{by[3200]['ca_ibis_120']:.0f} mV`, `{by[3200]['left_120']:.0f} mV` after crosstalk |",
        f"| **With crosstalk** | **up to {name(top_135)}** | `1.35 V`, `2T`/GDM, 1DPC | CA at least `{min(r['left_135'] for r in rows if r['mt'] <= top_135) if top_135 else 0:.0f} mV` after crosstalk (screen 180 mV) |",
        f"| **Without crosstalk only** | **above that, up to DDR4-{rows[-1]['mt']}** | `1.35 V`, `2T`/GDM, low-loss laminate | CA `{rows[-1]['ca_ibis_135']:.0f} mV` before and `{rows[-1]['left_135']:.0f} mV` after crosstalk at the top rate: not to be counted on |",
        "",
        "## Routed-board sweep (DDR4-3200 baseline through DDR4-4400)",
        "",
        "Threshold screen: `2 x AC90 = 180 mV` and `>= 0.50 UI` width. Worst routed CA-to-CK0 skew is",
        f"`{skew_ps:.1f} ps` (`{skew_net}` at `{skew_ref}`).",
        "",
        "| Data rate | `f_CK` | CA IBIS `1.20 V` (FR-4) | CA IBIS `1.35 V` (FR-4) | after crosstalk, `1.35 V` | CA IBIS `1.35 V` (Low-Loss) | CA `1.2 pF` `1.20 V` | `CK0` `1.20 V` / `1.35 V` (FR-4) | `CK0` `1.35 V` (Low-Loss) | `DQ` Write `1.35 V` |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in rows:
        md.append(
            f"| **DDR4-{r['mt']}** | {r['f_ck']:.2f} GHz | "
            f"{r['ca_ibis_120']:.0f} mV ({r['ca_ibis_120_w']:.2f} UI) | "
            f"{r['ca_ibis_135']:.0f} mV ({r['ca_ibis_135_w']:.2f} UI) | "
            f"{r['left_135']:.0f} mV | "
            f"{r['ca_ibis_135_ll']:.0f} mV ({r['ca_ibis_135_ll_w']:.2f} UI) | "
            f"{r['ca_lump_120']:.0f} mV ({r['ca_lump_w']:.2f} UI) | "
            f"{r['ck_120']:.0f} / {r['ck_135']:.0f} mV | "
            f"{r['ck_ll']:.0f} mV | "
            f"{r['dq_h']:.0f} mV ({r['dq_w']:.2f} UI) |"
        )

    md += [
        "",
        "![Overclocking eye height and CK0 amplitude sweep](images/si-oc-headroom.svg)",
        "",
        "## Worst-case DDR4-4000 eye diagram (`1.35 V`, IBIS Typ)",
        "",
        f"Worst node at DDR4-4000 (`2.00 GHz` CA rate, `1 UI = 500 ps`) on standard FR-4 (`tan d = 0.020`):",
        f"**`{net4k}` at `{dram4k}`** with **`{h4k:.0f} mV`** worst-case opening centered around `VREFCA = 0.675 V`.",
        "",
        "![DDR4-4000 overclock worst-case CA eye](images/si-oc-eye-4000.svg)",
        "",
        "## Command Rate 1T vs 2T / Gear Down Mode timing margin",
        "",
        "Because the fly-by bus spans `~244-257 mm` across the 11.2 mm pitch DRAM array, switching from `1T`",
        "to `2T` (or enabling Gear Down Mode on platforms that support it) adds an extra half-to-full clock",
        "window on CA. With crosstalk `1T` is tight even at DDR4-3200.",
        "",
        "The margin is half the eye width at `2 x AC90` minus the largest skew against the clock. The setup and hold",
        "times of the DRAM (40 and 65 ps at DDR4-3200) still have to fit inside it. The last two columns use the width",
        "that is left with the crosstalk taken off the eye.",
        "",
        "| Data rate | `1T` (`1.20 V`) | `1T` (`1.35 V`) | `2T` (`1.20 V`) | `2T` (`1.35 V`) | `1T` (`1.35 V`) with crosstalk | `2T` (`1.35 V`) with crosstalk |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in rows:
        md.append(
            f"| DDR4-{r['mt']} | {r['m1t_120']:+.0f} ps | {r['m1t_135']:+.0f} ps | "
            f"{r['m2t_120']:+.0f} ps | {r['m2t_135']:+.0f} ps | "
            f"{'closed' if r['x1t_135'] is None else '%+.0f ps' % r['x1t_135']} | {'closed' if r['x2t_135'] is None else '%+.0f ps' % r['x2t_135']} |"
        )

    md += [
        "",
        "![Command Rate 1T vs 2T timing margin](images/si-oc-timing.svg)",
        "",
        "## Practical hardware & BIOS guidelines for overclocking",
        "",
        f"1. **PCB laminate choice:** Standard mid-Tg FR-4 (`tan d ~ 0.020`) holds the screen with crosstalk up to",
        f"   `{name(top_135)}` in this model. For more margin specify a lower-loss laminate",
        "   (e.g. Isola FR408HR, ITEQ IT-180A, or TUC TU-872SLK, `tan d <= 0.010`) and confirm pressed",
        "   thickness and impedance coupons per [stackup-and-rules.md](stackup-and-rules.md).",
        "2. **MLCC voltage rating at `1.35-1.45 V`:** Populate all `0402 100n` / `1u` and `0603 10u` decoupling",
        "   capacitors with `>= 6.3 V` or `10 V` rated X7R/X5R parts (Murata/TDK) so DC-bias capacitance loss",
        "   stays controlled at `1.35-1.45 V` VDD.",
        "3. **Slot population (1DPC vs 2DPC):** Single-rank `1Rx8` modules are among the easiest DDR4 DIMMs",
        "   to clock high, especially in **1DPC** (1 or 2 modules on a 4-slot motherboard such as the",
        "   Gigabyte Z370P D3). Populating all 4 slots (2DPC) increases bus loading and typically lowers",
        "   the stable ceiling by `200-400 MT/s`.",
        "4. **DRAM die & cooling:** Micron 16 Gb Rev. F (`MT40A2G8SA-062E:F` / Alliance `AS4C2G8D4A-62BCN`)",
        "   typically scales well in frequency at `1.35 V` with relaxed secondary timings (`tRCD`/`tRP`/`tRFC`).",
        "   Keep package temperature `TCASE <= 85 C` during extended stress tests (`y-cruncher` VT3 / MemTest86+).",
        "5. **SPD / XMP note:** The repository ships conservative JEDEC SPD images (`DDR4-2666` and",
        "   `DDR4-3200`). Overclocking above `DDR4-3200` should be configured manually in BIOS (or via an",
        "   experimental custom XMP 2.0 profile after validating JEDEC stability per [bring-up.md](bring-up.md)).",
    ]

    os.makedirs(DOCS, exist_ok=True)
    with open(os.path.join(DOCS, "overclocking.md"), "w") as fp:
        fp.write("\n".join(md) + "\n")
    global JOB
    JOB = (data, ibis, skew_ps)
    with multiprocessing.get_context("fork").Pool(4) as pool:
        sweep = pool.map(volt_point, [(mt, v) for v in VOLTS for mt in SPEEDS_MT[1:]], chunksize=1)
    tops = {}
    for v in VOLTS:
        good = [q[0] for q in sweep if q[1] == v and q[3] >= 2 * AC_MV]
        bad = [q[0] for q in sweep if q[1] == v and q[3] < 2 * AC_MV]
        tops[v] = max([g for g in good if not bad or g < min(bad)], default=3200)
    vt = ["", "## What a higher voltage gives", "",
          "Eye and crosstalk grow with the supply, the input level of the DRAM (180 mV) does not. The table is the command eye with the",
          "crosstalk taken off, standard FR-4, and the 2T margin against the clock with crosstalk.", "",
          "| Data rate | " + " | ".join("%.2f V" % v for v in VOLTS) + " |", "| --- |" + " ---: |" * len(VOLTS)]
    for mt in SPEEDS_MT[1:]:
        c = [next(q for q in sweep if q[:2] == (mt, v)) for v in VOLTS]
        vt.append("| DDR4-%d | " % mt + " | ".join("%.0f mV, %s%s" % (q[3], "closed" if q[4] is None else "%+.0f ps" % q[4], "" if q[3] >= 2 * AC_MV else " (fails)") for q in c) + " |")
    vt.append("| **Highest rate with every rate below it passing** | " + " | ".join("**DDR4-%d**" % tops[v] for v in VOLTS) + " |")
    vt += ["", "**1.50 V is the absolute maximum of the DRAM, not a setting to use.** 1.45 V leaves 50 mV for overshoot and is the most this page",
           "counts on; it shortens the life of the parts and needs airflow. The mainboard decides whether these voltages can be set.",
           "The supply copper carries all of them, see [power-integrity.md](power-integrity.md)."]
    path = os.path.join(DOCS, "overclocking.md")
    text = open(path).read()
    i = text.index("## Practical hardware")
    open(path, "w").write(text[:i].rstrip("\n") + "\n" + "\n".join(vt) + "\n\n" + text[i:])
    json.dump({"rows": rows, "voltage": sweep, "tops": {"%.2f" % v: t for v, t in tops.items()}, "skew_ps": skew_ps, "skew_at": [skew_net, skew_ref], "holds_with_crosstalk": {"1.20": top_12, "1.35": top_135, "1.35 low loss": top_ll}},
              open(os.path.join(DOCS, "si", "overclock.json"), "w"), indent=1)
    print(f"wrote docs/overclocking.md + 3 SVGs (worst 4000 MT/s eye: {net4k}@{dram4k} {h4k:.0f} mV)")


if __name__ == "__main__":
    main()
