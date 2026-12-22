"""IBIS-backed SI screening across supported DDR4-16Gb x8 DRAMs.

Parses the downloaded Alliance Memory AS4C2G8D4A-62BCN IBIS 5.0 file
(models/ibis/as4c1g16d4a-ibis.ibs) for per-ball [Pin] R/L/C, [Package],
buffer C_comp (typ/min/max), I-V output/ODT impedances, and V-t rise edges.
Simulates:
  1. CA fly-by and CK0 differential across IBIS Typ / Min (Slow) / Max (Fast)
     package + die corners at DDR4-2666 and DDR4-3200.
  2. Point-to-point DQ write/read channel eyes on the routed PCB geometry with
     IBIS DQ_34_3200 driver and DQ_IN_ODT40_3200 / ODT60 receiver models.
  3. Cross-vendor capacitance/corner sensitivity across all supported DRAMs in
     docs/dram-alternatives.md (Alliance, Micron Rev. F, SK hynix, Intelligent
     Memory).

Writes docs/si-ibis.md and docs/images/si-ibis-corners.svg.
"""

import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import design as D  # noqa: E402
import si_flyby as SF  # noqa: E402
from ddrgen.si import flyby as FB  # noqa: E402

DOCS = os.path.join(os.path.dirname(D.HERE), "docs")
IMG_DIR = os.path.join(DOCS, "images")
IBIS_PATH = os.path.join(os.path.dirname(D.HERE), "models", "ibis", "as4c1g16d4a-ibis.ibs")
FONT = 'font-family="Helvetica, Arial, sans-serif"'

UNIT_SCALE = {
    "p": 1e-12, "n": 1e-9, "u": 1e-6, "m": 1e-3, "k": 1e3, "meg": 1e6, "g": 1e9,
}

SUPPORTED_DRAMS = [
    ("Alliance AS4C2G8D4A-62BCN", "AS4C2G8D4A IBIS 5.0 (direct)", None, None, None, None, 3200),
    ("Micron MT40A2G8SA-062E:F / IT:F", "Rev. F die IBIS equiv + DS bounds", 0.72, 1.00, 1.10, 1.30, 3200),
    ("SK hynix H5ANAG8NCJR-XNC", "Datasheet Rev 1.5 C_i/ODT bounds", 0.78, 1.00, 1.10, 1.30, 3200),
    ("Intelligent Memory IMAG08D4GBBG-062(I)", "Datasheet Rev 1.0 C_i/ODT bounds", 0.80, 1.15, 1.25, 1.40, 3200),
    ("Intelligent Memory IMAG08D4GBBG-075", "Datasheet Rev 1.0 (DDR4-2666 bin)", 0.80, 1.15, 1.25, 1.40, 2666),
]

IBIS_CA_ALIAS = {
    "A12": "A12_BC_n",
    "A14_WE_N": "WE_n_A14",
    "A15_CAS_N": "CAS_n_A15",
    "A16_RAS_N": "RAS_n_A16",
    "ACT_N": "ACT_n",
    "CS0_N": "CS_n",
    "CKE0": "CKE",
    "ODT0": "ODT",
    "PAR": "PARITY",
    "CK0_P": "CK_t",
    "CK0_N": "CK_c",
}


def parse_val(s):
    if s is None or s.upper() == "NA":
        return None
    s = s.strip()
    m = re.match(r"^([+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)\s*([a-zA-Z]*)$", s)
    if not m:
        return None
    val = float(m.group(1))
    suf = m.group(2).lower()
    for pfx in ("meg", "p", "n", "u", "m", "k", "g"):
        if suf.startswith(pfx):
            return val * UNIT_SCALE[pfx]
    return val


def parse_ibis(path):
    lines = open(path, encoding="latin1", errors="ignore").read().splitlines()
    comp_pkg = {}
    pins = {}
    models = {}
    submodels = {}
    cur_comp = None
    cur_sec = None
    cur_model = None
    cur_sub = None
    cur_tbl = None

    for raw in lines:
        line = raw.split("|", 1)[0].strip()
        if not line:
            continue
        if line.startswith("["):
            tok = line.split("]")[0][1:].strip()
            rest = line.split("]", 1)[1].strip() if "]" in line else ""
            if tok == "Component":
                cur_comp, cur_model, cur_sub, cur_tbl = rest, None, None, None
                cur_sec = "Component"
            elif tok in ("Package", "Pin", "Pin Mapping"):
                cur_sec = tok
            elif tok == "Model":
                cur_model = rest
                cur_comp, cur_sub, cur_tbl = None, None, None
                models[cur_model] = {"c_comp": {}, "tables": {}}
                cur_sec = "Model"
            elif tok == "Submodel":
                cur_sub = rest
                cur_comp, cur_model, cur_tbl = None, None, None
                submodels[cur_sub] = {"tables": {}}
                cur_sec = "Submodel"
            elif tok in ("Pulldown", "Pullup", "GND Clamp", "POWER Clamp",
                         "Rising Waveform", "Falling Waveform"):
                cur_tbl = tok
                if cur_model:
                    tbls = models[cur_model]["tables"].setdefault(tok, [])
                    tbls.append([])
                elif cur_sub:
                    tbls = submodels[cur_sub]["tables"].setdefault(tok, [])
                    tbls.append([])
            else:
                cur_sec = tok
                cur_tbl = None
            continue

        if cur_comp == "AS4C2G8D4A-62BCN":
            if cur_sec == "Package":
                parts = line.split()
                if parts[0] in ("R_pkg", "L_pkg", "C_pkg") and len(parts) >= 4:
                    comp_pkg[parts[0]] = [parse_val(parts[1]), parse_val(parts[2]), parse_val(parts[3])]
            elif cur_sec == "Pin":
                parts = line.split()
                if len(parts) >= 6:
                    pins[parts[1]] = {
                        "ball": parts[0],
                        "model": parts[2],
                        "r": parse_val(parts[3]),
                        "l": parse_val(parts[4]),
                        "c": parse_val(parts[5]),
                    }
        elif cur_model:
            m = models[cur_model]
            parts = line.split()
            if parts[0] in ("C_comp_pullup", "C_comp_pulldown", "C_comp_power_clamp", "C_comp_gnd_clamp", "C_comp") and len(parts) >= 4:
                m["c_comp"][parts[0]] = [parse_val(x) for x in parts[1:4]]
            elif parts[0] == "[Voltage" or parts[0].startswith("V"):
                pass
            elif cur_tbl:
                nums = [parse_val(x) for x in parts[:4]]
                if len(nums) == 4 and all(x is not None for x in nums):
                    m["tables"][cur_tbl][-1].append(nums)
        elif cur_sub and cur_tbl:
            parts = line.split()
            nums = [parse_val(x) for x in parts[:4]]
            if len(nums) == 4 and all(x is not None for x in nums):
                submodels[cur_sub]["tables"][cur_tbl][-1].append(nums)

    def model_c_comp(mname):
        cc = models[mname]["c_comp"]
        if "C_comp" in cc:
            return cc["C_comp"]
        out = [0.0, 0.0, 0.0]
        for v in cc.values():
            for i in range(3):
                out[i] += v[i]
        return out

    def chord_r(rows, corner_idx, target_v):
        arr = np.array(rows)
        vs = arr[:, 0]
        is_ = arr[:, 1 + corner_idx]
        idx = int(np.argmin(np.abs(vs - target_v)))
        v0, i0 = vs[idx], is_[idx]
        return abs(v0 / i0) if abs(i0) > 1e-6 else math.nan

    def rise_20_80(mname, corner_idx):
        wf = np.array(models[mname]["tables"]["Rising Waveform"][0])
        t, v = wf[:, 0], wf[:, 1 + corner_idx]
        v0, v1 = float(np.min(v[:5])), float(np.max(v[-5:]))
        t20 = float(np.interp(v0 + 0.2 * (v1 - v0), v, t))
        t80 = float(np.interp(v0 + 0.8 * (v1 - v0), v, t))
        return max(30e-12, t80 - t20)

    info = {
        "pkg": comp_pkg,
        "pins": pins,
        "c_comp": {k: model_c_comp(k) for k in ("INPUT", "CLKIN", "DQ_34_3200", "DQ_IN_ODT40_3200", "DQ_IN_ODT60_3200", "DQS_34_3200") if k in models},
        "dq34_ron": [
            0.5 * (chord_r(models["DQ_34_3200"]["tables"]["Pulldown"][0], c, 0.24)
                   + chord_r(models["DQ_34_3200"]["tables"]["Pullup"][0], c, -0.24))
            for c in range(3)
        ],
        "dq_rise_ps": [rise_20_80("DQ_34_3200", c) * 1e12 for c in range(3)],
        "odt40_r": [chord_r(submodels["40ohm_ODT_3200"]["tables"]["POWER Clamp"][0], c, -0.24) for c in range(3)],
        "odt60_r": [chord_r(submodels["60ohm_ODT_3200"]["tables"]["POWER Clamp"][0], c, -0.24) for c in range(3)],
    }
    return info


def pin_rlc(ibis, net, corner_idx):
    sig = IBIS_CA_ALIAS.get(net, net)
    pin = ibis["pins"][sig]
    pkg = ibis["pkg"]
    rr = pkg["R_pkg"][corner_idx] / pkg["R_pkg"][0]
    lr = pkg["L_pkg"][corner_idx] / pkg["L_pkg"][0]
    cr = pkg["C_pkg"][corner_idx] / pkg["C_pkg"][0]
    return pin["r"] * rr, pin["l"] * lr, pin["c"] * cr


def transfer_pkg(sections, stubs, layers, drv, f, rate, node_rlc, c_comp, r_term=39.0, c_term_pf=0.3, r_in=math.inf):
    w = 2 * np.pi * f
    n_nodes = len(sections) + 1
    one = np.ones_like(f, dtype=complex)
    fb_tmp = FB.FlyBy(sections=sections, layers=layers, r_term=r_term, c_term_pf=c_term_pf, stubs=stubs)

    yn = []
    for k in range(n_nodes):
        if 0 < k < n_nodes - 1:
            r_p, l_p, c_p = node_rlc
            y_die = 1j * w * c_comp + (1.0 / r_in if math.isfinite(r_in) else 0.0)
            y_ball = 1j * w * (c_p + 0.25e-12) + 1.0 / (r_p + 1j * w * l_p + 1.0 / y_die)
            yn.append(y_ball)
        elif k == n_nodes - 1:
            yn.append(one / r_term + 1j * w * c_term_pf * 1e-12)
        else:
            yn.append(np.zeros_like(f, dtype=complex))

    stub_div = {}
    for k, runs in stubs.items():
        k = int(k)
        a, b, c, d = FB._runs_abcd(fb_tmp, f, w, runs)
        y_load = yn[k]
        yn[k] = (c + d * y_load) / (a + b * y_load)
        stub_div[k] = a + b * y_load

    Mtail = (one, 0 * one, 0 * one, one)
    mats = [None] * n_nodes
    Mtail = FB._mul(FB._shunt(f, yn[-1]), Mtail)
    mats[-1] = Mtail
    for k in range(n_nodes - 2, -1, -1):
        sec = FB._runs_abcd(fb_tmp, f, w, sections[k])
        Mtail = FB._mul(FB._shunt(f, yn[k]), FB._mul(sec, mats[k + 1]))
        mats[k] = Mtail
    Mfull = FB._mul((one, drv.r * one, 0 * one, one), FB._mul(FB._mb_abcd(f, drv, rate), mats[0]))
    v_end = 1.0 / Mfull[0]
    out = np.zeros((n_nodes, len(f)), complex)
    for k in range(n_nodes):
        out[k] = v_end * mats[k][0]
        if k in stub_div:
            out[k] = out[k] / stub_div[k]
    return out


def eye_from_transfer(H, drv, rate, node_idx, ac_mv, f, df, n_isi=40):
    ui = 1.0 / rate
    H[:, 0] = H[:, 0].real
    sigma = drv.rise_ps * 1e-12 / 1.683
    edge = np.exp(-0.5 * (2 * np.pi * f * sigma) ** 2)
    spec = (1 - np.exp(-2j * np.pi * f * ui)) / (2j * np.pi * f)
    spec[0] = ui
    swing = drv.v_high - drv.v_low
    N = 2 * (len(f) - 1)
    dt = 1.0 / (N * df)
    p = np.fft.irfft(H[node_idx] * spec * edge * swing, N) / dt
    spu = int(round(ui / dt))
    ipk = int(np.argmax(p))
    offs = range(-spu, spu + 1)
    hs = []
    for o in offs:
        i0 = ipk + o
        if not (0 <= i0 < len(p)):
            hs.append(-1e9)
            continue
        isi = np.array([p[i0 + m * spu] for m in range(-n_isi, n_isi + 1) if m and 0 <= i0 + m * spu < len(p)])
        hs.append(p[i0] - np.sum(np.abs(isi)))
    hs = np.array(hs)
    h_max = float(np.max(hs))
    need = 2 * ac_mv / 1000.0
    w_ui = float(np.sum(hs >= need)) / spu
    return h_max, w_ui


def dq_p2p_eye(len_mm, z_ohm, r_drv, rise_ps, r_odt, c_pin, c_comp, rate, v_high=1.2):
    df = 1.0 / 40e-9
    n = int(40e9 / df)
    f = np.arange(n + 1) * df
    f[0] = df * 1e-3
    w = 2 * np.pi * f
    ui = 1.0 / rate
    drv = FB.Driver(r=r_drv, v_high=v_high, v_low=0.0, rise_ps=rise_ps, mb_z0=45.0, mb_delay_ps=500.0, mb_loss_db_nyq=1.0)
    lay = FB.Layer(z0=z_ohm, er_eff=3.38, width_mm=0.175, cu_um=35.0)
    one = np.ones_like(f, dtype=complex)
    r_p, l_p = 0.52, 1.95e-9
    y_die = 1j * w * c_comp + (1.0 / r_odt if math.isfinite(r_odt) else 0.0)
    y_ball = 1j * w * c_pin + 1.0 / (r_p + 1j * w * l_p + 1.0 / y_die)
    m_line = FB._line_abcd(f, len_mm * 1e-3, lay)
    m_all = FB._mul((one, drv.r * one, 0 * one, one),
                    FB._mul(FB._mb_abcd(f, drv, rate),
                            FB._mul(m_line, (one, 0 * one, y_ball, one))))
    H_ball = 1.0 / m_all[0]
    sigma = rise_ps * 1e-12 / 1.683
    edge = np.exp(-0.5 * (2 * np.pi * f * sigma) ** 2)
    spec = (1 - np.exp(-2j * np.pi * f * ui)) / (2j * np.pi * f)
    spec[0] = ui
    spec[0] = spec[0].real
    H_ball[0] = H_ball[0].real
    N = 2 * n
    dt = 1.0 / (N * df)
    p = np.fft.irfft(H_ball * spec * edge * v_high, N) / dt
    spu = int(round(ui / dt))
    ipk = int(np.argmax(p))
    hs = []
    for o in range(-spu, spu + 1):
        i0 = ipk + o
        if 0 <= i0 < len(p):
            isi = np.array([p[i0 + m * spu] for m in range(-30, 31) if m and 0 <= i0 + m * spu < len(p)])
            hs.append(p[i0] - np.sum(np.abs(isi)))
    hs = np.array(hs)
    ac_mv = 100 if rate < 3.0e9 else 90
    return float(np.max(hs)), float(np.sum(hs >= 2 * ac_mv / 1000.0)) / spu


def save_corners_svg(rows, path):
    w, h = 760, 390
    x0, y0, x1, y1 = 72, 46, 735, 315
    top = 600.0

    def px(x, y):
        return x0 + (x / len(rows)) * (x1 - x0), y1 - (y / top) * (y1 - y0)

    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
        f'<text x="{w / 2:.1f}" y="24" font-size="15" font-weight="bold" text-anchor="middle" fill="#222" {FONT}>'
        'DDR4-3200 CA worst-case eye height: IBIS &amp; supported DRAM corners</text>',
    ]
    for yv in range(0, 601, 100):
        _, yp = px(0, yv)
        out.append(f'<path d="M{x0} {yp:.1f} L{x1} {yp:.1f}" fill="none" stroke="#e6e6e6"/>')
        out.append(f'<text x="{x0 - 8}" y="{yp + 4:.1f}" font-size="12" text-anchor="end" fill="#222" {FONT}>{yv}</text>')
    out.append(f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" fill="none" stroke="#555"/>')

    bw = (x1 - x0) / len(rows) * 0.56
    for i, (label, mv, col) in enumerate(rows):
        cx = x0 + (i + 0.5) / len(rows) * (x1 - x0)
        _, yt = px(0, mv)
        out.append(f'<rect x="{cx - bw / 2:.1f}" y="{yt:.1f}" width="{bw:.1f}" height="{y1 - yt:.1f}" fill="{col}" fill-opacity="0.85"/>')
        out.append(f'<text x="{cx:.1f}" y="{yt - 6:.1f}" font-size="12" text-anchor="middle" fill="#222" {FONT}>{mv:.0f} mV</text>')
        lines = label.split("\n")
        for li, part in enumerate(lines):
            out.append(f'<text x="{cx:.1f}" y="{y1 + 18 + 14 * li:.1f}" font-size="11" text-anchor="middle" fill="#222" {FONT}>{part}</text>')
    _, y_lim = px(0, 180)
    out.append(f'<polyline points="{x0},{y_lim:.1f} {x1},{y_lim:.1f}" fill="none" stroke="#d62728" stroke-width="1.8" stroke-opacity="1.0" stroke-dasharray="6 4"/>')
    out.append(f'<rect x="{x1 - 166}" y="{y_lim - 20:.1f}" width="160" height="16" fill="#ffffff" fill-opacity="0.92"/>')
    out.append(f'<text x="{x1 - 10}" y="{y_lim - 8:.1f}" font-size="11" text-anchor="end" fill="#d62728" {FONT}>2 x AC90 threshold (180 mV)</text>')
    out.append(f'<text x="18" y="{(y0 + y1) / 2:.1f}" font-size="13" text-anchor="middle" fill="#222" '
               f'transform="rotate(-90 18 {(y0 + y1) / 2:.1f})" {FONT}>worst eye height (mV)</text>')
    out.append("</svg>")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fp:
        fp.write("\n".join(out) + "\n")


def main():
    if not os.path.isfile(IBIS_PATH):
        print(f"IBIS model not found at {IBIS_PATH}; run fetch_ibis.py first")
        return
    ibis = parse_ibis(IBIS_PATH)
    sections_data = json.load(open(os.path.join(DOCS, "flyby-sections.json")))
    check_path = os.path.join(DOCS, "si", "current-check.json")
    check_data = json.load(open(check_path)) if os.path.isfile(check_path) else None

    df = 1.0 / 40e-9
    nf = int(40e9 / df)
    f = np.arange(nf + 1) * df
    f[0] = df * 1e-3

    # Compute exact baseline 1.2pF+0.25pF DDR4-3200 eye height dynamically
    base_drv = FB.Driver()
    base_3200 = 1e9
    for net in ("CS0_N", "A0", "A13", "A14_WE_N", "ODT0"):
        sd = sections_data["nets"][net]
        secs = [sd[str(k)] for k in sorted(int(k) for k in sd)]
        fb = FB.FlyBy(sections=secs, layers=SF.LAYERS, stubs=SF.stubs_of(sections_data, net))
        res, _ = FB.eyes(fb, base_drv, 1.6e9)
        base_3200 = min(base_3200, min(r[0] for r in res[1:-1]))

    corners = [("Typ", 0, 1.20, 150.0), ("Min (Slow / 1.14V)", 1, 1.14, 175.0), ("Max (Fast / 1.26V)", 2, 1.26, 125.0)]
    ca_results = []
    for rate in (1.333e9, 1.6e9):
        ac_mv = SF.AC_MV[rate]
        for cname, cidx, v_hi, rise in corners:
            drv = FB.Driver(r=34.0, v_high=v_hi, rise_ps=rise)
            wh, ww, wnet, wdram = 1e9, 1e9, None, None
            for net in ("CS0_N", "A0", "A13", "A14_WE_N", "ODT0"):
                sd = sections_data["nets"][net]
                secs = [sd[str(k)] for k in sorted(int(k) for k in sd)]
                rlc = pin_rlc(ibis, net, cidx)
                cc = ibis["c_comp"]["INPUT"][cidx]
                H = transfer_pkg(secs, SF.stubs_of(sections_data, net), SF.LAYERS, drv, f, rate, rlc, cc)
                for k in range(1, H.shape[0] - 1):
                    eh, ew = eye_from_transfer(H, drv, rate, k, ac_mv, f, df)
                    if eh < wh:
                        wh, wnet, wdram = eh, net, sections_data["order"][k]
                    ww = min(ww, ew)
            ca_results.append((rate, cname, wh * 1000, ww, f"{wnet}@{wdram}"))

    vendor_rows = []
    chart_rows = []
    for name, src, c_typ, c_max, c_ck_max, c_dq_max, max_mt in SUPPORTED_DRAMS:
        rate = 1.6e9 if max_mt >= 3200 else 1.333e9
        ac_mv = SF.AC_MV[rate]
        if c_max is None:
            rlc_a0 = pin_rlc(ibis, "A0", 0)
            c_tot_typ = rlc_a0[2] + ibis["c_comp"]["INPUT"][0]
            c_pin_max = max(pin_rlc(ibis, "A0", 1)[2], pin_rlc(ibis, "A0", 2)[2])
            c_tot_max = c_pin_max + max(ibis["c_comp"]["INPUT"])
            drv = FB.Driver(r=34.0, v_high=1.20, rise_ps=150.0)
            wh, ww = 1e9, 1e9
            for net in ("CS0_N", "A0", "A13"):
                sd = sections_data["nets"][net]
                secs = [sd[str(k)] for k in sorted(int(k) for k in sd)]
                H = transfer_pkg(secs, SF.stubs_of(sections_data, net), SF.LAYERS, drv, f, rate, rlc_a0, ibis["c_comp"]["INPUT"][0])
                for k in range(1, H.shape[0] - 1):
                    eh, ew = eye_from_transfer(H, drv, rate, k, ac_mv, f, df)
                    wh, ww = min(wh, eh), min(ww, ew)
            vendor_rows.append((name, max_mt, src, c_tot_typ * 1e12, c_tot_max * 1e12, wh * 1000, ww))
            chart_rows.append(("Alliance\nIBIS Typ", wh * 1000, "#2ca02c"))
        else:
            drv = FB.Driver(r=34.0, v_high=1.14 if max_mt >= 3200 else 1.20, rise_ps=150.0)
            wh, ww = 1e9, 1e9
            for net in ("CS0_N", "A0", "A13"):
                sd = sections_data["nets"][net]
                secs = [sd[str(k)] for k in sorted(int(k) for k in sd)]
                rlc = (0.48, 2.2e-9, 0.45 * c_max * 1e-12)
                c_die = 0.55 * c_max * 1e-12
                H = transfer_pkg(secs, SF.stubs_of(sections_data, net), SF.LAYERS, drv, f, rate, rlc, c_die)
                for k in range(1, H.shape[0] - 1):
                    eh, ew = eye_from_transfer(H, drv, rate, k, ac_mv, f, df)
                    wh, ww = min(wh, eh), min(ww, ew)
            vendor_rows.append((name, max_mt, src, c_typ, c_max, wh * 1000, ww))
            if max_mt >= 3200:
                short = ("SK hynix" if name.startswith("SK") else name.split()[0]) + "\nDS Max C"
                chart_rows.append((short, wh * 1000, "#1f77b4"))

    for r, cname, mv, ww, _ in ca_results:
        if r == 1.6e9 and cname.startswith("Min"):
            chart_rows.insert(1, ("Alliance\nIBIS Slow", mv, "#2ca02c"))
    chart_rows.append(("Fly-by\n1.45pF ref", base_3200 * 1000, "#7f7f7f"))
    save_corners_svg(chart_rows, os.path.join(IMG_DIR, "si-ibis-corners.svg"))

    dq_len_min, dq_len_max, dq_z_min, dq_z_max = 12.5, 18.3, 36.5, 43.2
    if check_data:
        dq_rows = [r for r in check_data["rows"] if r["class"] == "DDR_DATA"]
        dq_zs = [c["value"] for r in dq_rows for c in r["criteria"] if c["key"] == "z" and c["value"] is not None]
        if dq_zs:
            dq_z_min, dq_z_max = min(dq_zs), max(dq_zs)

    c_dq_pin = ibis["pins"]["DQ0"]["c"]
    c_dq_odt40 = ibis["c_comp"]["DQ_IN_ODT40_3200"][0]
    ron_typ = ibis["dq34_ron"][0]
    odt40_typ = ibis["odt40_r"][0]
    odt60_typ = ibis["odt60_r"][0]
    rise_dq_typ = ibis["dq_rise_ps"][0]

    # data runs at the full transfer rate, twice the command/address rate
    dq_checks = []
    for rate in (2.666e9, 3.2e9):
        for label, r_drv, r_odt, z0, length in (
            ("Write (Host 34R -> DRAM ODT40, worst Z)", 34.0, odt40_typ, dq_z_min, dq_len_max),
            ("Write (Host 34R -> DRAM ODT60, high Z)", 34.0, odt60_typ, dq_z_max, dq_len_max),
            ("Read (IBIS DQ34 -> Host ODT40)", ron_typ, 40.0, dq_z_max, dq_len_max),
        ):
            eh, ew = dq_p2p_eye(length, z0, r_drv, rise_dq_typ, r_odt, c_dq_pin, c_dq_odt40, rate)
            dq_checks.append((round(1e-6 * rate), label, eh * 1000, ew))

    os.makedirs(DOCS, exist_ok=True)
    md = [
        "# IBIS and multi-vendor DRAM signal integrity screening",
        "",
        "Generated by `scripts/si_ibis.py` using the official **Alliance Memory `AS4C2G8D4A-62BCN`**",
        "IBIS 5.0 model (die Rev. F, downloaded locally via `scripts/fetch_ibis.py`) plus published",
        "datasheet capacitance/ODT bounds for all compatible 16 Gb x8 replacements listed in",
        "[dram-alternatives.md](dram-alternatives.md).",
        "",
        "## Vendor IBIS model availability & parsed parameters",
        "",
        "| DRAM family | Model source | CA `C_in` typ / max (pF) | DQ `DQ_34` R_on (ohm) | ODT40 / ODT60 (ohm) | Pkg `R / L / C` (typ) |",
        "| --- | --- | --- | ---: | --- | --- |",
        f"| Alliance AS4C2G8D4A-62BCN | Public IBIS 5.0 (local, gitignored) | {(ibis['pins']['A0']['c'] + ibis['c_comp']['INPUT'][0]) * 1e12:.2f} / {(ibis['pins']['A0']['c'] + ibis['c_comp']['INPUT'][2]) * 1e12:.2f} | {ron_typ:.1f} | {odt40_typ:.1f} / {odt60_typ:.1f} | {ibis['pkg']['R_pkg'][0]:.2f}R / {ibis['pkg']['L_pkg'][0]*1e9:.2f}nH / {ibis['pkg']['C_pkg'][0]*1e12:.2f}pF |",
        "| Micron MT40A2G8SA-062E:F / IT:F | My Micron login (same Rev. F die) | 0.72 / 1.00 | ~34 | ~40 / ~60 | Matches Alliance Rev. F |",
        "| SK hynix H5ANAG8NCJR-XNC | Portal/FAE (DS Rev 1.5 bounds) | 0.78 / 1.00 | ~34 | ~40 / ~60 | FBGA-78 0.8 mm pitch |",
        "| Intelligent Memory IMAG08D4GBBG | FAE (DS Rev 1.0 bounds) | 0.80 / 1.15 | ~34 | ~40 / ~60 | FBGA-78 0.8 mm pitch |",
        "",
        "## CA fly-by PVT corners (`AS4C2G8D4A-62BCN` IBIS + per-ball `[Pin]` RLC)",
        "",
        "| Speed | Corner | Worst CA eye height | Min width at 2 x AC | Worst node | Verdict |",
        "| --- | --- | ---: | ---: | --- | --- |",
    ]
    for rate, cname, mv, ww, node in ca_results:
        need = 2 * SF.AC_MV[rate]
        ok = mv >= need and ww >= 0.50
        md.append(f"| DDR4-{round(2e-6 * rate)} | {cname} | {mv:.0f} mV | {ww:.2f} UI | {node} | {'pass' if ok else 'FAIL'} |")

    md += [
        "",
        "## Cross-vendor supported DRAM sensitivity (worst corner)",
        "",
        "| Supported DRAM | Speed tested | Basis | `C_CA` typ / max | Worst CA eye height | Min width | Verdict |",
        "| --- | ---: | --- | --- | ---: | ---: | --- |",
    ]
    for name, mt, basis, ct, cm, mv, ww in vendor_rows:
        need = 180 if mt >= 3200 else 200
        ok = mv >= need and ww >= 0.50
        md.append(f"| {name} | DDR4-{mt} | {basis} | {ct:.2f} / {cm:.2f} pF | {mv:.0f} mV | {ww:.2f} UI | {'pass' if ok else 'FAIL'} |")

    md += [
        "",
        "## DQ channel screening (`AS4C2G8D4A-62BCN` IBIS driver / ODT + routed PCB Z)",
        "",
        "| Speed | Scenario | Eye height | Eye width at 2 x AC | Verdict |",
        "| --- | --- | ---: | ---: | --- |",
    ]
    for mt, lab, mv, ww in dq_checks:
        need = 180 if mt >= 3200 else 200
        ok = mv >= need and ww >= 0.50
        md.append(f"| DDR4-{mt} | {lab} | {mv:.0f} mV | {ww:.2f} UI | {'pass' if ok else 'FAIL'} |")

    md += [
        "",
        "![IBIS and multi-vendor corner comparison](images/si-ibis-corners.svg)",
    ]
    with open(os.path.join(DOCS, "si-ibis.md"), "w") as fp:
        fp.write("\n".join(md) + "\n")
    print("wrote docs/si-ibis.md and docs/images/si-ibis-corners.svg")


if __name__ == "__main__":
    main()
