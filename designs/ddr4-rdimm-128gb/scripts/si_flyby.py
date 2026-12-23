"""Fly-by command/address and clock eyes per DRAM from the routed geometry.

Reads the sections written by flyby_sections.py (docs/flyby-sections.json) and
writes si-flyby.md and si-flyby.json. Give --board and --chains to measure the
sections from a board first (the same measurement flyby_sections.py does).

Topology: the register U1 drives two symmetric chains, one through the chip
columns left of the central bay (QA_*) and one through the columns right (QB_*),
QRST_n and DRAM_ALERT_n on both. A terminated CA chain ends on pad 1 of its
28.7 ohm resistor to VTT (0.6 V); a clock pair ends on its 82 ohm across P and N.

Model (all assumptions are listed in the report):
  * line parameters per layer come from the stackup in gen_pcb.STACKUP: IPC-2141
    impedance and a dielectric-weighted effective permittivity (stackup_models);
  * DRAM load per node: CI of the 4H 3DS stack at the speed bin (Micron 16Gb/32Gb
    3DS datasheet Table 17, m3ds.txt line 1475) plus the package capacitance (Table
    16, lines 1404 and 1408), plus a ball/pad capacitance;
  * 0.3 pF per via, no CA ODT;
  * driver: 34 ohm, 150 ps edge on the module, no host trace, see make_driver;
  * worst case (peak distortion) eye, no jitter, no crosstalk, no equalisation.
"""

import argparse
import json
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
import gen_pcb  # noqa: E402
from ddrgen.si import flyby as FB  # noqa: E402

DOCS = os.path.join(os.path.dirname(D.HERE), "docs")
C0_MM_PS = 0.299792458          # mm per ps in vacuum
RHO_CU = 1.72e-8

# ---------------------------------------------------------------- stackup
SIGNAL_LAYERS = ["F.Cu", "In2.Cu", "In4.Cu", "In6.Cu", "In7.Cu", "In9.Cu", "In11.Cu", "B.Cu"]
PLANES = ["In1.Cu", "In3.Cu", "In5.Cu", "In8.Cu", "In10.Cu", "In12.Cu"]
# plane nets as the stackup names them (gen_pcb.patch_stackup) and the nearest plane
REF_PLANE = {"F.Cu": "In1.Cu", "In2.Cu": "In3.Cu", "In4.Cu": "In5.Cu", "In6.Cu": "In5.Cu",
             "In7.Cu": "In8.Cu", "In9.Cu": "In8.Cu", "In11.Cu": "In10.Cu", "B.Cu": "In12.Cu"}
TRACK_W = 0.10   # mm, the routed width of every signal class (project.CLASSES)


def stackup_layers(text=None):
    """Parse gen_pcb.STACKUP: list of dicts (name, kind, t_mm, er) top to bottom, with
    the mm position of the layer centre measured from the top copper face."""
    text = text or gen_pcb.STACKUP
    rows = []
    for m in re.finditer(r'\(layer "([^"]+)" \(type "([^"]+)"\)(.*?)\)\s*\n', text):
        name, kind, rest = m.groups()
        t = re.search(r"\(thickness ([0-9.]+)\)", rest)
        e = re.search(r"\(epsilon_r ([0-9.]+)\)", rest)
        if kind in ("copper", "core", "prepreg") and t:
            rows.append({"name": name, "kind": kind, "t": float(t.group(1)),
                         "er": float(e.group(1)) if e else None})
    z = 0.0
    for r in rows:
        r["z0"], r["z1"] = z, z + r["t"]
        r["zc"] = z + r["t"] / 2
        z += r["t"]
    return rows


def _between(rows, name_a, name_b):
    """Dielectric thickness and thickness-weighted permittivity between the facing
    surfaces of two copper layers; inner copper in between counts as dielectric
    (it is mostly absent copper on a signal layer)."""
    ia = next(i for i, r in enumerate(rows) if r["name"] == name_a)
    ib = next(i for i, r in enumerate(rows) if r["name"] == name_b)
    lo, hi = min(ia, ib), max(ia, ib)
    seg = rows[lo + 1:hi]
    th = sum(r["t"] for r in seg)
    ers = [(r["t"], r["er"] if r["er"] else None) for r in seg]
    known = [(t, e) for t, e in ers if e]
    er_mean = sum(t * e for t, e in known) / sum(t for t, _ in known)
    return th, er_mean


def _z_stripline(b, w, t, er):
    return 60.0 / math.sqrt(er) * math.log(1.9 * b / (0.8 * w + t))


def stackup_models(width=TRACK_W, rows=None):
    """Per signal layer: dict(z0, er_eff, ps_per_mm, kind, h, planes). Microstrip
    (F, B): IPC-2141 impedance 87/sqrt(er+1.41) ln(5.98 h/(0.8 w + t)) and the
    Hammerstad effective permittivity. Inner layers: offset stripline, the two
    IPC-2141 symmetric-stripline impedances 60/sqrt(er) ln(1.9 b/(0.8 w + t)) for the
    gaps to the nearest plane above and below combined as 2 Z1 Z2 / (Z1 + Z2); the
    effective permittivity is the thickness weighted mean between the two planes."""
    rows = rows or stackup_layers()
    byname = {r["name"]: r for r in rows}
    out = {}
    for lay in SIGNAL_LAYERS:
        t = byname[lay]["t"]
        if lay in ("F.Cu", "B.Cu"):
            plane = "In1.Cu" if lay == "F.Cu" else "In12.Cu"
            h, er = _between(rows, lay, plane)
            z0 = 87.0 / math.sqrt(er + 1.41) * math.log(5.98 * h / (0.8 * width + t))
            er_eff = (er + 1) / 2 + (er - 1) / 2 / math.sqrt(1 + 12 * h / width)
            out[lay] = dict(z0=z0, er_eff=er_eff, kind="microstrip", h=h, planes=[plane], t=t)
        else:
            idx = PLANES
            names = [r["name"] for r in rows]
            i = names.index(lay)
            above = [p for p in idx if names.index(p) < i][-1]
            below = [p for p in idx if names.index(p) > i][0]
            h1, e1 = _between(rows, above, lay)
            h2, e2 = _between(rows, lay, below)
            z1 = _z_stripline(2 * h1 + t, width, t, e1)
            z2 = _z_stripline(2 * h2 + t, width, t, e2)
            z0 = 2 * z1 * z2 / (z1 + z2)
            er_eff = (h1 * e1 + h2 * e2) / (h1 + h2)
            out[lay] = dict(z0=z0, er_eff=er_eff, kind="stripline", h=(h1, h2),
                            planes=[above, below], t=t)
        out[lay]["ps_per_mm"] = math.sqrt(out[lay]["er_eff"]) / C0_MM_PS
    return out


def via_length_mm(rows, a, b):
    """Barrel length between two copper layer centres."""
    ra = next(r for r in rows if r["name"] == a)
    rb = next(r for r in rows if r["name"] == b)
    return abs(ra["zc"] - rb["zc"])


_MODELS = stackup_models()
LAYERS = {}
for _n, _m in _MODELS.items():
    _z = float(os.environ.get("Z_" + _n.split(".")[0].upper(), _m["z0"]))
    LAYERS[_n] = FB.Layer(z0=_z, er_eff=_m["er_eff"], width_mm=TRACK_W,
                          cu_um=_m["t"] * 1000)

# ---------------------------------------------------------------- DRAM load
# Micron 16Gb/32Gb x4/x8 3DS DDR4 datasheet text /tmp/dl_micron/m3ds.txt:
#   Table 17 line 1475: CI (CTRL, ADD, CMD inputs), max: 0.7 pF (2400, 2666),
#                       0.6 pF (2933), 0.55 pF (3200); line 1469 CCK max 0.7 pF
#   Table 16 line 1404: package CI CTRL max 0.70 pF; line 1408: CI ADD CMD max 0.74 pF;
#                       CK package capacitance 0.70 pF (CI CK row)
# Rates: key -> (CA/CK bit rate Hz, CI max pF, CK max pF, AC level mV)
RATES = {
    "DDR4-2666": dict(ca=1.333e9, ci=0.70, cck=0.70, ac=100),
    "DDR4-2933": dict(ca=1.4665e9, ci=0.60, cck=0.70, ac=90),
    "DDR4-3200": dict(ca=1.6e9, ci=0.55, cck=0.70, ac=90),
}
CPKG_ADD, CPKG_CTRL, CPKG_CK = 0.74, 0.70, 0.70
C_BALL_PF = 0.15      # ball, pad and dogbone at each DRAM (assumption)
C_VIA_PF = 0.3        # per via (the FlyBy default)
CTRL_SIGNALS = ("CS0_n", "CS1_n", "CKE0", "CKE1", "ODT0", "ODT1", "C0", "C1")
V_TT = 0.6
R_TERM = 28.7
R_CK_LEG = 41.0       # 82 ohm across P/N = 41 ohm per leg to the odd-mode virtual ground
T_DVAC = 120e-12      # s, time above VIHdiff(AC) for slew rates over 4 V/ns, DDR4 data sheets
CK_THRESHOLD = 0.180  # V, VIHdiff(AC) = 2 x (VIH(AC) - VREF) from DDR4-2933 up, 0.200 below
AC_VREF_LEVELS = True


def is_ctrl(net):
    return net.split("_", 1)[-1] in CTRL_SIGNALS


def c_dram_pf(net, rate):
    """DRAM input load seen at a node of a CA net: die CI plus package capacitance."""
    r = RATES[rate]
    return r["ci"] + (CPKG_CTRL if is_ctrl(net) else CPKG_ADD)


def make_driver(v_high=1.2):
    """RCD02 output driver. The register sits on the module, so there is no host trace in
    front of it: only 20 ps of 45 ohm package line without loss. The JESD82-31A.01 text and
    the Renesas 4RCD0232K sheet give full swing CMOS outputs with programmable strength but
    no ohm value: 34 ohm and a 150 ps edge are assumptions."""
    return FB.Driver(v_high=v_high, mb_z0=45.0, mb_delay_ps=20.0, mb_loss_db_nyq=0.0)


def stubs_of(br):
    return {int(k): v for k, v in (br.get("stubs") or {}).items()}


def run_len(runs):
    return sum(x for t, x in runs if t != "via")


def chain_geometry(br):
    """Totals of a chain: length per layer, via count, total length, nodes."""
    per = {}
    vias = 0
    for s in br["segments"]:
        for t, x in (s or []):
            if t == "via":
                vias += 1
            else:
                per[t] = per.get(t, 0.0) + x
    return per, vias


def loaded_impedance(br, c_node_pf, include_stubs=True):
    """Loaded characteristic impedance of a chain: sqrt(L / (C + C_loads)) with the
    L and C of the routed runs (per layer from the stackup) and the loads spread over
    the chain (every DRAM input, every via)."""
    per, vias = chain_geometry(br)
    st = stubs_of(br)
    if include_stubs:
        for runs in st.values():
            for t, x in runs:
                if t == "via":
                    vias += 1
                else:
                    per[t] = per.get(t, 0.0) + x
    L = C = 0.0
    for lay, mm in per.items():
        m = _MODELS[lay]
        v = C0_MM_PS * 1e9 / math.sqrt(m["er_eff"])      # m/s
        L += m["z0"] / v * mm * 1e-3          # H
        C += 1 / (m["z0"] * v) * mm * 1e-3    # F
    n_dram = len(br["refs"]) - 1 - (1 if br.get("terminated") else 0)
    cl = n_dram * c_node_pf * 1e-12 + vias * C_VIA_PF * 1e-12
    z0 = math.sqrt(L / C) if C else float("nan")
    zl = math.sqrt(L / (C + cl)) if C else float("nan")
    return z0, zl, sum(per.values()), vias, n_dram


def ca_fb(net, br, rate, r_in=math.inf):
    """FlyBy model of one CA chain: nodes U1, the DRAMs, the termination pad."""
    r = RATES[rate]
    terminated = br.get("terminated", False)
    return FB.FlyBy(sections=br["segments"], layers=LAYERS, r_in=r_in,
                    c_in_pf=c_dram_pf(net, rate), c_node_pf=C_BALL_PF, c_via_pf=C_VIA_PF,
                    r_term=R_TERM if terminated else 1e12, v_tt=V_TT, c_term_pf=0.0,
                    stubs=stubs_of(br))


def eye_numbers(fb, drv, rate, nodes):
    """Eye height (V) and width at 2 x AC (UI) of the given nodes."""
    ac = RATES[rate]["ac"]
    res, spu = FB.eyes(fb, drv, RATES[rate]["ca"])
    need = 2 * ac / 1000
    out = []
    for k in nodes:
        h, hh = res[k]
        out.append((h, float(np.sum(hh >= need)) / spu))
    return out


def complete(br):
    return all(s is not None for s in br["segments"])


def ca_family(net):
    return "CTRL" if is_ctrl(net) else "ADD/CMD"


def simulate(data, rates=None):
    """All simulations. Returns dict with 'ca' chain rows, 'clk' rows and the skipped."""
    drv = make_driver()
    rows, skipped = [], []
    for net, brs in sorted(data["nets"].items()):
        if net in ("QRST_n", "DRAM_ALERT_n"):
            continue
        for side, br in sorted(brs.items()):
            if not complete(br):
                skipped.append((net, side, sum(1 for s in br["segments"] if s is None)))
                continue
            row = {"net": net, "side": side, "family": ca_family(net),
                   "refs": br["refs"], "rates": {}}
            nodes = list(range(1, len(br["segments"])))     # DRAMs, last node is the resistor
            cin = None
            for rate in (rates or RATES):
                cin = c_dram_pf(net, rate) + C_BALL_PF
                z0, zl, length, vias, n = loaded_impedance(br, cin)
                fb = ca_fb(net, br, rate)
                ev = eye_numbers(fb, drv, rate, nodes)
                hs = [e[0] for e in ev]
                ws = [e[1] for e in ev]
                k = int(np.argmin(hs))
                row["rates"][rate] = {"h_min": min(hs), "w_min": min(ws), "worst_dram": br["refs"][nodes[k]],
                                      "per_dram_h": hs, "per_dram_w": ws}
                row.setdefault("z0", z0)
                row[f"zl_{rate}"] = zl
            row["length_mm"] = length
            row["vias"] = vias
            row["n_dram"] = n
            row["z_unloaded"] = z0
            rows.append(row)
    clk = []
    for k, ent in sorted(data.get("clocks", {}).items()):
        p, n = ent["P"], ent["N"]
        if not (complete(p) and complete(n)):
            clk.append({"clock": k, "open": True})
            continue
        row = {"clock": k, "side": ent["side"], "open": False, "rates": {}}
        for rate, r in RATES.items():
            leg = []
            for br in (p, n):
                leg.append(FB.FlyBy(sections=br["segments"], layers=LAYERS, r_in=math.inf,
                                    c_in_pf=r["cck"] + CPKG_CK, c_node_pf=C_BALL_PF, c_via_pf=C_VIA_PF,
                                    r_term=R_CK_LEG, v_tt=0.0, c_term_pf=0.0, stubs=stubs_of(br)))
            res = FB.clock_diff(leg[0], leg[1], drv, r["ca"], CK_THRESHOLD)
            amps = [a for a, _ in res]
            fr = [f for _, f in res]
            row["rates"][rate] = {"amp_min": min(amps), "frac_min": min(fr),
                                  "worst_dram": p["refs"][1 + int(np.argmin(amps))]}
        z0, zl, length, vias, nn = loaded_impedance(p, RATES["DDR4-3200"]["cck"] + CPKG_CK + C_BALL_PF)
        row.update(z_unloaded=z0, length_mm=length, vias=vias)
        clk.append(row)
    return {"ca": rows, "clk": clk, "skipped": skipped}


def alert_and_reset(data):
    """DRAM_ALERT_n: open drain into 1k to VDD, no eye: report the RC rise. QRST_n:
    DC check of the register-driven CMOS level at the far DRAM."""
    out = {}
    brs = data["nets"].get("DRAM_ALERT_n", {})
    n_load = 0
    c_line = 0.0
    for side, br in brs.items():
        per, vias = chain_geometry(br)
        for t, x in per.items():
            m = _MODELS[t]
            c_line += x * m["ps_per_mm"] / m["z0"] * 1e-12 * 1e0     # F  (ps/mm / ohm)
        c_line += vias * C_VIA_PF * 1e-12
        n_load += len(br["refs"]) - 1
    # CALERT max 1.5 pF per DRAM (m3ds.txt line 1484) plus the register pin 1.5 pF assumed
    c_tot = c_line + (n_load + 1) * 1.5e-12 + 1.5e-12 * 0
    tau = 1000.0 * c_tot
    out["alert"] = {"c_total_pf": c_tot * 1e12, "tau_ns": tau * 1e9, "t_rise_10_90_ns": 2.2 * tau * 1e9,
                    "n_inputs": n_load, "chains": len(brs),
                    "open": sum(1 for br in brs.values() if not complete(br))}
    # QRST_n DC
    rs = []
    for side, br in data["nets"].get("QRST_n", {}).items():
        per, vias = chain_geometry(br)
        r_cu = sum(x * 1e-3 * RHO_CU / (TRACK_W * 1e-3 * _MODELS[t]["t"] * 1e-3) for t, x in per.items())
        r_cu += vias * 0.003
        i_leak = (len(br["refs"]) - 1) * 2e-6        # 2 uA per input (assumption)
        drop = i_leak * (34.0 + r_cu)
        rs.append({"side": side, "complete": complete(br), "r_copper_ohm": r_cu, "i_leak_uA": i_leak * 1e6,
                   "v_high_far": 1.2 - drop, "v_low_far": drop,
                   "pass": (1.2 - drop) >= 0.8 * 1.2 and drop <= 0.3 * 1.2})
    out["qrst"] = rs
    return out


def main():
    ap = argparse.ArgumentParser(description="fly-by CA/CK eyes from the measured sections")
    ap.add_argument("--sections", default=os.path.join(DOCS, "flyby-sections.json"))
    ap.add_argument("--board", default=None, help="measure sections from this board first")
    ap.add_argument("--chains", default=None, help="routed_chains.json for --board")
    ap.add_argument("--out", default=DOCS, help="directory for si-flyby.md and si-flyby.json")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    if args.board:
        import flyby_sections as FS
        args.sections = os.path.join(args.out, "flyby-sections.json")
        FS.measure(args.board, args.chains, args.sections)
    data = json.load(open(args.sections))
    sim = simulate(data)
    extra = alert_and_reset(data)
    write_outputs(args.out, data, sim, extra)


def table_rows(sim):
    """Per family and rate: worst height, worst width, chain, loaded Z range."""
    out = []
    for fam in ("ADD/CMD", "CTRL"):
        rows = [r for r in sim["ca"] if r["family"] == fam]
        for rate in RATES:
            if not rows:
                out.append((fam, rate, None))
                continue
            w = min(rows, key=lambda r: r["rates"][rate]["h_min"])
            wide = min(rows, key=lambda r: r["rates"][rate]["w_min"])
            zl = [r[f"zl_{rate}"] for r in rows]
            out.append((fam, rate, {
                "h": w["rates"][rate]["h_min"], "h_chain": f"{w['net']}/{w['side']} at {w['rates'][rate]['worst_dram']}",
                "w": wide["rates"][rate]["w_min"], "w_chain": f"{wide['net']}/{wide['side']}",
                "zl_min": min(zl), "zl_max": max(zl), "n": len(rows),
                "h_pass": sum(1 for r in rows if r["rates"][rate]["h_min"] >= 2 * RATES[rate]["ac"] / 1000
                              and r["rates"][rate]["w_min"] >= 0.5)}))
    return out


def write_outputs(out, data, sim, extra):
    tab = table_rows(sim)
    n_ca = sum(len(b) for n, b in data["nets"].items() if n not in ("QRST_n", "DRAM_ALERT_n"))
    lines = ["# Fly-by command/address and clock eyes", "",
             "Generated by `scripts/si_flyby.py` from `flyby-sections.json` (measured on the board).",
             "Chains simulated: %d of %d CA chains (%d skipped as open); clock pairs %d of %d." % (
                 len(sim["ca"]), n_ca, len(sim["skipped"]),
                 sum(1 for c in sim["clk"] if not c["open"]), len(sim["clk"])), "",
             "## Model and assumptions", "",
             "- Line parameters per layer from `gen_pcb.STACKUP` (IPC-2141 impedance, dielectric weighted er_eff):"]
    for lay, m in _MODELS.items():
        lines.append(f"  - {lay}: {m['kind']}, Z0 {m['z0']:.1f} ohm, er_eff {m['er_eff']:.2f}, {m['ps_per_mm']:.2f} ps/mm")
    lines += [
        "- DRAM load per node: CI of the 4H 3DS stack at the speed bin (Micron 3DS datasheet Table 17, line 1475:",
        "  0.70 pF at 2666, 0.60 pF at 2933, 0.55 pF at 3200) plus the package capacitance (Table 16, line 1408 for",
        "  ADD/CMD 0.74 pF, line 1404 for CTRL 0.70 pF; the CI row is for the monolithic die with the package",
        "  de-embedded, so the two add) plus 0.15 pF ball and pad. 0.3 pF per via. No CA ODT.",
        "- Clock load: CCK 0.7 pF (line 1469) plus package 0.7 pF plus 0.15 pF.",
        "- Terminations: CA 28.7 ohm to VTT 0.6 V at pad 1 of the resistor; clock 82 ohm across P/N, modelled as 41 ohm per leg to the",
        "  odd-mode virtual ground.",
        "- Driver: 34 ohm, 150 ps edge (20 to 80 %), 1.2 V swing, 20 ps of package line, no host trace. Neither the JESD82-31A.01",
        "  text nor the Renesas 4RCD0232K sheet gives an output impedance, so these are assumptions.",
        "- These are 1N eyes: one bit per clock. Chains that fail here cannot run at one command per clock,",
        "  see [overclocking.md](overclocking.md) for the 2N windows and for crosstalk, which is not part of these eyes.",
        "- AC level: 100 mV (2666), 90 mV (2933, 3200). Pass: eye height >= 2 x AC and width >= 0.5 UI at that height.",
        "  This is a worst case peak distortion screen without jitter or crosstalk.",
        "- Clock: pass if the differential amplitude reaches 180 mV, VIHdiff(AC), and stays above it for tDVAC = 120 ps.", "",
        "## Command/address eyes (worst per family)", "",
        "| Family | Rate | Chains | Worst eye height | Worst chain | Min width at 2 x AC | Widest-loss chain | Loaded Z (min to max) | Chains passing |",
        "|---|---|---|---|---|---|---|---|---|"]
    for fam, rate, d in tab:
        if d is None:
            lines.append(f"| {fam} | {rate} | 0 | n/a | none complete | n/a | | | |")
            continue
        lines.append(f"| {fam} | {rate} | {d['n']} | {d['h'] * 1000:.0f} mV | {d['h_chain']} | {d['w']:.2f} UI | "
                     f"{d['w_chain']} | {d['zl_min']:.1f} to {d['zl_max']:.1f} ohm | {d['h_pass']} / {d['n']} |")
    zs = [r["z_unloaded"] for r in sim["ca"]]
    lines += ["", "Loaded line impedance against the 28.7 ohm termination (the routed runs with every DRAM input and via spread",
              "over the chain): unloaded Z0 %s ohm." % (f"{min(zs):.1f} to {max(zs):.1f}" if zs else "n/a"), ""]
    lines += ["## Clock pairs", "", "| Clock | Rate | Worst differential amplitude | Min share of half period above 180 mV | Worst DRAM | Verdict |",
              "|---|---|---|---|---|---|"]
    for c in sim["clk"]:
        if c["open"]:
            lines.append(f"| {c['clock']} | | open (skipped) | | | |")
            continue
        for rate, v in c["rates"].items():
            ok = v["amp_min"] >= CK_THRESHOLD and v["frac_min"] / RATES[rate]["ca"] >= T_DVAC
            lines.append(f"| {c['clock']} | {rate} | {v['amp_min'] * 1000:.0f} mV | {v['frac_min']:.2f} | "
                         f"{v['worst_dram']} | {'pass' if ok else 'FAIL'} |")
    a = extra["alert"]
    lines += ["", "## DRAM_ALERT_n and QRST_n", "",
              f"DRAM_ALERT_n: open drain, 1k pull-up to VDD, no eye. Wired-OR of {a['n_inputs']} DRAM inputs "
              f"(1.5 pF each, line 1484) and the line capacitance: C = {a['c_total_pf']:.0f} pF, tau = {a['tau_ns']:.0f} ns, "
              f"10 to 90 % rise {a['t_rise_10_90_ns']:.0f} ns ({a['open']} of {a['chains']} chains open).", ""]
    for r in extra["qrst"]:
        lines.append(f"QRST_n/{r['side']}: copper {r['r_copper_ohm']:.1f} ohm, leakage {r['i_leak_uA']:.0f} uA (2 uA per input, "
                     f"assumed), far end high {r['v_high_far']:.4f} V, low {r['v_low_far'] * 1000:.2f} mV, "
                     f"{'complete' if r['complete'] else 'chain open'}, DC check {'pass' if r['pass'] else 'FAIL'}.")
    lines += ["", "## Chains skipped as open", ""]
    if sim["skipped"]:
        lines.append(f"{len(sim['skipped'])} CA chains skipped: " + ", ".join(
            f"{n}/{s} ({k} open)" for n, s, k in sim["skipped"]))
    else:
        lines.append("none")
    with open(os.path.join(out, "si-flyby.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    with open(os.path.join(out, "si-flyby.json"), "w") as f:
        json.dump({"table": [{"family": a_, "rate": b_, **(c_ or {})} for a_, b_, c_ in tab],
                   "ca": sim["ca"], "clk": sim["clk"], "skipped": sim["skipped"],
                   "alert": extra["alert"], "qrst": extra["qrst"],
                   "layers": {k: {kk: vv for kk, vv in v.items()} for k, v in _MODELS.items()}},
                  f, default=float)
    print("\n".join(lines[:60]))


if __name__ == "__main__":
    main()
