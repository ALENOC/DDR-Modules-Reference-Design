"""Generate the fly-by eye, CA-to-CK0 skew and KiSI DQS skew plots as SVG.

Usage: si_figures.py [SECTIONS_JSON] [OUT_DIR]
"""

import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
import si_flyby as S  # noqa: E402

FB = S.FB
FONT = "font-family=\"Helvetica, Arial, sans-serif\""
LAYER_COLOUR = {"In2.Cu": "#1f77b4", "In4.Cu": "#ff7f0e", "In5.Cu": "#2ca02c"}
RATES = {1.333e9: "DDR4-2666", 1.6e9: "DDR4-3200"}


class Svg:
    """Minimal SVG writer with a data to pixel mapping for one plot area."""

    def __init__(self, w, h, box, xr, yr):
        self.w, self.h = w, h
        self.x0, self.y0, self.x1, self.y1 = box
        self.xr, self.yr = xr, yr
        x0, y0, x1, y1 = box
        self.out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
                    f'viewBox="0 0 {w} {h}">',
                    f'<defs><clipPath id="plot"><rect x="{x0}" y="{y0}" width="{x1 - x0}" '
                    f'height="{y1 - y0}"/></clipPath></defs>',
                    f'<rect width="{w}" height="{h}" fill="#ffffff"/>']

    def seg(self, a, b, colour, width=1.0, dash=None):
        """Straight line in pixels (a path: some SVG rasterisers ignore the
        stroke of a line element)."""
        extra = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<path d="M{a[0]:.1f} {a[1]:.1f} L{b[0]:.1f} {b[1]:.1f}" fill="none" '
                 f'stroke="{colour}" stroke-width="{width}"{extra}/>')

    def px(self, x, y):
        fx = (x - self.xr[0]) / (self.xr[1] - self.xr[0])
        fy = (y - self.yr[0]) / (self.yr[1] - self.yr[0])
        return self.x0 + fx * (self.x1 - self.x0), self.y1 - fy * (self.y1 - self.y0)

    def add(self, s):
        self.out.append(s)

    def text(self, x, y, s, size=13, anchor="middle", colour="#222222", weight="normal"):
        self.add(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}" '
                 f'font-weight="{weight}" fill="{colour}" {FONT}>{s}</text>')

    def line(self, pts, colour, width=1.0, opacity=1.0, dash=None):
        d = " ".join(f"{a:.1f},{b:.1f}" for a, b in (self.px(x, y) for x, y in pts))
        extra = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<polyline points="{d}" fill="none" stroke="{colour}" stroke-width="{width}" '
                 f'stroke-opacity="{opacity}" clip-path="url(#plot)"{extra}/>')

    def polygon(self, pts, fill, opacity, stroke=None):
        d = " ".join(f"{a:.1f},{b:.1f}" for a, b in (self.px(x, y) for x, y in pts))
        s = f' stroke="{stroke}" stroke-width="1.2"' if stroke else ' stroke="none"'
        self.add(f'<polygon points="{d}" fill="{fill}" fill-opacity="{opacity}" clip-path="url(#plot)"{s}/>')

    def axes(self, xticks, yticks, xlabel, ylabel, title):
        for v, lab in yticks:
            _, y = self.px(self.xr[0], v)
            self.seg((self.x0, y), (self.x1, y), "#e3e3e3")
            self.text(self.x0 - 8, y + 4, lab, size=12, anchor="end")
        for v, lab in xticks:
            x, _ = self.px(v, self.yr[0])
            self.seg((x, self.y0), (x, self.y1), "#e3e3e3")
            self.text(x, self.y1 + 18, lab, size=12)
        self.add(f'<rect x="{self.x0}" y="{self.y0}" width="{self.x1 - self.x0}" '
                 f'height="{self.y1 - self.y0}" fill="none" stroke="#555555" stroke-width="1"/>')
        self.text((self.x0 + self.x1) / 2, self.h - 10, xlabel)
        ym = (self.y0 + self.y1) / 2
        self.add(f'<text x="18" y="{ym:.1f}" font-size="13" text-anchor="middle" fill="#222222" '
                 f'transform="rotate(-90 18 {ym:.1f})" {FONT}>{ylabel}</text>')
        self.text(self.w / 2, 22, title, size=15, weight="bold")

    def legend(self, x, y, items):
        """items: (kind, colour, label) with kind line, dash, box (shaded) or bar
        (solid)."""
        self.add(f'<rect x="{x - 6}" y="{y - 14}" width="{max(len(lab) for _, _, lab in items) * 7 + 44}" '
                 f'height="{18 * len(items) + 6}" fill="#ffffff" fill-opacity="0.85" stroke="#cccccc"/>')
        for i, (kind, colour, label) in enumerate(items):
            yy = y + 18 * i
            if kind in ("box", "bar"):
                op = "0.35" if kind == "box" else "1"
                self.add(f'<rect x="{x}" y="{yy - 9}" width="22" height="11" fill="{colour}" '
                         f'fill-opacity="{op}" stroke="{colour}"/>')
            else:
                self.seg((x, yy - 4), (x + 22, yy - 4), colour, 2, "6 4" if kind == "dash" else None)
            self.text(x + 30, yy, label, size=12, anchor="start")

    def save(self, path):
        with open(path, "w") as f:
            f.write("\n".join(self.out + ["</svg>"]) + "\n")


def chains(data):
    out = {}
    for net, secs in sorted(data["nets"].items()):
        ks = sorted(int(k) for k in secs)
        if any(secs[str(k)] is None for k in ks):
            continue
        out[net] = [secs[str(k)] for k in ks]
    return out


def hop_layer(sections):
    runs = [r for r in sections[3] if r[0] != "via"]
    return max(runs, key=lambda r: r[1])[0] if runs else "?"


def prbs7(n):
    state, bits = 0x7F, []
    for _ in range(n):
        b = ((state >> 6) ^ (state >> 5)) & 1
        state = ((state << 1) | b) & 0x7F
        bits.append(b)
    return bits


def eye_figure(data, rate, path):
    drv = FB.Driver()
    labels = data["order"][1:-1]
    worst = None
    for net, sections in chains(data).items():
        if net not in D.CA_TERMINATED:
            continue
        fb = FB.FlyBy(sections=sections, layers=S.LAYERS, stubs=S.stubs_of(data, net))
        res, spu = FB.eyes(fb, drv, rate)
        for k in range(1, len(res) - 1):
            if worst is None or res[k][0] < worst[0]:
                worst = (res[k][0], net, k, fb)
    h_worst, net, k, fb = worst
    t, p, ui = FB.pulse_responses(fb, drv, rate)
    dt = t[1] - t[0]
    spu = int(round(ui / dt))
    pk = p[k]
    hi, lo = FB.dc_levels(fb, drv)
    vref = fb.v_tt
    ac = S.AC_MV[rate] / 1000
    # eye centre: midpoint of the eye opening over a full +-1 UI search around i_peak
    i_peak = int(np.argmax(pk))

    def bounds(i0):
        if not (0 <= i0 < len(pk)):
            return lo, hi
        isi = np.array([pk[i0 + m * spu] for m in range(-40, 41)
                        if m and 0 <= i0 + m * spu < len(pk)])
        return lo + pk[i0] + isi[isi < 0].sum(), lo + isi[isi > 0].sum()
    wide_offs = list(range(-spu, spu + 1))
    ab = [bounds(i_peak + o) for o in wide_offs]
    hs = [a - b for a, b in ab]
    ac_offs = [o for o, h in zip(wide_offs, hs) if h >= 2 * ac]
    open_offs = [o for o, h in zip(wide_offs, hs) if h > 0]
    if ac_offs:
        center_off = int(round(0.5 * (ac_offs[0] + ac_offs[-1])))
    elif open_offs:
        center_off = int(round(0.5 * (open_offs[0] + open_offs[-1])))
    else:
        center_off = wide_offs[int(np.argmax(hs))]
    i_c = i_peak + center_off
    # PRBS7 waveform, three periods; the middle one is folded on two UIs
    bits = prbs7(127) * 3
    u = np.zeros(len(bits) * spu)
    u[::spu] = bits
    w = lo + np.convolve(u, pk)[:len(u)]
    ui_ps = ui * 1e12
    g = Svg(760, 440, (70, 40, 740, 395), (-ui_ps, ui_ps), (0.0, 1.2))
    g.axes([(x * ui_ps, f"{x:g}") for x in np.arange(-1, 1.01, 0.25)],
           [(v, f"{v:.1f}") for v in np.arange(0, 1.21, 0.2)],
           f"time from the eye centre (UI, 1 UI = {ui_ps:.0f} ps)", "voltage at the DRAM ball (V)",
           f"{net} at {labels[k - 1]}, {RATES[rate]}: PRBS7 and worst case eye")
    tt = (np.arange(-spu, spu + 1) * dt * 1e12)
    for m in range(127, 254):
        i0 = m * spu + i_c
        g.line(list(zip(tt, w[i0 - spu:i0 + spu + 1])), "#1f6fb2", 0.8, 0.22)
    vals = [(o * dt * 1e12, *bounds(i_c + o)) for o in range(-spu // 2, spu // 2 + 1)]
    idx = [j for j, (_, a, b) in enumerate(vals) if a > b]
    if idx:
        up = [(vals[j][0], vals[j][1]) for j in idx]
        dn = [(vals[j][0], vals[j][2]) for j in idx]
        if idx[0] > 0:
            x0, a0, b0 = vals[idx[0] - 1]
            x1, a1, b1 = vals[idx[0]]
            h0, h1 = a0 - b0, a1 - b1
            f = -h0 / (h1 - h0)
            up.insert(0, (x0 + f * (x1 - x0), a0 + f * (a1 - a0)))
        if idx[-1] < len(vals) - 1:
            x0, a0, b0 = vals[idx[-1]]
            x1, a1, b1 = vals[idx[-1] + 1]
            h0, h1 = a0 - b0, a1 - b1
            f = h0 / (h0 - h1)
            up.append((x0 + f * (x1 - x0), a0 + f * (a1 - a0)))
        g.polygon(up + dn[::-1], "#2ca02c", 0.30, "#2ca02c")
    half = 0.25 * ui_ps
    g.polygon([(-half, vref - ac), (half, vref - ac), (half, vref + ac), (-half, vref + ac)],
              "#d62728", 0.08, "#d62728")
    g.line([(-ui_ps, vref), (ui_ps, vref)], "#555555", 1.0, 0.8, "4 4")
    g.legend(84, 62, [("line", "#1f6fb2", "PRBS7 traces"),
                      ("box", "#2ca02c", f"worst case opening ({h_worst * 1000:.0f} mV)"),
                      ("box", "#d62728", f"screen: 2 x AC{S.AC_MV[rate]} by 0.5 UI"),
                      ("dash", "#555555", f"VREFCA {vref:.2f} V")])
    g.save(path)
    return net, labels[k - 1], h_worst


def ca_skew_figure(data, rate, path):
    drv = FB.Driver()
    ch = chains(data)
    ck = [FB.arrivals(FB.FlyBy(sections=ch[n], layers=S.LAYERS, r_term=S.CK_RTERM,
                               stubs=S.stubs_of(data, n)), drv, rate) for n in ("CK0_P", "CK0_N")]
    t_ck = [(a + b) / 2 for a, b in zip(*ck)]
    rows = {}
    for net, sections in ch.items():
        if net not in D.CA_TERMINATED:
            continue
        t = FB.arrivals(FB.FlyBy(sections=sections, layers=S.LAYERS, stubs=S.stubs_of(data, net)), drv, rate)
        rows[net] = (hop_layer(sections), [(t[k] - t_ck[k]) * 1e12 for k in range(1, len(t) - 1)])
    labels = data["order"][1:-1]
    top = max(10.0, math.ceil(max(abs(x) for _, r in rows.values() for x in r) / 5 + 0.5) * 5)
    g = Svg(760, 420, (70, 40, 600, 375), (-0.4, len(labels) - 0.6), (-top, top))
    g.axes([(i, lab) for i, lab in enumerate(labels)],
           [(v, f"{v:+.0f}" if v else "0") for v in np.linspace(-top, top, 9)],
           "DRAM (fly-by order)", "CA minus CK0 arrival (ps)",
           f"Loaded CA to CK0 arrival skew, {RATES[rate]} edge")
    g.line([(-0.4, 0), (len(labels) - 0.6, 0)], "#555555", 1.0, 0.8)
    for net, (layer, r) in sorted(rows.items()):
        g.line(list(enumerate(r)), LAYER_COLOUR.get(layer, "#7f7f7f"), 1.4, 0.75)
    count = {L: sum(1 for la, _ in rows.values() if la == L) for L in LAYER_COLOUR}
    g.legend(615, 70, [("line", c, f"{L[:3]}: {count[L]} nets") for L, c in LAYER_COLOUR.items() if count[L]])
    g.text(615, 150, "CK0 on In2", size=12, anchor="start")
    g.save(path)
    worst = max(((abs(x), net, labels[i], x) for net, (_, r) in rows.items() for i, x in enumerate(r)))
    return worst[1], worst[2], worst[3]


def dqs_figure(si_dir, path):
    check = os.path.join(si_dir, "current-check.json")
    if not os.path.isfile(check):
        return None
    with open(check) as f:
        rows = json.load(f)["rows"]
    pairs = sorted((row["lane"].rsplit("_", 1)[0], abs(c["value"]), c["hi"])
                   for row in rows if row["class"] == "DDR_STROBE"
                   for c in row["criteria"] if c["key"] == "skew" and c["value"] is not None)
    if not pairs:
        return None
    values = [value for _, value, _ in pairs]
    limit = min(hi for _, _, hi in pairs)
    top = max(0.5, math.ceil(max(values) * 2 + 0.5) / 2)
    g = Svg(760, 400, (70, 55, 735, 355), (-0.6, len(pairs) - 0.4), (0, top))
    g.axes([(i, name) for i, (name, _, _) in enumerate(pairs)],
           [(v, f"{v:g}") for v in np.linspace(0, top, 7)],
           "DQS pair", "absolute skew between P and N (ps)", "DQS intra-pair skew, KiSI lane check")
    g.text(380, 42, f"KiSI limit {limit:.2f} ps", size=12)
    for i, (_, value, _) in enumerate(pairs):
        x0, y0 = g.px(i - 0.26, value)
        x1, y1 = g.px(i + 0.26, 0)
        g.add(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{x1 - x0:.1f}" height="{y1 - y0:.1f}" '
              f'fill="#1f77b4"/>')
        g.text((x0 + x1) / 2, y0 - 7, f"{value:.2f}", size=12)
    if limit <= top:
        g.line([(-0.6, limit), (len(pairs) - 0.4, limit)], "#d62728", 1.4, 0.9, "6 4")
    g.save(path)
    return min(values), max(values)


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(S.DOCS, "flyby-sections.json")
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(S.DOCS, "images")
    os.makedirs(out, exist_ok=True)
    data = json.load(open(src))
    for rate, name in ((1.333e9, "si-eye-2666.svg"), (1.6e9, "si-eye-3200.svg")):
        net, at, h = eye_figure(data, rate, os.path.join(out, name))
        print(f"{name}: {net} at {at}, worst case eye {h * 1000:.0f} mV")
    for rate, name in ((1.333e9, "si-ca-skew.svg"), (1.6e9, "si-ca-skew-3200.svg")):
        net, at, x = ca_skew_figure(data, rate, os.path.join(out, name))
        print(f"{name}: largest {x:+.1f} ps ({net} at {at})")
    r = dqs_figure(os.path.join(S.DOCS, "si"), os.path.join(out, "si-dqs-skew.svg"))
    print("si-dqs-skew.svg: " + ("no KiSI check results" if r is None else f"current {r[0]:.2f} to {r[1]:.2f} ps"))


if __name__ == "__main__":
    main()
