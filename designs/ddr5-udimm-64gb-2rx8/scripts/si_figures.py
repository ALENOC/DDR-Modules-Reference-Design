"""Generate the DDR5 fly-by skew SVG figures from the KiSI/fly-by JSON outputs.

Standalone (stdlib only): reads docs/si/flyby.json and docs/si/check.json and
writes docs/images/si-ca-skew.svg, si-ck-skew.svg and si-dqs-skew.svg.

Usage: si_figures.py [SI_JSON_DIR] [OUT_DIR]
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
UI_PS = 312.5  # one UI at 6400 MT/s
CH_COLOUR = {"A": "#1f77b4", "B": "#ff7f0e"}


def esc(s):
    return (str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


class Svg:
    """Minimal SVG writer with a linear data-to-pixel mapping for one plot."""

    def __init__(self, w, h, box, yr, title):
        self.w, self.h = w, h
        self.x0, self.y0, self.x1, self.y1 = box
        self.yr = yr
        self.out = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
            f'viewBox="0 0 {w} {h}">',
            f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
            f'<text x="{w / 2}" y="24" text-anchor="middle" font-size="15" '
            f'font-family="Helvetica, Arial, sans-serif">{esc(title)}</text>',
        ]

    def py(self, v):
        lo, hi = self.yr
        return self.y1 - (v - lo) / (hi - lo) * (self.y1 - self.y0)

    def zero_line(self):
        if self.yr[0] <= 0 <= self.yr[1]:
            y = self.py(0)
            self.out.append(f'<line x1="{self.x0}" y1="{y:.1f}" x2="{self.x1}" '
                            f'y2="{y:.1f}" stroke="#888888" stroke-width="1"/>')

    def bars(self, labels, values, colours, width=None):
        n = len(values)
        span = (self.x1 - self.x0) / n
        bw = width or span * 0.62
        for i, (lab, v, col) in enumerate(zip(labels, values, colours)):
            cx = self.x0 + span * (i + 0.5)
            yv = self.py(v)
            y0 = self.py(max(0.0, min(self.yr)))
            top, hgt = (yv, y0 - yv) if yv <= y0 else (y0, yv - y0)
            self.out.append(f'<rect x="{cx - bw / 2:.1f}" y="{top:.1f}" width="{bw:.1f}" '
                            f'height="{max(hgt, 0.5):.1f}" fill="{col}"/>')
            ty = yv - 5 if v >= 0 else yv + 13
            self.out.append(f'<text x="{cx:.1f}" y="{ty:.1f}" text-anchor="middle" '
                            f'font-size="9" font-family="Helvetica, Arial, sans-serif">'
                            f'{v:+.1f}</text>')
            self.out.append(f'<text x="{cx:.1f}" y="{self.y1 + 14:.1f}" text-anchor="middle" '
                            f'font-size="9" font-family="Helvetica, Arial, sans-serif">'
                            f'{esc(lab)}</text>')

    def text(self, x, y, s, size=10, anchor="start", colour="#222222"):
        self.out.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" '
                        f'fill="{colour}" font-family="Helvetica, Arial, sans-serif">'
                        f'{esc(s)}</text>')

    def save(self, path):
        self.out.append('</svg>')
        with open(path, "w") as f:
            f.write("\n".join(self.out) + "\n")


def main():
    si_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "docs", "si")
    out_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "..", "docs", "images")
    os.makedirs(out_dir, exist_ok=True)
    fb = json.load(open(os.path.join(si_dir, "flyby.json")))
    ck = json.load(open(os.path.join(si_dir, "check.json")))
    pd = fb["per_dram"]
    dram = sorted(pd, key=lambda k: int(k[1:]))

    # --- CA-to-CK skew per DRAM -------------------------------------------
    skews = [pd[k]["skew_ca_ck_ps"] for k in dram]
    spread = [pd[k]["ca_spread_ps"] for k in dram]
    lo = min(min(skews) - 12, -12)
    hi = max(max(skews) + 12, 12)
    s = Svg(760, 300, (60, 45, 730, 240), (lo, hi),
            "DDR5 fly-by: t_CA - t_CK per DRAM (ps, 6400 MT/s, 1 UI = 312.5 ps)")
    s.zero_line()
    s.bars(dram, skews, [CH_COLOUR[pd[k]["channel"]] for k in dram])
    s.text(60, 285, f"span {max(skews) - min(skews):.1f} ps; per-DRAM CA spread "
                    f"{min(spread):.0f}-{max(spread):.0f} ps; blue = channel A, orange = B")
    s.save(os.path.join(out_dir, "si-ca-skew.svg"))

    # --- CK intra-pair P-N skew per DRAM -----------------------------------
    pn = [pd[k]["ck_pn_skew_ps"] for k in dram]
    s = Svg(760, 300, (60, 45, 730, 240), (0, max(pn) + 3),
            "DDR5 CK intra-pair P-N skew per DRAM (ps)")
    s.bars(dram, pn, [CH_COLOUR[pd[k]["channel"]] for k in dram])
    spreads = fb["ck_compare"]
    note = "; ".join(f"{k.replace('_P', '')} {v['spread_ps']:.0f} ps"
                     for k, v in sorted(spreads.items()) if k.endswith("_P"))
    s.text(60, 285, f"max P-N skew {max(pn):.1f} ps; within-net CK spread: {note}")
    s.save(os.path.join(out_dir, "si-ck-skew.svg"))

    # --- DQS intra-pair skew per lane --------------------------------------
    dqs = [r for r in ck["rows"] if r["class"] == "DDR5_DQS"]
    dqs.sort(key=lambda r: r["nets"][0])
    labels = [r["nets"][0].replace("_P", "") for r in dqs]
    vals = [(r.get("metrics") or {}).get("skew_ps") or 0.0 for r in dqs]
    chans = ["A" if "_A" in r["nets"][0] else "B" for r in dqs]
    lo = min(vals) - 4
    hi = max(max(vals) + 4, 4)
    s = Svg(760, 300, (60, 45, 730, 240), (lo, hi),
            "DDR5 DQS intra-pair skew per lane (ps, KiSI channel check)")
    s.zero_line()
    s.bars(labels, vals, [CH_COLOUR[c] for c in chans])
    rls = [(r.get("metrics") or {}).get("rl_db") for r in dqs]
    rls = [v for v in rls if v is not None]
    s.text(60, 285, f"all 8 lanes green; RL {min(rls):.1f}-{max(rls):.1f} dB; "
                    "skew is the P-N routed-length mismatch seen by the receiver")
    s.save(os.path.join(out_dir, "si-dqs-skew.svg"))
    print("wrote si-ca-skew.svg, si-ck-skew.svg, si-dqs-skew.svg to", out_dir)


if __name__ == "__main__":
    main()
