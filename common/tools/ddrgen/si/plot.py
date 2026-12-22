"""Small SVG charts for the signal integrity reports (standard library only)."""
import os

FONT = 'font-family="Helvetica, Arial, sans-serif"'


def esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


class Plot:
    def __init__(self, title, xr, yr, xlabel, ylabel, xticks, yticks, w=760, h=440):
        self.w, self.h, self.xr, self.yr = w, h, xr, yr
        self.x0, self.y0, self.x1, self.y1 = 72, 44, w - 20, h - 50
        self.o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
                  f'<defs><clipPath id="p"><rect x="{self.x0}" y="{self.y0}" width="{self.x1 - self.x0}" '
                  f'height="{self.y1 - self.y0}"/></clipPath></defs>',
                  f'<rect width="{w}" height="{h}" fill="#ffffff"/>']
        self.text(w / 2, 24, title, 15, "middle", bold=True)
        for v, lab in xticks:
            x, _ = self.at(v, yr[0])
            self.o.append(f'<polyline points="{x:.1f},{self.y0} {x:.1f},{self.y1}" fill="none" stroke-opacity="1.0" stroke="#e2e2e2" stroke-width="1"/>')
            self.text(x, self.y1 + 17, lab, 12, "middle")
        for v, lab in yticks:
            _, y = self.at(xr[0], v)
            self.o.append(f'<polyline points="{self.x0},{y:.1f} {self.x1},{y:.1f}" fill="none" stroke-opacity="1.0" stroke="#e2e2e2" stroke-width="1"/>')
            self.text(self.x0 - 7, y + 4, lab, 12, "end")
        self.o.append(f'<rect x="{self.x0}" y="{self.y0}" width="{self.x1 - self.x0}" '
                      f'height="{self.y1 - self.y0}" fill="none" stroke="#555"/>')
        self.text((self.x0 + self.x1) / 2, h - 12, xlabel, 13, "middle")
        ym = (self.y0 + self.y1) / 2
        self.o.append(f'<text x="18" y="{ym:.1f}" font-size="13" text-anchor="middle" fill="#222" '
                      f'transform="rotate(-90 18 {ym:.1f})" {FONT}>{esc(ylabel)}</text>')

    def at(self, x, y):
        return (self.x0 + (x - self.xr[0]) / (self.xr[1] - self.xr[0]) * (self.x1 - self.x0),
                self.y1 - (y - self.yr[0]) / (self.yr[1] - self.yr[0]) * (self.y1 - self.y0))

    def text(self, x, y, s, size=12, anchor="start", col="#222", bold=False):
        b = ' font-weight="bold"' if bold else ""
        self.o.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}"{b} '
                      f'fill="{col}" {FONT}>{esc(s)}</text>')

    def _pts(self, pts):
        return " ".join("%.1f,%.1f" % self.at(*p) for p in pts)

    def line(self, pts, col, width=2.0, alpha=1.0, dash=None, dots=False):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.o.append(f'<polyline points="{self._pts(pts)}" fill="none" stroke="{col}" stroke-width="{width}" '
                      f'stroke-opacity="{alpha}"{d} clip-path="url(#p)"/>')
        if dots:
            for q in pts:
                x, y = self.at(*q)
                self.o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.3" fill="{col}" clip-path="url(#p)"/>')

    def area(self, pts, col, alpha):
        self.o.append(f'<polygon points="{self._pts(pts)}" fill="{col}" fill-opacity="{alpha}" stroke="{col}" '
                      f'clip-path="url(#p)"/>')

    def legend(self, items, x=None, y=None):
        x = self.x0 + 12 if x is None else x
        y = self.y0 + 18 if y is None else y
        w = 40 + max(len(t) for _c, t, _d in items) * 6.3
        self.o.append(f'<rect x="{x - 6}" y="{y - 13}" width="{w:.0f}" height="{17 * len(items) + 6}" '
                      f'fill="#fff" fill-opacity="0.9" stroke="#ccc"/>')
        for i, (col, t, dash) in enumerate(items):
            d = f' stroke-dasharray="{dash}"' if dash else ""
            self.o.append(f'<polyline points="{x},{y - 4 + 17 * i} {x + 24},{y - 4 + 17 * i}" fill="none" stroke-opacity="1.0" stroke="{col}" stroke-width="2.6"{d}/>')
            self.text(x + 30, y + 17 * i, t, 11.5)

    def save(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write("\n".join(self.o + ["</svg>"]) + "\n")


def eye_plot(path, title, p, dt, ui, eye, mask_v, mask_ui, legend, ylabel="voltage around Vref (V)"):
    """PRBS7 traces, the worst case opening and the receiver mask, centred on the eye."""
    import numpy as np
    from . import nettree as T
    height, _w, x, h, _win = eye
    v, spu = T.prbs(p, dt, ui)
    # centre of the opening above the mask, else the best phase
    ok = np.where(h >= mask_v)[0]
    xc = 0.5 * (x[ok[0]] + x[ok[-1]]) if len(ok) else x[int(np.argmax(h))]
    ic = int(round((int(np.argmax(p)) * dt / ui + xc) * spu))
    seg = [v[127 * spu + ic + k * spu - spu // 1: 127 * spu + ic + k * spu + spu + 1] for k in range(100)]
    seg = [s for s in seg if len(s) == 2 * spu + 1]
    mid = 0.5 * (max(s.max() for s in seg) + min(s.min() for s in seg))
    amp = max(0.12, 1.12 * max(abs(np.concatenate(seg) - mid)))
    top = 1.35 * amp            # room for the legend above the traces
    step = 0.05 if amp < 0.3 else 0.1 if amp < 0.6 else 0.2
    n = int(amp / step)
    ps = ui * 1e12
    g = Plot(title, (-1, 1), (-amp, top), f"time from the eye centre (UI, 1 UI = {ps:.0f} ps)", ylabel,
             [(a, f"{a:g}") for a in np.arange(-1, 1.01, 0.25)],
             [(k * step, f"{k * step:.2f}") for k in range(-n, int(top / step) + 1)])
    tt = np.arange(-spu, spu + 1) / spu
    for s in seg:
        g.line(list(zip(tt, s - mid)), "#1f6fb2", 0.8, 0.25)
    op = [(a - xc, b) for a, b in zip(x, h) if b > 0 and abs(a - xc) <= 0.5]
    if op:
        g.area([(a, b / 2) for a, b in op] + [(a, -b / 2) for a, b in reversed(op)], "#2ca02c", 0.25)
    g.area([(-mask_ui / 2, -mask_v / 2), (mask_ui / 2, -mask_v / 2), (mask_ui / 2, mask_v / 2),
            (-mask_ui / 2, mask_v / 2)], "#d62728", 0.45)
    g.legend([("#1f6fb2", legend, None), ("#2ca02c", f"worst case opening ({height * 1000:.0f} mV)", None),
              ("#d62728", f"receiver mask ({mask_v * 1000:.0f} mV, {mask_ui:g} UI)", None)])
    g.save(path)
