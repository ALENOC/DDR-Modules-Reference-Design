"""Supply impedance and supply noise at every DRAM, with the plane and every capacitor at its place.

The rail plane and the ground planes next to it are a grid of cells: resistance and inductance per square between the
cells, capacitance to ground in each cell. A capacitor is C, ESR and L (body plus pads and vias) at its own position,
the source is R and L at the contacts or at the inductor of the regulator. The DRAMs draw a current step together; the
result is the voltage at each of them. Capacitance on the die and in the package is left out, which makes the values
above about 50 MHz worse than on a module."""
import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

MU0, E0, RHO = 4e-7 * math.pi, 8.854e-12, 2.02e-8
# value (and case where it matters): capacitance under bias, ESR, inductance of body, pads and vias
CAP = {"100n": (80e-9, 0.015, 0.35e-9 + 0.45e-9), "1u": (0.65e-6, 0.008, 0.40e-9 + 0.48e-9), "4.7u": (2.5e-6, 0.006, 0.60e-9 + 0.60e-9),
       "10u": (5.5e-6, 0.004, 0.60e-9 + 0.65e-9), "22u 0402": (8e-6, 0.005, 0.40e-9 + 0.48e-9), "10u 0402": (4e-6, 0.006, 0.40e-9 + 0.48e-9), "22u": (9e-6, 0.004, 0.75e-9 + 0.70e-9), "47u": (20e-6, 0.004, 0.75e-9 + 0.70e-9)}


class Rail:
    """gaps: dielectric in mm to the ground plane above and below. feed: [(x, y)] in mm, r and l of the whole source."""

    def __init__(self, box, copper_mm, gaps, er, caps, feed, r, l, pitch=1.5):
        x0, y0, x1, y1 = box
        self.p, self.x0, self.y0 = pitch, x0, y0
        self.nx, self.ny = int((x1 - x0) / pitch) + 1, int((y1 - y0) / pitch) + 1
        self.ls = MU0 / sum(1000.0 / g for g in gaps)
        self.rs = RHO / (copper_mm * 1e-3) + RHO / (len(gaps) * copper_mm * 1e-3)
        self.cc = E0 * er * (pitch * 1e-3) ** 2 * sum(1000.0 / g for g in gaps)
        self.caps, self.feed, self.r, self.l = caps, feed, r, l

    def at(self, x, y):
        i = min(self.nx - 1, max(0, int(round((x - self.x0) / self.p))))
        j = min(self.ny - 1, max(0, int(round((y - self.y0) / self.p))))
        return j * self.nx + i

    def volts(self, f, loads):
        """[freq, load] volt per ampere of the total step, every load drawing the same share."""
        n = self.nx * self.ny
        idx = np.arange(n).reshape(self.ny, self.nx)
        a = np.concatenate((idx[:, :-1].ravel(), idx[:-1].ravel()))
        b = np.concatenate((idx[:, 1:].ravel(), idx[1:].ravel()))
        nodes = [self.at(*q) for q in loads]
        rhs = np.zeros(n, complex)
        for k in nodes:
            rhs[k] += 1.0 / len(nodes)
        out = np.zeros((len(f), len(nodes)), complex)
        for m, fr in enumerate(f):
            w = 2 * math.pi * fr
            skin = math.sqrt(1 + fr / 15e6)
            y = np.full(len(a), 1.0 / (self.rs * skin + 1j * w * self.ls))
            d = np.full(n, 1j * w * self.cc)
            for x, yy, value in self.caps:
                c, esr, l = CAP[value]
                d[self.at(x, yy)] += 1.0 / (esr + 1j * (w * l - 1.0 / (w * c)))
            for q in self.feed:
                d[self.at(*q)] += 1.0 / (len(self.feed) * (self.r + 1j * w * self.l))
            np.add.at(d, a, y)
            np.add.at(d, b, y)
            A = coo_matrix((np.concatenate((d, -y, -y)), (np.concatenate((np.arange(n), a, b)), np.concatenate((np.arange(n), b, a)))), shape=(n, n)).tocsc()
            out[m] = splu(A).solve(rhs)[nodes]
        return out


def droop(f, z, amp, rise):
    """Largest dip in V of each load after a step of `amp` with the given rise time (s), from the impedance z[f, load]."""
    fmax, n = 400e6, 2 ** 15
    g = np.linspace(0, fmax, n)
    lf = np.log10(np.maximum(g, f[0]))
    H = np.array([np.interp(lf, np.log10(f), z[:, k].real) + 1j * np.interp(lf, np.log10(f), z[:, k].imag) for k in range(z.shape[1])])
    H[:, 0] = H[:, 0].real
    t = np.arange(2 * (n - 1)) / (2 * fmax)
    T = t[-1]
    up = np.clip(t / rise, 0, 1) - np.clip((t - T / 2) / rise, 0, 1)
    v = np.fft.irfft(np.fft.rfft(amp * up) * H, len(t))
    return v[:, :len(t) // 2].max(axis=1)


def parts(board, rail, refs):
    """Capacitors of the rail [(x, y, value)], loads [(x, y)] with their references, contacts [(x, y)]."""
    caps, loads, names, pins = [], [], [], []
    for fp in board.GetFootprints():
        nets = {p.GetNetname() for p in fp.Pads()}
        x, y = fp.GetPosition().x / 1e6, fp.GetPosition().y / 1e6
        r = fp.GetReference()
        if r[0] == "C" and nets == {rail, "GND"}:
            v = fp.GetValue().split()[0]
            small = "0402" in str(fp.GetFPID().GetLibItemName())
            caps.append((x, y, v + " 0402" if small and v in ("10u", "22u") else v))
        elif refs.fullmatch(r):
            loads.append((x, y))
            names.append(r)
        elif r == "J1":
            pins += [(p.GetPosition().x / 1e6, p.GetPosition().y / 1e6) for p in fp.Pads() if p.GetNetname() == rail]
    return caps, loads, names, pins


HOT = 2 ** 0.44         # share of the 10 kelvin current that gives 20 kelvin


def heat(share):
    """Temperature rise in kelvin of a via, from the share of its 10 kelvin current (IPC-2221)."""
    return 10.0 * share ** (1 / 0.44)


def review(title, intro, rails, conditions, notes, out):
    """Write the page `out`.md and .json. rails: {name: (z[f, load], f, load names, limits)}; conditions: rows with name,
    rail, volt, low (V allowed at the DRAM below the set value), amp, step (A), rise (s), dc_mv and share (load of the
    worst supply via). A row passes when DC drop and dip together stay inside `low` and the via under 20 kelvin of rise."""
    import json
    L = ["# " + title, ""] + intro + ["", "## Impedance at the DRAMs", "",
                                      "| Rail | below 2 MHz | 2 to 10 MHz | 10 to 20 MHz | 20 to 100 MHz | Worst DRAM | Limit, 2 to 10 / 20 MHz |", "|---|---:|---:|---:|---:|---|---|"]
    data = {"impedance": {}, "conditions": []}
    for name, (z, f, who, lim) in rails.items():
        m = np.abs(z) * 1e3
        band = [float(m[(f >= a) & (f <= b)].max()) for a, b in ((1e4, 2e6), (2e6, 1e7), (1e7, 2e7), (2e7, 1e8))]
        w = who[int(np.argmax(m[(f <= 2e7)].max(axis=0)))]
        ok = lim is None or (band[1] <= lim[0] and band[2] <= lim[1])
        data["impedance"][name] = {"mohm": band, "worst": w, "ok": ok}
        L.append("| %s | %.1f mOhm | %.1f mOhm | %.1f mOhm | %.1f mOhm | %s | %s |" % (
            name, *band, w, "none in the standard" if lim is None else "%d / %d mOhm: %s" % (*lim, "met" if ok else "**not met**")))
    L += ["", "## Voltage at the farthest DRAM", "", "| Condition | Rail | Set to | Current | DC drop | Load step | Dip | Lowest voltage | Allowed | Supply via | Result |",
          "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
    for c in conditions:
        z, f, who, _l = rails[c["rail"]]
        dip = float(droop(f, z, c["step"], c["rise"]).max()) * 1e3
        low = c["volt"] - (dip + c["dc_mv"]) / 1e3
        ok = low >= c["volt"] - c["low"] and c["share"] <= HOT
        res = c.get("verdict") or ("ok" if ok else "**too low**" if c["share"] <= HOT else "**via too hot**")
        data["conditions"].append(dict(c, dip_mv=dip, lowest=low, ok=bool(ok)))
        L.append("| %s | %s | %.2f V | %.1f A | %.0f mV | %.1f A | %.0f mV | %.3f V | %.3f V | +%.0f K | %s |" % (
            c["name"], c["rail"], c["volt"], c["amp"], c["dc_mv"], c["step"], dip, low, c["volt"] - c["low"], heat(c["share"]), res))
        print(L[-1], flush=True)
    L += [""] + notes
    open(out + ".md", "w").write("\n".join(L) + "\n")
    json.dump(data, open(out + ".json", "w"), indent=1)
    return data
