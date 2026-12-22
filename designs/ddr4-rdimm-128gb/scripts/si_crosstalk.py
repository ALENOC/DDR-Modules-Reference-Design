"""Coupled stretches of every command/address and data net, from the routed copper.

Every net is sampled along its tree. Tracks of other nets on the same layer, and on the
other signal layer of the same cavity (no plane between them), are looked up in
coefficient tables solved from the stackup (ddrgen.si.xtalk).
Writes docs/si/coupling.json and docs/si-crosstalk.md.
usage: si_crosstalk.py [--board PCB] [--out DOCS]"""
import argparse
import json
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew as P  # noqa: E402
import si_flyby as SF  # noqa: E402
from ddrgen.si import nettree as T  # noqa: E402
from ddrgen.si import xtalk as X  # noqa: E402

STATIC = re.compile(r"GND|VSS|VDD|VPP|VTT|.*VREF|ZQ|SA\d|SCL|SDA|.*RST|.*ALERT|EVENT|unconnected|BFUNC|$")
REACH = 0.45            # mm between track centres
STEP = 0.1              # mm
OFFS = {True: (0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45), False: (0.0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45)}


def tables():
    """{(layer a, layer b): (offsets, kb, kf)}"""
    rows = SF.stackup_layers()
    rows = rows[0] if isinstance(rows, tuple) else rows
    names = [r["name"] for r in rows]
    rnd = lambda t: round(t / 0.005) * 0.005          # noqa: E731  field grid
    out = {}
    cav = [(["F.Cu"], "In1.Cu", None)] + [
        ([n for n in names[names.index(a) + 1:names.index(b)] if n in SF.SIGNAL_LAYERS], a, b)
        for a, b in zip(SF.PLANES, SF.PLANES[1:])] + [(["B.Cu"], "In12.Cu", None)]
    for lays, a, b in cav:
        if b is None:                                  # microstrip: plane, dielectric, copper, air
            h, er = SF._between(rows, *((lays[0], a) if lays[0] == "F.Cu" else (a, lays[0])))
            stack, pos = [(rnd(h), er), (0.035, 1.0), (0.8, 1.0)], {lays[0]: (rnd(h), 0.035)}
        else:
            stack, pos, z = [], {}, 0.0
            part = rows[names.index(a) + 1:names.index(b)]
            for i, r in enumerate(part):
                er = r["er"] or (part[i - 1]["er"] + part[i + 1]["er"]) / 2
                if r["name"] in lays:
                    pos[r["name"]] = (z, rnd(r["t"]))
                stack.append((rnd(r["t"]), er))
                z += rnd(r["t"])
        for u in lays:
            for v in lays:
                res = [X.coefficients(stack, (0.0, 0.1) + pos[u], (d, 0.1) + pos[v])[:2] for d in OFFS[u == v]]
                out[u, v] = (OFFS[u == v], [r[0] for r in res], [r[1] for r in res])
    return out


def walk(tree):
    """[(layer, x, y, mm from the source, dx, dy, length)] samples of a net, x and y in mm"""
    out, st = [], [(tree["root"], 0.0)]
    while st:
        u, d = st.pop()
        for v, lab, mm in tree["edges"].get(u, ()):
            if lab:
                (x, y), (X1, Y1) = [(q[1] / 1e6, q[2] / 1e6) for q in (u, v)]
                L = math.hypot(X1 - x, Y1 - y)
                n = max(1, int(round(L / STEP)))
                for i in range(n if L > 0 else 0):
                    k = (i + 0.5) / n
                    out.append((lab.split("@")[0], x + k * (X1 - x), y + k * (Y1 - y), d + k * mm,
                                (X1 - x) / L, (Y1 - y) / L, L / n))
            st.append((v, d + mm))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--board", default=SF.gen_pcb.PCB_PATH)
    ap.add_argument("--out", default=SF.DOCS)
    a = ap.parse_args()
    tab = tables()
    b = P.LoadBoard(a.board)
    owner = {}
    for ref in ("J1", "U1"):                          # the register wins: it drives its outputs
        for p in b.FindFootprintByReference(ref).Pads():
            if not STATIC.match(p.GetNetname()):
                owner[p.GetNetname()] = ref
    samp, mm = {}, {}
    for n, src in owner.items():
        t = T.extract(b, n, src)
        samp[n], mm[n] = walk(t), t["mm"]
    cell = {}
    for n, s in samp.items():
        for q in s:
            cell.setdefault((q[0], int(q[1] / REACH), int(q[2] / REACH)), []).append((n, q))
    out = {}
    for n in sorted(samp):
        if not re.match(r"Q[AB]_|DQ\d", n):
            continue
        acc = {}
        for lay, x, y, d, ux, uy, L in samp[n]:
            near = {}
            for lb in {v for u, v in tab if u == lay}:
                for i in range(-1, 2):
                    for j in range(-1, 2):
                        for m, q in cell.get((lb, int(x / REACH) + i, int(y / REACH) + j), ()):
                            if m == n:
                                continue
                            r = math.hypot(q[1] - x, q[2] - y)
                            if r <= REACH and (r, 0) < near.get((m, lb), ((9, 0),))[0]:
                                near[m, lb] = ((r, 0), q)
            for (m, lb), ((r, _z), q) in near.items():
                cos = ux * q[4] + uy * q[5]
                off = abs((q[1] - x) * -uy + (q[2] - y) * ux)       # lateral distance to the victim's line
                off = max(off, r if abs(cos) > 0.9 and r > off + STEP else off)
                o, kb, kf = tab[lay, lb]
                key = (m, lay != lb, 1 if cos >= 0 else -1, int(d / 0.5))
                e = acc.setdefault(key, [0.0, 0.0, 0.0, 0.0, 0.0])
                w = abs(cos) * L
                e[0] += w
                e[1] += w * d
                e[2] += w * q[3]
                e[3] += w * 2 * SF.LAYERS[lay].ps_per_mm * float(np.interp(off, o, kb)) if hasattr(
                    SF.LAYERS[lay], "ps_per_mm") else w * 2 * SF._MODELS[lay]["ps_per_mm"] * float(np.interp(off, o, kb))
                e[4] += w * float(np.interp(off, o, kf))
        # [aggressor, broadside, direction, mm on the victim, mm on the aggressor, backward ps, forward ps, mm]
        out[n] = {"mm": {r: round(v, 3) for r, v in mm[n].items()},
                  "c": [[m, int(bs), s, round(e[1] / e[0], 2), round(e[2] / e[0], 2), round(e[3], 4), round(e[4], 4),
                         round(e[0], 3)] for (m, bs, s, _k), e in sorted(acc.items()) if e[0] > 0.02]}
    os.makedirs(os.path.join(a.out, "si"), exist_ok=True)
    json.dump({"nets": out, "tables": {"%s/%s" % k: v for k, v in tab.items()}},
              open(os.path.join(a.out, "si", "coupling.json"), "w"), separators=(",", ":"))
    sg = math.sqrt(2 * math.pi) * 150.0 / 1.683           # peak slope of a 150 ps edge, ps
    rows = []
    for n, e in out.items():
        same, broad, by = 0.0, 0.0, {}
        for m, bs, _s, _v, _a, kb, _f, _l in e["c"]:
            same, broad = same + (0 if bs else kb / sg), broad + (kb / sg if bs else 0)
            by[m] = by.get(m, 0.0) + kb / sg
        top = sorted(by.items(), key=lambda q: -q[1])[:3]
        rows.append((same + broad, n, same, broad, ", ".join("%s %.1f %%" % (m, 100 * x) for m, x in top)))
    rows.sort(reverse=True)
    o, kb = tab["In9.Cu", "In9.Cu"][:2], tab["In7.Cu", "In6.Cu"][:2]
    L = ["# Crosstalk from the routed copper", "", "Generated by `scripts/si_crosstalk.py`. Coefficients: 2D field solution of the stackup.", "",
         "KiSI counts tracks that run over each other on adjacent signal layers but does not compute their coupling. In this",
         "stackup only In6 and In7 have no plane between them; that part is computed here.", "",
         "Backward coupling of a long run: %.1f %% side by side at 0.2 mm pitch (In9), %.1f %% exactly one over the other (In7 to In6)." % (
             100 * np.interp(0.2, *o), 100 * kb[1][0]), "",
         "The table adds the backward noise of all stretches of a net for a 150 ps edge, as a share of the aggressor swing. The noise",
         "of different stretches arrives at different times; [overclocking.md](overclocking.md) takes that into account.", "",
         "| Net | Total | Same layer | Adjacent layer | Largest aggressors |", "|---|---:|---:|---:|---|"]
    L += ["| %s | %.0f %% | %.0f %% | %.0f %% | %s |" % (n, 100 * t, 100 * p, 100 * q, w) for t, n, p, q, w in rows[:25]]
    open(os.path.join(a.out, "si-crosstalk.md"), "w").write("\n".join(L) + "\n")
    print("coupling.json: %d nets" % len(out))


if __name__ == "__main__":
    main()
