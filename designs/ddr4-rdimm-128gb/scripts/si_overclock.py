"""Speed headroom of the routed RDIMM, DDR4-2133 to DDR4-4000.

Command/address: the CA eyes of all DRAMs of one card side are laid over the clock
of each DRAM. The register can delay each output group (address and command, CS, CKE,
ODT, chip ID) and each clock pair, so one common shift per group and per clock pair is
free; what differs from DRAM to DRAM or net to net inside a group is not. The window
left has to hold tIS + tIH. Data: worst case eye of every DQ net through its full
copper tree, both package ranks.

Writes docs/overclocking.md, docs/si/overclock.json and docs/images/si-oc-*.svg.
usage: si_overclock.py [--sections JSON] [--board PCB] [--out DOCS]"""
import argparse
import json
import math
import multiprocessing
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import pcbnew as P  # noqa: E402
import si_flyby as SF  # noqa: E402
from ddrgen import rings  # noqa: E402
from ddrgen.si import flyby as FB  # noqa: E402
from ddrgen.si import nettree as T  # noqa: E402
from ddrgen.si import plot as PL  # noqa: E402

RATES = (2133, 2400, 2666, 2933, 3200, 3600, 4000)
CI = {2133: 0.70, 2400: 0.70, 2666: 0.70, 2933: 0.60}          # pF, 0.55 from DDR4-3200 up (si_flyby)
AC = {2133: 0.100, 2400: 0.100, 2666: 0.100}                   # V, 0.090 from DDR4-2933 up
DC = {2133: 0.075, 2400: 0.075, 2666: 0.075}                   # V, 0.065 from DDR4-2933 up
SETUP_HOLD = {2133: (80, 105), 2400: (62, 87), 2666: (55, 80), 2933: (48, 73)}    # ps, JESD79-4; 40, 65 from 3200 up
TIS_TIH = {k: sum(v) for k, v in SETUP_HOLD.items()}
V_NOM, V_OC = 1.20, 1.26              # nominal, highest supply the register is specified for (JESD82-31A)
WANTED = 30.0           # ps on each side of the edge, for clock jitter and the skew of the register outputs
C_DQ, PKG_PS, PKG_Z = 1.1, 25.0, 45.0       # ASSUMED 3DS data pin: master die pad and package line
ODT = ((40, math.inf), (48, 240), (60, 120), (60, 60), (80, 48), (120, 40), (240, 40))
V_DQ = 0.140       # V, acceptance of the DQ eye (assumed: receiver mask plus margin)


def v_ck(mt):
    """Clock limit, V peak to peak: +/- VIHdiff(AC) = 2 x (VIH(AC) - VREF), DDR4 data sheets."""
    return 4 * AC.get(mt, 0.090)


GROUPS = (("CS", r"CS\d_n"), ("CKE", r"CKE\d"), ("ODT", r"ODT\d"), ("CID", r"C\d$"), ("CA", r"."))
F, DF = T.grid()


CPL = {}                # net -> {"mm": {ref: mm}, "c": coupled stretches}, from si_crosstalk.py
GAMMA_REG = 0.2         # reflection of backward noise at the 34 ohm register output
NT = 64                 # time steps per unit interval of the noise profile


def load_crosstalk(path):
    CPL.update(json.load(open(path))["nets"])


def bump(t, rise_ps):
    """Slope of a unit edge, 1/ps, at t ps from its middle."""
    sg = rise_ps / 1.683
    return np.exp(-0.5 * (t / sg) ** 2) / (sg * math.sqrt(2 * math.pi))


def folded(parts, ui, rise):
    """Worst sum over all bits of one aggressor: parts = [(arrival ps, area ps)] -> NT values over one UI."""
    if not parts:
        return np.zeros(NT)
    at, area = np.array(parts).T
    t = np.arange(NT) * ui / NT
    lo, hi = int(math.floor((at.min() - 600) / ui)), int(math.ceil((at.max() + 600) / ui))
    m = np.arange(lo - 1, hi + 1)
    x = t[None, :] + m[:, None] * ui
    return np.abs((bump(x[:, :, None] - at, rise) * area).sum(axis=2)).sum(axis=0)


def is_ctl(net):
    return group_of(net) in ("CS", "CKE", "ODT")


def noise_ca(net, ref, delay, mt, v, ui, ui_of, off, rise, r_on):
    """Peak crosstalk in V at one DRAM over the phase of the victim's launch (NT values over `ui` ps).
    delay: {net: (mm, ps)} loaded delay against length for all register outputs; ui_of(net): bit time of
    an aggressor; off: {group: output delay ps}. Data and clock aggressors count with their peak."""
    ent = CPL[net]
    mj = ent["mm"][ref]
    dv = lambda q: float(np.interp(q, *delay[net]))              # noqa: E731
    dj = dv(mj)
    gamma = abs(r_on - 50.0) / (r_on + 50.0)                      # backward noise reflected at the register
    by = {}
    for agg, _bs, s, mv, ma, kb, kf, _mm in ent["c"]:
        by.setdefault(agg, []).append((s, mv, ma, kb, kf))
    tot = np.zeros(NT)
    for agg, c in by.items():
        q = re.match(r"Q[AB]_", agg)
        d0 = off.get(group_of(agg), 0.0) - off.get(group_of(net), 0.0) if q else 0.0
        pts = []
        for s, mv, ma, kb, kf in c:
            ta = d0 + (float(np.interp(ma, *delay[agg])) if agg in delay else 7.0 * ma)
            tv = dv(mv)
            up, down = (kb, kf) if s > 0 else (kf, kb)           # noise running to the register / to the end
            if mj <= mv:
                pts.append((ta + tv - dj, up))
            else:
                pts.append((ta + dj - tv, down))
            pts.append((ta + tv + dj, -gamma * up))
        if q:
            u = ui_of(agg)
            f = folded(pts, u, rise)                              # NT values over u, repeated over the victim's bit
            t = np.arange(NT) * ui / NT
            tot += np.interp(t % u, np.arange(NT + 1) * u / NT, np.append(f, f[0]))
        else:
            tot += folded(pts, 1e6 / mt, 90.0 if agg[:2] == "DQ" else rise).max()
    return tot * v * SF.R_TERM / (SF.R_TERM + r_on)


def noise_dq(net, ref, mt, v):
    """Peak crosstalk in V on a data net, phases free: every aggressor at its worst instant."""
    ent = CPL.get(net, {"c": []})
    by = {}
    for agg, _bs, _s, mv, _ma, kb, kf, _mm in ent["c"]:
        by.setdefault(agg, []).append((14.0 * mv, max(abs(kb), abs(kf))))
    return sum(folded(p, 1e6 / mt, 90.0).max() for p in by.values()) * v * 48.0 / 82.0


def group_of(net):
    n = net.split("_", 1)[1]
    return next(g for g, rx in GROUPS if re.match(rx, n))


def driver(v, r_on):
    d = SF.make_driver(v)
    d.r = r_on
    return d


C_PAD = 0.07            # pF, ball pad; the via and the dog-bone of each DRAM are in the copper tree
TREES = {}              # register net -> copper tree from the board


class NetView:
    """The part of a board that belongs to one net, for nettree.extract."""

    def __init__(self, board):
        self.b, self.t, self.f = board, {}, {}
        for t in board.GetTracks():
            self.t.setdefault(t.GetNetname(), []).append(t)
        for f in board.GetFootprints():
            for n in {p.GetNetname() for p in f.Pads()}:
                self.f.setdefault(n, []).append(f)
        self.GetStandardLayerName = board.GetStandardLayerName

    def of(self, net):
        self.net = net
        return self

    def GetTracks(self):
        return self.t.get(self.net, [])

    def GetFootprints(self):
        return self.f.get(self.net, [])


def merged(tree):
    """The same tree with every run of track pieces on one layer as one line, which is the same circuit."""
    keep = {tree["root"]} | set(tree["pads"].values())
    edges, stack = {}, [tree["root"]]
    while stack:
        u = stack.pop()
        for v, lay, mm in tree["edges"].get(u, ()):
            while v not in keep and v[0] != "via" and len(tree["edges"].get(v, ())) == 1:
                w, l2, m2 = tree["edges"][v][0]
                if lay and l2 and l2 != lay:
                    break
                v, lay, mm = w, lay or l2, mm + m2
            edges.setdefault(u, []).append((v, lay, mm))
            stack.append(v)
    return dict(tree, edges=edges)


def load_trees(board):
    """Copper tree of every register net. Stops when the copper of a net touches itself: its model would be wrong."""
    view = NetView(board)
    nets = [n for n in view.t if re.match(r"Q[AB]_|Y\d_[PN]$", n)]
    if not os.environ.get("RINGS_OK"):
        rings.check(board, set(nets))
    for n in nets:
        t = T.extract(view.of(n), n, "U1")
        if t["missing"]:
            raise SystemExit("%s open at %s" % (n, t["missing"]))
        TREES[n] = merged(t)


def tree_transfer(net, drv, rate, c_die, r_term):
    """{DRAM: transfer to its die} of a register net on its real copper."""
    t = TREES[net]
    loads = {r: T.Load(c_die, math.inf, 0.0, 50.0) if r[0] == "U" else T.Load(0.0, r_term, 0.0, 50.0) for r in t["pads"] if r != "U1"}
    return {r: h for r, h in T.solve(t, SF.LAYERS, loads, drv, F, rate, SF.C_VIA_PF).items() if r[0] == "U"}


def ck_arrivals(data, mt, v, r_on=20.0):
    """{ref: (clock pair, arrival ps, differential p-p V)}"""
    out = {}
    drv = driver(v, r_on)
    f_ck = mt * 0.5e6
    i = int(round(f_ck / DF))
    edge = math.exp(-0.5 * (2 * math.pi * f_ck * drv.rise_ps * 1e-12 / 1.683) ** 2)
    for k in data["clocks"]:
        leg = [tree_transfer("%s_%s" % (k, s), drv, 2 * f_ck, 0.70 + SF.CPKG_CK + C_PAD, SF.R_CK_LEG) for s in "PN"]
        for ref in leg[0]:
            t = [T.arrival(g[ref], F, DF, drv.rise_ps) for g in leg]
            out[ref] = (k, sum(t) / 2, v * 4 / math.pi * edge * abs(leg[0][ref][i] + leg[1][ref][i]))
    return out


def channels(data, mt, v, r_on, ctl_1n):
    """Eyes without crosstalk of every register output at every DRAM, and the loaded delays."""
    tck = 2e-6 / mt
    drv = driver(v, r_on)
    chans, delay = [], {}
    for net, sides in data["nets"].items():
        if net in ("QRST_n", "DRAM_ALERT_n"):
            continue
        ui = tck if ctl_1n and is_ctl(net) else 2 * tck
        for side, br in sides.items():
            H = tree_transfer(net, drv, 1 / tck, CI.get(mt, 0.55) + (SF.CPKG_CTRL if SF.is_ctrl(net) else SF.CPKG_ADD) + C_PAD, SF.R_TERM)
            pt = []
            for ref in br["refs"][1:-1]:
                p, dt = T.pulse(H[ref], F, DF, ui, drv.rise_ps, v)
                e = T.eye(p, dt, ui)
                t = int(np.argmax(p)) * dt * 1e12 + e[2] * ui * 1e12       # ps from the launch
                chans.append((net, side, ref, ui * 1e12, t, e, p, dt))
                if CPL:
                    pt.append((CPL[net]["mm"][ref], T.arrival(H[ref], F, DF, drv.rise_ps)))
            if CPL:
                pt.sort()
                slope = (pt[-1][1] - pt[0][1]) / (pt[-1][0] - pt[0][0])
                delay[net] = ([0.0] + [q[0] for q in pt] + [pt[-1][0] + 100.0],
                              [max(0.0, pt[0][1] - 7.0 * pt[0][0])] + list(np.maximum.accumulate([q[1] for q in pt])) +
                              [pt[-1][1] + 100.0 * slope])
    return chans, delay


def open_eyes(ch, mt, v, r_on, off):
    """Rows (net, side, ref, height, None, noise, None, times, open to AC, open to DC) with crosstalk."""
    chans, delay = ch
    rise = SF.make_driver(v).rise_ps
    uis = {c[0]: c[3] for c in chans}
    rows, wave = [], None
    for net, side, ref, ui, t, e, p, dt in chans:
        nz = noise_ca(net, ref, delay, mt, v, ui, uis.get, off, rise, r_on) if CPL else np.zeros(NT)
        left = e[3] - 2 * np.interp((t / ui) % 1.0 * NT, np.arange(NT + 1), np.append(nz, nz[0]))
        rows.append((net, side, ref, float(left.max()), None, float(nz.max()), None, t,
                     left >= 2 * AC.get(mt, 0.090), left >= 2 * DC.get(mt, 0.065)))
        if wave is None or left.max() < wave[5]:
            wave = ((float(left.max()), 0.0, e[2], left, None), p, dt, ui * 1e-12, net, float(left.max()), ref)
    return rows, wave


GRID = np.arange(-1500.0, 3000.0, 2.0)      # ps, clock edge at the register against the launch of the outputs


def span(ok, at=None):
    """(first, last) good clock edge of the longest run, or of the run that holds `at`; None when there is none."""
    d = np.diff(np.concatenate(([0], ok.astype(np.int8), [0])))
    r = [(GRID[i], GRID[j - 1]) for i, j in zip(np.where(d == 1)[0], np.where(d == -1)[0])]
    if at is not None:
        r = [q for q in r if q[0] <= at <= q[1]]
    return max(r, key=lambda q: q[1] - q[0]) if r else None


def good_edges(rows, ck, mt):
    """{(side, group): (good clock edges on GRID, net that closes it last)}. An edge is good for a DRAM when the eye is
    open to the AC level tIS before it and to the DC level from there until tIH after it."""
    tis, tih = SETUP_HOLD.get(mt, (40, 65))
    w = int(round((tis + tih) / 2.0)) + 1
    out = {}
    for net, side, ref, _h, _w, _a, _b, t, ac, dc in rows:
        _pair, tc, _amp = ck[ref]
        on = lambda op, at: np.interp(at + tc, t, op.astype(float), left=0.0, right=0.0) >= 0.999      # noqa: E731,B023
        low = np.concatenate(([0], np.cumsum(~on(dc, np.arange(GRID[0] - tis, GRID[-1] + tih + 4.0, 2.0)))))
        m = on(ac, GRID - tis) & (low[w:w + len(GRID)] - low[:len(GRID)] == 0)
        k = (side, group_of(net))
        out[k] = out[k] & m if k in out else m
    return out


def judge(data, mt, v, mode, r_on, r_ck):
    """Margin in ps left on each side of the clock edge after tIS and tIH, all DRAMs of the card.
    gear-down: all outputs 2N, no output delay (JESD82-31A 2.16.3), edge 0.5 or 1.5 tCK after the launch.
    2T: address and command two clocks, CS, CKE and ODT one, each output group delayed by up to 31/64 tCK."""
    tck = 2e6 / mt
    ck = ck_arrivals(data, mt, v, r_ck)
    ch = channels(data, mt, v, r_on, mode == "2T")
    step = tck / 64
    off = {}
    best = None
    for _ in range(1 if mode == "gear-down" else 3):
        rows, wave = open_eyes(ch, mt, v, r_on, off)
        good = good_edges(rows, ck, mt)
        res = None
        new = {}
        if mode == "gear-down":
            for edge in (0.5 * tck, 1.5 * tck):
                m = []
                for k, g in good.items():
                    s = span(g, edge)
                    m.append((min(edge - s[0], s[1] - edge) if s else -1.0, "%s, side %s" % (k[1], "A" if k[0] == "L" else "B")))
                if res is None or min(m) > res:
                    res = min(m)
        else:
            # Y1/Y3 clock the DRAMs of side A, Y0/Y2 those of side B, each pair with its own delay word:
            # the two sides may differ by one common shift. The output groups have one word for both sides.
            m = None
            for k in range(-31, 32):
                n = int(round(k * step / 2.0))
                cur, cen = [], {}
                for g in sorted({q[1] for q in good}):
                    both = np.ones(len(GRID), bool)
                    if ("L", g) in good:
                        both &= good["L", g]
                    if ("R", g) in good:
                        both &= np.roll(good["R", g], n)
                    s = span(both)
                    cur.append(((s[1] - s[0]) / 2 - step / 2 if s else -1.0, g))
                    cen[g] = None if s is None else (s[0] + s[1]) / 2
                if m is None or min(cur) > min(m):
                    m, new = cur, cen
            res = min(m)
        if best is None or res[0] > best[0]:
            best = (res[0], res[1], min(r[3] for r in rows), wave, dict(off))
        if mode == "gear-down" or any(x is None for x in new.values()):
            break
        # delay of a group: its launch moves so that all groups see the same clock edge in their centre
        ref_t = max(new.values())
        off = {g: round(min(31, (ref_t - x) / step)) * step for g, x in new.items()}
    return best + (min(a for _k, _t, a in ck.values()),)


class Data:
    def __init__(self, board):
        b = P.LoadBoard(board)
        load_trees(b)
        self.trees = {}
        for n in sorted({p.GetNetname() for fp in b.GetFootprints() if fp.GetReference() == "J1" for p in fp.Pads()}):
            if re.match(r"DQ\d+_\d$", n):
                t = T.extract(b, n, "J1")
                if t["missing"]:
                    raise SystemExit("%s open at %s" % (n, t["missing"]))
                self.trees[n] = t

    def eye(self, net, mt, k, odt, v, read=False):
        t = self.trees[net]
        refs = sorted((r for r in t["pads"] if r != "J1"), key=lambda r: int(r[1:]))
        loads = {r: T.Load(C_DQ, odt[0] if i == k else odt[1], PKG_PS, PKG_Z) for i, r in enumerate(refs)}
        rate = mt * 1e6
        drv = FB.Driver(v_high=v, rise_ps=90.0, mb_loss_db_nyq=1.0 * math.sqrt(mt / 3200))
        if read:
            H = T.solve(t, SF.LAYERS, loads, drv, F, rate, source=refs[k], host=T.Load(1.5, 48.0))["host"]
        else:
            H = T.solve(t, SF.LAYERS, loads, drv, F, rate)[refs[k]]
        p, dt = T.pulse(H, F, DF, 1 / rate, 90.0, v)
        return T.eye(p, dt, 1 / rate, 0.140), p, dt

    def worst(self, mt, v, nets, read=False):
        best = None
        for odt in ODT:
            w, wid = None, 9.0
            for n in nets:
                for k in (0, 1):
                    e = self.eye(n, mt, k, odt, v, read)[0]
                    e = (e[0] - 2 * noise_dq(n, None, mt, v),) + e[1:]
                    wid = min(wid, e[1])
                    if w is None or e[0] < w[0]:
                        w = (e[0], n, k)
            if best is None or w[0] > best[0]:
                best = (w[0], wid, w[1], w[2], odt)
        return best


JOB = None


R_ON = (240 / 9, 240 / 12, 240 / 17)       # light, moderate, strong output of the register, JESD82-31A table 126
R_CK = 240 / 17


def sweep(mt):
    data, dq, nets = JOB
    r, waves = {"mt": mt}, {}
    for v, tag in ((V_NOM, ""), (V_OC, "_oc")):
        for mode, key in (("gear-down", "gd"), ("2T", "t2")):
            best = max(((judge(data, mt, v, mode, x, R_CK), x) for x in R_ON), key=lambda q: (q[0][0], q[0][2]))
            j, x = best
            r[key + tag], r[key + "_at" + tag], r[key + "_h" + tag], r[key + "_r" + tag] = j[0], j[1], j[2], x
            r["ck" + tag] = j[5]
            waves[mt, key, tag] = j[3]
        keep = dict(CPL)
        CPL.clear()
        r["no" + tag] = max(judge(data, mt, v, m, x, R_CK)[0] for m in ("gear-down", "2T") for x in R_ON)
        CPL.update(keep)
        r["wr" + tag], r["rd" + tag] = dq.worst(mt, v, nets), dq.worst(mt, v, nets, True)
    return r, waves


TOL, TOL_RATES = (0.95, 0.98, 1.0, 1.02, 1.05), (2666, 2933, 3200)


def tolerance(a):
    """((rate, factor), margin) with every termination off by the same factor."""
    keep = SF.R_TERM
    SF.R_TERM = keep * a[1]
    m = judge(JOB[0], a[0], V_NOM, "2T", R_ON[2], R_CK)[0]
    SF.R_TERM = keep
    return a, m


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--sections", default=os.path.join(SF.DOCS, "flyby-sections.json"))
    ap.add_argument("--board", default=SF.gen_pcb.PCB_PATH)
    ap.add_argument("--out", default=SF.DOCS)
    ap.add_argument("--crosstalk", default=os.path.join(SF.DOCS, "si", "coupling.json"))
    args = ap.parse_args()
    load_crosstalk(args.crosstalk)
    data = json.load(open(args.sections))
    dq = Data(args.board)
    nets = sorted(dq.trees, key=lambda n: min(dq.eye(n, 3200, k, (120, 40), V_NOM)[0][0] for k in (0, 1)))[:6]
    global JOB
    JOB = (data, dq, nets)
    with multiprocessing.get_context("fork").Pool(min(6, max(1, (os.cpu_count() or 2) // 2))) as pool:
        res = pool.map(sweep, RATES, chunksize=1)
        off = pool.map(tolerance, [(m, q) for m in TOL_RATES for q in TOL], chunksize=1)
    rows, waves = [r for r, _w in res], {}
    for r, w in res:
        waves.update(w)
        print(r["mt"], "gear-down %s / %s  2T %s / %s  no crosstalk %s | %s | %s" % (
            ps(r["gd"]), ps(r["gd_oc"]), ps(r["t2"]), ps(r["t2_oc"]), ps(r["no"]), verdict(r, ""), verdict(r, "_oc")), flush=True)
    report(args.out, rows, waves, dq, [(m, [v for a, v in off if a[0] == m]) for m in TOL_RATES])


def ps(v):
    return "+/- %.0f ps" % v if v > 0 else "closed"


def verdict(r, tag):
    """Every limit of the rate in the better of the two command modes."""
    key = "gd" if r["gd" + tag] >= r["t2" + tag] else "t2"
    bad = [n for n, ok in (("CA window", r[key + tag] > 0), ("CA eye", r[key + "_h" + tag] >= 2 * AC.get(r["mt"], 0.090)),
                           ("clock", r["ck" + tag] >= v_ck(r["mt"])), ("DQ write", r["wr" + tag][0] >= V_DQ),
                           ("DQ read", r["rd" + tag][0] >= V_DQ)) if not ok]
    if bad:
        return "fails: " + ", ".join(bad)
    return "passes" if r[key + tag] >= WANTED else "thin: under %.0f ps" % WANTED


def report(out, rows, waves, dq, tol):
    img = os.path.join(out, "images")
    x = [(m, str(m)) for m in RATES]
    g = PL.Plot("DDR4 RDIMM 128 GB: margin on each side of the clock edge, 1.20 V", (2050, 4080), (-20, 200),
                "data rate (MT/s)", "margin after tIS and tIH (ps)", x, [(k, str(k)) for k in range(0, 201, 40)])
    g.line([(2050, 0), (4080, 0)], "#d62728", 1.6, dash="6 4")
    for k, c, d in (("no", "#9467bd", "6 3"), ("gd", "#1f77b4", None), ("t2", "#2ca02c", None)):
        g.line([(r["mt"], min(198, max(r[k], 0))) for r in rows], c, 2.2, dash=d, dots=True)
    g.legend([("#2ca02c", "2T commands", None), ("#1f77b4", "gear-down", None), ("#9467bd", "better mode, no crosstalk", "6 3"),
              ("#d62728", "closed", "6 4")], x=500)
    g.save(os.path.join(img, "si-oc-timing.svg"))
    g = PL.Plot("DDR4 RDIMM 128 GB: signal levels at 1.20 V", (2050, 4080), (0, 1400), "data rate (MT/s)",
                "worst case level (mV)", x, [(k, str(k)) for k in range(0, 1401, 200)])
    for f_, c in ((lambda r: r["ck"], "#ff7f0e"), (lambda r: r["t2_h"], "#2ca02c"),
                  (lambda r: r["wr"][0], "#1f77b4"), (lambda r: r["rd"][0], "#9467bd")):
        g.line([(r["mt"], 1e3 * f_(r)) for r in rows], c, 2.2, dots=True)
    g.legend([("#ff7f0e", "clock, differential peak to peak", None), ("#2ca02c", "CA eye, 2T", None),
              ("#1f77b4", "DQ write eye", None), ("#9467bd", "DQ read eye", None)], x=480)
    g.save(os.path.join(img, "si-oc-headroom.svg"))
    good = {t: [r["mt"] for r in rows if verdict(r, t) == "passes"] for t in ("", "_oc")}
    os.makedirs(os.path.join(out, "si"), exist_ok=True)
    json.dump({"rows": rows, "passes": good[""], "passes_oc": good["_oc"]},
              open(os.path.join(out, "si", "overclock.json"), "w"), indent=1, default=float)
    figs = []
    for show, tag, name in ((3200, "", "jedec"), (3600, "_oc", "oc")):
        volt = V_OC if tag else V_NOM
        e, p, dt, ui, net, _h, ref = waves[show, "t2", tag]
        PL.eye_plot(os.path.join(img, "si-%s-eye-ca.svg" % name), "%s at %s, DDR4-%d, 2T, %.2f V: worst CA eye" % (net, ref, show, volt),
                    p, dt, ui, e, 2 * AC.get(show, 0.090), TIS_TIH.get(show, 105) / (ui * 1e12), "PRBS7 traces at the DRAM")
        r = next(q for q in rows if q["mt"] == show)
        _h, _w, n, k, odt = r["rd" + tag]
        e, p, dt = dq.eye(n, show, k, odt, volt, True)
        nz = 2 * noise_dq(n, None, show, volt)
        e = (e[0] - nz, e[1], e[2], e[3] - nz, None)
        PL.eye_plot(os.path.join(img, "si-%s-eye-dq.svg" % name), "%s rank %d, DDR4-%d read, %.2f V: worst DQ eye" % (n, k, show, volt),
                    p, dt, 1e-6 / show, e, V_DQ, 0.2, "PRBS7 traces at the controller")
        figs.append((show, volt, name))
    rates = lambda t: ", ".join("DDR4-%d" % m for m in good[t]) or "none"          # noqa: E731
    L = ["# Speed study", "",
         "Generated by `scripts/si_overclock.py` from the routed board. **This is a simulation, not a measurement.**", "",
         "## Result", "", "- Rates that meet every limit at 1.20 V with %.0f ps or more on each side of the clock edge: **%s**" % (WANTED, rates("")),
         "- The same at 1.26 V, the most the register is specified for: **%s**" % rates("_oc"),
         "- Edge open but under %.0f ps, not a usable rate: **%s**" % (WANTED, ", ".join("DDR4-%d" % r["mt"] for r in rows if verdict(r, "")[:4] == "thin") or "none"), "",
         "## How it is judged", "",
         "- Command/address: worst case eyes of all register outputs at all 36 DRAMs against the clock of each DRAM. An edge is",
         "  good when the eye is open to the AC level tIS before it and to the DC level until tIH after it (JESD79-4). The margin is",
         "  what is left on each side of the edge.",
         "- Gear-down: all outputs last two clocks. The register offers no output delay in this mode (JESD82-31A, 2.16.3), so the",
         "  edge is fixed 0.5 or 1.5 tCK after the launch.",
         "- 2T: address and command last two clocks, CS, CKE and ODT one. Each output group and each pair of clocks (Y0/Y2, Y1/Y3)",
         "  can be delayed by up to 31/64 tCK (JESD82-31A, 2.12). The best setting is taken.",
         "- Register output: the best of 26.7, 20 and 14.1 ohm (light, moderate, strong). Clock outputs: 14.1 ohm.",
         "- Crosstalk: every stretch within 0.45 mm of another net, on the same layer or on the other signal layer of the cavity",
         "  ([si-crosstalk.md](si-crosstalk.md)). Register outputs disturb each other at the instant their edges arrive, data and",
         "  clocks count with their peak. Every sum is the worst case over all bit patterns.",
         "- Clock: 400 mV peak to peak up to DDR4-2666, 360 mV above. Data: %.0f mV on the six worst of the 72 DQ nets, both" % (V_DQ * 1e3),
         "  package ranks, writes and reads, with the best termination setting.",
         "- Not included: jitter and the pin to pin skew of the register outputs. They come off the margin, so a rate with less than",
         "  %.0f ps counts as thin. The 150 ps edge of the" % WANTED,
         "  register, the 34 ohm data drivers, the 45 ohm host line and the %.1f pF data pad are assumptions." % C_DQ, ""]
    for tag, volt in (("", V_NOM), ("_oc", V_OC)):
        L += ["## %.2f V" % volt, "",
              "| Rate | Verdict | Margin 2T | Margin gear-down | Better mode without crosstalk | Limited by | CA eye 2T | Clock p-p | DQ write | DQ read |",
              "|---|---|---:|---:|---:|---|---:|---:|---:|---:|"]
        for r in rows:
            key = "gd" if r["gd" + tag] >= r["t2" + tag] else "t2"
            L.append("| DDR4-%d | %s | %s | %s | %s | %s | %.0f mV | %.0f mV | %.0f mV (%.2f UI) | %.0f mV (%.2f UI) |" % (
                r["mt"], verdict(r, tag), ps(r["t2" + tag]), ps(r["gd" + tag]), ps(r["no" + tag]), r[key + "_at" + tag],
                r["t2_h" + tag] * 1e3, r["ck" + tag] * 1e3, r["wr" + tag][0] * 1e3, r["wr" + tag][1],
                r["rd" + tag][0] * 1e3, r["rd" + tag][1]))
        L.append("")
    L += ["## Termination value", "",
          "The command nets end in %.1f ohm. Margin at 2T, 1.20 V and the strong output when all of them are off by the same amount" % SF.R_TERM,
          "(parts of 1 % are specified):", "", "| Rate | " + " | ".join("%.1f ohm (%+.0f %%)" % (SF.R_TERM * q, 100 * q - 100) for q in TOL) + " |",
          "|---|" + "---:|" * len(TOL)]
    for m, row in tol:
        L.append("| DDR4-%d | %s |" % (m, " | ".join(ps(q) for q in row)))
    L.append("")
    L += ["![Command margin against data rate](images/si-oc-timing.svg)", "", "![Signal levels](images/si-oc-headroom.svg)", ""]
    for show, volt, name in figs:
        L += ["![Worst CA eye at DDR4-%d, %.2f V](images/si-%s-eye-ca.svg)" % (show, volt, name), "",
              "![Worst DQ read eye at DDR4-%d, %.2f V](images/si-%s-eye-dq.svg)" % (show, volt, name), ""]
    open(os.path.join(out, "overclocking.md"), "w").write("\n".join(L).rstrip() + "\n")
    print("wrote overclocking.md, passes at 1.20 V:", rates(""), "| at 1.26 V:", rates("_oc"))


if __name__ == "__main__":
    main()
