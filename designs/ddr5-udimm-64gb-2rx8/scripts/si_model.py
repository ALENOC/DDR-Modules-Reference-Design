"""Channel model of the DDR5 UDIMM shared by si_eye.py and si_overclock.py.

Geometry comes from the routed board (ddrgen.si.nettree): the full copper tree of
every net, with its branches to both ranks and its via stubs. Electrical limits
come from the data sheet of the fitted DRAM, SK hynix 32 Gb M-die Rev 1.2:
  * silicon pad capacitance, maximum per speed bin (Tables 312 and 313)
  * CA mask VciVW at option 3 and TcIVW = 0.2 tCK (Tables 190 to 195)
  * DQ receiver sensitivity VRx_DQ (Tables 219 to 221)
  * CA_ODT strap groups: Group A off, Group B CK 40, CS 40, CA 80 ohm (4.40, MR32, MR33)
Assumptions, not data sheet values, are the module constants marked ASSUMED."""
import math
import os
import re
from dataclasses import replace

import numpy as np
import pcbnew as P

import design as D
from ddrgen import rings
from ddrgen.si import flyby as FB
from ddrgen.si import nettree as T

DOCS = os.path.join(str(D.HERE.parent), "docs")
BOARD = os.path.join(str(D.HERE.parent), "hardware", D.PROJECT + ".kicad_pcb")
# si_cross_section.py at the routed widths: outer 0.12 mm, inner 0.108 mm; the
# clock legs use half of the 66.9 / 69.5 ohm differential impedance
OUT_SE, IN_SE = (36.6, 3.2, 0.12, 35.0), (39.6, 4.1, 0.108, 17.0)
OUT_CK, IN_CK = (33.4, 3.2, 0.125, 35.0), (34.8, 4.1, 0.115, 17.0)
# clock legs widened between the DRAMs (widen_clock.py), 0.8 mm apart: single line values
IN_CK_WIDE = {0.13: 35.6, 0.14: 34.2, 0.15: 32.9, 0.16: 31.7, 0.17: 30.6, 0.18: 29.5, 0.19: 28.5}

# differential peak to peak clock sensitivity VRx_CK (Tables 200 to 202), V
VRX_CK = {4800: 0.160, 5600: 0.120}      # 0.100 from DDR5-6000 up

# MT/s: (CIO, CCK, CI max pF, VciVW V, VRx_DQ V)
SPEC = {
    4800: (0.90, 0.60, 0.60, 0.130, 0.065),
    5600: (0.85, 0.55, 0.55, 0.110, 0.060),
    6000: (0.80, 0.50, 0.50, 0.095, 0.055),
    6400: (0.80, 0.50, 0.50, 0.095, 0.055),
    6800: (0.80, 0.50, 0.50, 0.090, 0.050),
    7200: (0.80, 0.50, 0.50, 0.090, 0.050),
    7600: (0.75, 0.45, 0.45, 0.085, 0.050),
    8000: (0.75, 0.45, 0.45, 0.085, 0.050),
    8400: (0.70, 0.40, 0.40, 0.085, 0.0475),
    8800: (0.70, 0.40, 0.40, 0.085, 0.0475),
}
T_CA_MASK = 0.2                 # TcIVW, in tCK
V_NOM, V_OC = 1.10, 1.35        # VDDQ: JEDEC and overclocking profile
PKG_PS, PKG_Z = 20.0, 45.0      # ASSUMED package line, inside the 10 to 29 ps of option 3
HOST_Z, HOST_PS = 40.0, 500.0   # ASSUMED host trace, one DIMM per channel
HOST_DB = 1.0                   # ASSUMED host loss at 2.8 GHz, scaled with sqrt(f)
R_DRV = 34.0                    # ASSUMED driver impedance, host and DRAM
RISE_CA, RISE_DQ = 80.0, 45.0   # ASSUMED 20 to 80 % edges, ps
C_VIA = 0.3                     # ASSUMED, pF per through via
C_HOST = 1.0                    # ASSUMED controller pad, pF
DFE_TAPS, DFE_MAX = 4, 0.050    # DDR5 receivers have a 4 tap DFE; ASSUMED tap range
# (target ODT, other rank ODT) the host may program for writes and reads
ODT_SETS = ((40, math.inf), (48, 240), (60, 120), (60, 60), (80, 48), (120, 40))

F, DF = T.grid()
CHAIN_END_REFS = {"A": ("U1", "U9"), "B": ("U8", "U16")}


# (Group A, Group B) RTT_CK and RTT_CA the host may program with MPC commands (MR33)
CA_ODT_SETS = ((math.inf, 80), (math.inf, 60), (math.inf, 40), (480, 80), (240, 80), (240, 60), (120, 80), (120, 120))
CK_ODT_SETS = ((math.inf, 40), (480, 40), (240, 40), (240, 60), (120, 40), (120, 60), (120, 80), (80, 60))


def layers(tand=0.02, clock=False):
    o, i = (OUT_CK, IN_CK) if clock else (OUT_SE, IN_SE)
    lo, li = (FB.Layer(z0=z, er_eff=e, width_mm=w, cu_um=c, tand=tand) for z, e, w, c in (o, i))
    out = {"F.Cu": lo, "B.Cu": lo, "In2.Cu": li, "In7.Cu": li}
    for w, z in IN_CK_WIDE.items() if clock else ():
        out["In2.Cu@%.3f" % w] = out["In7.Cu@%.3f" % w] = replace(li, z0=z, width_mm=w)
    return out


def driver(v, rise, rate):
    return FB.Driver(r=R_DRV, v_high=v, rise_ps=rise, mb_z0=HOST_Z, mb_delay_ps=HOST_PS,
                     mb_loss_db_nyq=HOST_DB * math.sqrt(rate / 2 / 2.8e9))


class Channel:
    def __init__(self, path=BOARD):
        self.board = P.LoadBoard(path)
        rings.check(self.board)
        self.nets = {}
        # the strap net of the board itself decides which DRAM terminates
        ball = next(b for b, (n, _t) in D.X8.BALLS.items() if n == "CA_ODT")
        self.group_b = set()
        for k in range(1, 17):
            fp = self.board.FindFootprintByReference("U%d" % k)
            if any(p.GetNumber() == ball and p.GetNetname() == "VDDQ" for p in fp.Pads()):
                self.group_b.add("U%d" % k)
        ch = ["_A", "_B"]
        self.ca = ["CA%d%s" % (i, c) for c in ch for i in range(13)]
        self.cs = ["CS%d%s_N" % (i, c) for c in ch for i in range(2)]
        self.ck = ["CK%d%s_%s" % (i, c, s) for c in ch for i in range(2) for s in "PN"]
        self.dq = ["DQ%d%s" % (i, c) for c in ch for i in range(32)]
        for n in self.ca + self.cs + self.ck + self.dq:
            t = T.extract(self.board, n, "J1")
            if t["missing"] or not t["pads"]:
                raise SystemExit("%s does not reach %s" % (n, t["missing"] or "any DRAM"))
            self.nets[n] = t

    def refs(self, net):
        return [r for r in self.nets[net]["pads"] if r != "J1"]

    # -------------------------------------------------------------- CA, CS, CK
    def bus(self, net, mt, v=V_NOM, tand=0.02, ui_ck=1, group_b=None, odt=(math.inf, 80)):
        """Eyes of a CA or CS net: {ref: (eye tuple, pulse, dt)}. ui_ck = 1 or 2 (1N, 2N)."""
        _cio, _cck, ci, mask, _rx = SPEC[mt]
        tck = 2e-6 / mt
        ui = ui_ck * tck
        gb = self.group_b if group_b is None else group_b
        r_a, r_b = (math.inf, 40.0) if net.startswith("CS") else odt
        loads = {r: T.Load(ci, r_b if r in gb else r_a, PKG_PS, PKG_Z) for r in self.refs(net)}
        H = T.solve(self.nets[net], layers(tand), loads, driver(v, RISE_CA, 1 / tck), F, 1 / tck, C_VIA)
        out = {}
        for r, h in H.items():
            p, dt = T.pulse(h, F, DF, ui, RISE_CA, v)
            out[r] = (T.eye(p, dt, ui, mask), p, dt)
        return out

    def clock(self, mt, v=V_NOM, tand=0.02, odt=(math.inf, 40)):
        """{ref: (arrival ps of the crossing, differential peak to peak V, P - N skew ps)}; every pair is
        solved as two odd mode legs. A clock is one tone: amplitude at f = 1 / tCK."""
        _cio, cck, _ci, _m, _rx = SPEC[mt]
        tck = 2e-6 / mt
        out = {}
        for c in "AB":
            for rank in range(2):
                leg = []
                for s in "PN":
                    net = "CK%d_%s_%s" % (rank, c, s)
                    loads = {r: T.Load(cck, odt[1] if r in self.group_b else odt[0], PKG_PS, PKG_Z)
                             for r in self.refs(net)}
                    leg.append(T.solve(self.nets[net], layers(tand, True), loads,
                                       driver(v, RISE_CA, 1 / tck), F, 1 / tck, C_VIA))
                for r in leg[0]:
                    k = int(round(1 / tck / DF))
                    sigma = RISE_CA * 1e-12 / 1.683
                    edge = math.exp(-0.5 * (2 * math.pi / tck * sigma) ** 2)
                    amp = v * 4 / math.pi * edge * abs(leg[0][r][k] + leg[1][r][k])
                    arr = [T.arrival(g[r], F, DF, RISE_CA) for g in leg]
                    out[r] = (sum(arr) / 2, amp, arr[0] - arr[1])
        return out

    def ca_window(self, mt, v=V_NOM, tand=0.02, ui_ck=1, nets=None, odt=(math.inf, 80), ck_odt=None):
        """CA sampling windows against the clock of each DRAM, in ps after the 0.2 tCK
        mask is taken off: `bus` = one common CA delay per subchannel, `bit` = the
        controller deskews every CA pin. Plus the worst eye."""
        ck_odt = ck_odt or self.ck_best(mt, v, tand)
        ck = self.clock(mt, v, tand, ck_odt)
        tck = 2e6 / mt
        worst, wmin, bus, bit = None, 9.0, 1e9, 1e9
        per_net = {}
        for c in "AB":
            lo_all, hi_all = -1e9, 1e9
            for n in (nets or self.ca):
                if not n.endswith(c):
                    continue
                res = self.bus(n, mt, v, tand, ui_ck, odt=odt)
                lo, hi = -1e9, 1e9
                for r, (e, _p, _dt) in res.items():
                    if worst is None or e[0] < worst[0]:
                        worst = (e[0], n, r)
                    wmin = min(wmin, e[1])
                    if e[4] is None:
                        lo, hi = 0.0, -1e3
                        continue
                    lo = max(lo, e[4][0] * 1e12 - ck[r][0])
                    hi = min(hi, e[4][1] * 1e12 - ck[r][0])
                per_net[n] = (min(e[0] for e, _p, _d in res.values()), min(e[1] for e, _p, _d in res.values()),
                              hi - lo - T_CA_MASK * tck)
                lo_all, hi_all = max(lo_all, lo), min(hi_all, hi)
                bit = min(bit, hi - lo - T_CA_MASK * tck)
            bus = min(bus, hi_all - lo_all - T_CA_MASK * tck)
        return {"h": worst[0], "at": worst[1:], "w": wmin, "bus": bus, "bit": bit, "nets": per_net, "ck_odt": ck_odt,
                "ck_amp": min(a for _t, a, _s in ck.values()), "ck_skew": max(abs(s) for _t, _a, s in ck.values())}

    def ck_best(self, mt, v=V_NOM, tand=0.02):
        """RTT_CK set with the largest worst case clock amplitude."""
        return max(CK_ODT_SETS, key=lambda o: min(a for _t, a, _s in self.clock(mt, v, tand, o).values()))

    def ca_best(self, mt, v=V_NOM, tand=0.02, ui_ck=1):
        """ca_window with the RTT_CA set that leaves the widest per-pin window."""
        best = None
        ck_odt = self.ck_best(mt, v, tand)
        for odt in CA_ODT_SETS:
            r = self.ca_window(mt, v, tand, ui_ck, odt=odt, ck_odt=ck_odt)
            r["odt"] = odt
            if best is None or (r["bit"], r["h"]) > (best["bit"], best["h"]):
                best = r
        return best

    # -------------------------------------------------------------- DQ
    def dq_eye(self, net, mt, rank, odt, v=V_NOM, tand=0.02, read=False, dfe=True):
        cio, _cck, _ci, _m, rx = SPEC[mt]
        rate = mt * 1e6
        ui = 1 / rate
        refs = sorted(self.refs(net), key=lambda r: int(r[1:]))     # rank 0, rank 1
        target, other = refs[rank], refs[1 - rank]
        loads = {target: T.Load(cio, odt[0], PKG_PS, PKG_Z), other: T.Load(cio, odt[1], PKG_PS, PKG_Z)}
        drv = driver(v, RISE_DQ, rate)
        if read:
            H = T.solve(self.nets[net], layers(tand), loads, drv, F, rate, C_VIA, source=target,
                        host=T.Load(C_HOST, 40.0))["host"]
        else:
            H = T.solve(self.nets[net], layers(tand), loads, drv, F, rate, C_VIA)[target]
        p, dt = T.pulse(H, F, DF, ui, RISE_DQ, v)
        return T.eye(p, dt, ui, rx, DFE_TAPS if dfe else 0, DFE_MAX), p, dt

    def dq_worst(self, mt, nets, v=V_NOM, tand=0.02, read=False, dfe=True):
        """Best ODT set for the bus, judged by its worst net and rank (what the host's
        training looks for). Returns (height, width UI, net, rank, odt)."""
        best = None
        for odt in ODT_SETS:
            w = None
            wid = 9.0
            for n in nets:
                for rank in (0, 1):
                    e = self.dq_eye(n, mt, rank, odt, v, tand, read, dfe)[0]
                    wid = min(wid, e[1])
                    if w is None or e[0] < w[0]:
                        w = (e[0], n, rank)
            if best is None or w[0] > best[0]:
                best = (w[0], wid, w[1], w[2], odt)
        return best
