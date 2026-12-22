"""si_audit check 2 by ECO reroute: a signal via that joins a GND referenced
layer above In4 (F, In2: reference In1) to one below it (In6, In8: reference
In7) needs a GND via within 1.0 mm, and the DRAM address balls sit more than
1 mm from every VSS ball. Where no GND via fits, the hop that brings the
offending layer to the via is routed again so it lands on a layer whose
change is allowed (In3/In5 against VDD, or In9/B inside the courtyards),
and no new via of the hop makes a GND to GND change of its own.

Usage: gg_fix.py <board in> <state.pkl> <hardware dir> <board out>"""
import math
import os
import sys
import time

import numpy as np
import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eco as E  # noqa: E402
import gnd_stitch as GS  # noqa: E402
import route as R  # noqa: E402

TOP = {0, 1}          # F, In2: reference In1 (GND)
BOT = {4, 5}          # In6, In8: reference In7 (GND)
KEEP_R = 0.45         # mm around an end hub where a forbidden layer may not reach it
REACH = 1.0


def gg(layers):
    """True when the sorted layer set has a consecutive GND(In1) / GND(In7) pair."""
    ls = sorted(layers)
    return any((a in TOP and b in BOT) or (a in BOT and b in TOP) for a, b in zip(ls, ls[1:]))


class GndVias:
    def __init__(self, b):
        self.p = np.array([(t.GetPosition().x / 1e6, t.GetPosition().y / 1e6) for t in b.GetTracks()
                           if t.Type() == P.PCB_VIA_T and t.GetNetname() == "GND"])

    def near(self, x, y):
        return len(self.p) and float(np.hypot(self.p[:, 0] - x, self.p[:, 1] - y).min()) <= REACH


def layers_at(b, net, x, y, r=0.21):
    """Signal layers (router index) of the net's tracks ending at (x, y)."""
    out = set()
    for t in b.GetTracks():
        if t.Type() != P.PCB_TRACE_T or t.GetNetname() != net or t.GetLayer() not in R.LAYERS:
            continue
        for q in (t.GetStart(), t.GetEnd()):
            if math.hypot(q.x / 1e6 - x, q.y / 1e6 - y) <= r:
                out.add(R.LAYERS.index(t.GetLayer()))
    return out


def constraint(gv):
    def fn(eco, k, rt):
        s = eco.segs[k]
        allow = [np.ones((R.NY, R.NX), dtype=bool) for _ in R.LAYERS]
        for e in (s[1], s[2]):
            here = layers_at(eco.b, s[0], e[0], e[1])
            if gv.near(e[0], e[1]):
                continue
            cx, cy = R.mm2c(e[0]), R.mm2c(e[1])
            rr = int(math.ceil(KEEP_R / R.GRID))
            yy, xx = np.ogrid[-rr:rr + 1, -rr:rr + 1]
            disc = (yy * yy + xx * xx) <= rr * rr
            for li in range(len(R.LAYERS)):
                if gg(here | {li}):
                    sl = allow[li][cy - rr:cy + rr + 1, cx - rr:cx + rr + 1]
                    sl &= ~disc[:sl.shape[0], :sl.shape[1]]

        def accept(eco_, k_, path):
            # new vias of the hop: no GND to GND change away from a GND via
            for i in range(1, len(path)):
                if path[i][0] != path[i - 1][0]:
                    x, y = R.c2mm(path[i][2]), R.c2mm(path[i][1])
                    if gg({path[i][0], path[i - 1][0]}) and not gv.near(x, y):
                        return False
            # the ends: old copper there plus the layer the path arrives on
            for idx, e in ((0, s[1]), (-1, s[2])):
                if gv.near(e[0], e[1]):
                    continue
                if gg(layers_at(eco_.b, s[0], e[0], e[1]) | {path[idx][0]}):
                    return False
            return True
        return R.ALL_SIG, allow, accept
    return fn


def jobs_for(eco, bad, gv):
    """Hops to route again for the offending vias."""
    jobs = {}
    for net, x, y in bad:
        X, Y = x + R.OX, y + R.OY
        cand = []
        for k in eco.by_net.get(net, ()):
            s = eco.segs[k]
            for e in (s[1], s[2]):
                if math.hypot(e[0] - X, e[1] - Y) < 0.06:
                    cand.append(k)
        if not cand:
            # an interior router via: the hop that owns it
            for k in eco.by_net.get(net, ()):
                hc = eco.hop_copper(k)
                if hc and any(math.hypot(v.GetPosition().x / 1e6 - X, v.GetPosition().y / 1e6 - Y) < 0.06
                              for v in hc.vias):
                    cand.append(k)
        # prefer the hops that arrive on a lower GND layer (In6/In8): the
        # fan-out stub on F stays where it is
        here = layers_at(eco.b, net, X, Y)
        for k in cand:
            hc = eco.hop_copper(k)
            if hc is None:
                continue
            lays = set()
            for t, _cov in hc.tracks:
                for q in (t.GetStart(), t.GetEnd()):
                    if math.hypot(q.x / 1e6 - X, q.y / 1e6 - Y) <= 0.21:
                        lays.add(R.LAYERS.index(t.GetLayer()))
            if lays & BOT and here & TOP:
                jobs[k] = constraint(gv)
        if not any(k in jobs for k in cand):
            for k in cand[:1]:
                jobs[k] = constraint(gv)
    return [(k, fn) for k, fn in jobs.items()]


def main(src, state, hw, out):
    t0 = time.time()
    bad = GS.bad_changes(src)
    eco = E.Eco(src, state, hw)
    gv = GndVias(eco.b)
    jobs = jobs_for(eco, bad, gv)
    if os.environ.get("GG_LIMIT"):
        jobs = jobs[:int(os.environ["GG_LIMIT"])]
    print("gg fix: %d offending changes, %d hops to route again (%.0fs)" % (len(bad), len(jobs), time.time() - t0),
          flush=True)
    res = eco.run(jobs, "gg fix")
    eco.finish()
    eco.save(out)
    from collections import Counter
    print("gg fix: %s, %.0fs" % (dict(Counter(res.values())), time.time() - t0), flush=True)
    for label, k, net, old, new in eco.log:
        print("  %s hop %d: %.1f -> %.1f mm" % (net, k, old, new))


if __name__ == "__main__":
    main(*sys.argv[1:5])
