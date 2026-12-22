"""Warm start optimiser of the command/address chains on the routed board.

The full negotiation leaves some hops with long detours, and those few nets set the
CA window of the whole card side. This pass starts from the finished board and works
hop by hop: the hop is rerouted short, the CA hops it pushes are rerouted around it
with the PathFinder costs of negotiate.py, and the step is kept only when every
conflict is gone and the copper saved is more than the copper added. Clock pairs, DQ,
DQS and supplies never move. The new copper goes through the exact copper check
before it is written; a step with a rejected hop is taken back.

Open hops are closed first. OPEN lists the pairs of fan-out vias that may join the
two halves of a chain, tried in order.

Usage: ca_optimize.py <in.kicad_pcb> <out.kicad_pcb> [--open NET:ax,ay,cx,cy ...]
                      [--min-excess MM] [--budget S] [--first NET,NET]"""
import argparse
import json
import math
import os
import pickle
import re
import sys
import time

import numpy as np
import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eco as E  # noqa: E402
import flyby_sections as FS  # noqa: E402
import negotiate as N  # noqa: E402
import route as R  # noqa: E402

NM = 1e6
SOFT = re.compile(r"Q[AB]_")          # narrowed by --side
K_OFF = N._kernel(21)       # track footprint of copper that is off the routing grid


def _longest(cells):
    """Size of the largest 8-connected group of cells, a run of a track."""
    left, best = {tuple(c) for c in cells}, 0
    while left:
        st, n = [left.pop()], 0
        while st:
            y, x = st.pop()
            n += 1
            for d in ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)):
                q = (y + d[0], x + d[1])
                if q in left:
                    left.remove(q)
                    st.append(q)
        best = max(best, n)
    return best


def straight(s):
    return math.hypot(s[1][0] - s[2][0], s[1][1] - s[2][1])


class NetView:
    """The part of a board that belongs to one net, with the calls the hop search uses."""

    def __init__(self, tracks, fps):
        self._t, self._f = tracks, fps

    def GetTracks(self):
        return self._t

    def GetFootprints(self):
        return self._f

    Tracks, Footprints = GetTracks, GetFootprints


class Opt(E.Eco):
    def __init__(self, path, hw, order=None):
        self.t0 = time.time()
        self.path = path
        self.slack = {}
        self.fan = R.load_fanout(hw)
        self.b = P.LoadBoard(path)
        chains, _ = R.plan_nets(self.fan, R.pad_sites(self.b))
        self.segs = [(net, a, c, a[2], c[2], a[3], c[3]) for net, _f, _l, pts, _n in chains
                     for a, c in zip(pts, pts[1:]) if math.hypot(a[0] - c[0], a[1] - c[1]) >= 0.02]
        self.removed, self.order = set(), {}
        if order:
            self.order = json.load(open(order))
            self.reorder_segs(self.order)
        self.by_net = {}
        for k, s in enumerate(self.segs):
            self.by_net.setdefault(s[0], []).append(k)
        self.log = []

    def reorder_segs(self, chains):
        """Hop list of the nets whose DRAM order on the board differs from the plan."""
        for net, pads in chains.items():
            ks = [k for k, s in enumerate(self.segs) if s[0] == net]
            pts = [self.segs[ks[0]][1]] + [tuple(self.fan[tuple(p.split("|", 1))][:2]) + (None, None) for p in pads] + [
                self.segs[ks[-1]][2]]
            new = [(net, a, c, a[2], c[2], a[3], c[3]) for a, c in zip(pts, pts[1:])
                   if math.hypot(a[0] - c[0], a[1] - c[1]) >= 0.02]
            if len(new) != len(ks):
                raise SystemExit("%s: %d hops in the order file, %d planned" % (net, len(new), len(ks)))
            for k, n in zip(ks, new):
                self.segs[k] = n

    def undo(self, mark):
        """Take back every step after `mark` (from self.mark())."""
        n0, nseg, length, slack, removed, by_net = mark
        for _g, _m, saved, _l in reversed(self.steps[n0:]):
            for k, r in saved.items():
                self.neg.remove(k)
                if r is not None:
                    self.put(r)
        del self.steps[n0:], self.segs[nseg:]
        self.length, self.slack, self.removed, self.by_net = dict(length), dict(slack), set(removed), {
            n: list(v) for n, v in by_net.items()}

    def void_run(self, k):
        """Longest run of hop k over a void of its reference plane, mm."""
        r = self.neg.routes[k]
        best = 0
        if r.path is None:                     # copper of the start board: cells without order
            for l, t in r.tracks.items():
                m = R.VOID_MASKS[l][t[:, 0], t[:, 1]]
                best = max(best, _longest(t[m]))
            return best * R.GRID * 1.2
        # the antipads of the hop's own vias are holes in the plane too
        via = [(b[1], b[2]) for a, b in zip(r.path, r.path[1:]) if a[0] != b[0]] + [r.path[0][1:], r.path[-1][1:]]
        run = 0.0
        for a, b in zip([None] + r.path[:-1], r.path):
            on = R.VOID_MASKS[b[0]][b[1], b[2]] or any(math.hypot(b[1] - y, b[2] - x) < 5.5 for y, x in via)
            if not on or a is None or a[0] != b[0]:
                run = 0.0
                continue
            run += math.hypot(a[1] - b[1], a[2] - b[2])
            best = max(best, run)
        return best * R.GRID

    def devoid(self, audit, limit=0.92):
        """Reroute the hops the audit (check 1) finds over a plane void for more than 1 mm."""
        runs = json.load(open(audit))["data"]["void_runs"]
        void0 = self.neg.void.copy()
        lid = {n: i for i, n in enumerate(["F.Cu", "In2.Cu", "In4.Cu", "In6.Cu", "In7.Cu", "In9.Cu", "In11.Cu", "B.Cu"])}
        done = 0
        for v in sorted(runs, key=lambda v: -v["length_mm"]):
            y, x, l = R.mm2c(v["at"][1] + R.OY), R.mm2c(v["at"][0] + R.OX), lid[v["layer"]]
            ks = [(np.abs(self.neg.routes[k].tracks[l] - (y, x)).max(axis=1).min(), k) for k in self.by_net[v["net"]]
                  if k in self.neg.routes and l in self.neg.routes[k].tracks]
            if not ks or min(ks)[0] > 12:
                self.say("void %s %s: hop not found" % (v["net"], v["layer"]))
                continue
            # the run may lie on either hop that meets there: the one with more void moves
            k = max((k for d, k in ks if d <= 12), key=self.void_run)
            was, m = self.length[k], self.mark()
            for gain, mv, sec in ((10.0, 14, 25.0), (20.0, 70, 120.0)):
                self.neg.void = void0 * gain
                g = self.step(k, was + 2.5, its=400, cap_moved=mv, secs=sec, min_gain=-8.0)
                self.neg.void = void0
                if g is None:
                    continue
                moved = self.steps[-1][1]
                bad = [q for q in moved if self.void_run(q) > (limit if q == k else 1.0)]
                if not bad:
                    done += 1
                    break
                self.why = "still over a void: " + " ".join("%s %.2f" % (self.segs[q][0], self.void_run(q)) for q in bad[:4])
                self.undo(m)
                g = None
            self.say("void %-8s %-6s %.2f mm: %s" % (v["net"], v["layer"], v["length_mm"], "cleared, hop %.1f -> %.1f mm" % (
                was, self.length[k]) if g is not None else "stays, %s" % (str(self.why)[:120],)))
        self.say("%d of %d void runs cleared" % (done, len(runs)))

    def mark(self):
        return (len(self.steps), len(self.segs), dict(self.length), dict(self.slack), set(self.removed),
                {n: list(v) for n, v in self.by_net.items()})

    def coupled(self, k):
        """mm of hop k with another net's track within 0.3 mm on the same layer."""
        r = self.neg.routes[k]
        same = [o for o in self.neg.by_net[r.net]]
        for o in same:
            self.neg._apply_si(o, -1)
        n = sum(int((self.neg.CP[l][t[:, 0], t[:, 1]] > 0).sum()) for l, t in r.tracks.items())
        for o in same:
            self.neg._apply_si(o, 1)
        return n * R.GRID

    def quiet(self, nets, floor=2.0):
        """Reroute the hops of these nets that run longest next to other tracks, with a
        high cost on that. Kept when the coupled length of the hop drops by a third and no
        other hop of the listed nets gets worse."""
        for net in nets:
            for c0, k in sorted(((self.coupled(k), k) for k in self.by_net[net] if k in self.neg.routes), reverse=True):
                if c0 < floor:
                    break
                others = {q: self.coupled(q) for n in nets for q in self.by_net[n] if q in self.neg.routes and q != k}
                was, m, keep = self.length[k], self.mark(), R.W_CP
                got = None
                for w, mv, sec in ((4.0, 14, 25.0), (8.0, 40, 60.0)):
                    R.W_CP = w
                    g = self.step(k, was + 2.0, its=200, cap_moved=mv, secs=sec, min_gain=-6.0)
                    R.W_CP = keep
                    if g is None:
                        continue
                    c1 = self.coupled(k)
                    worse = sum(max(0.0, self.coupled(q) - c) for q, c in others.items() if q in self.neg.routes)
                    if c1 <= 0.67 * c0 and worse < 0.5 * (c0 - c1):
                        got = c1
                        break
                    self.undo(m)
                    self.why = "coupled %.1f -> %.1f mm, others +%.1f mm" % (c0, c1, worse)
                self.say("quiet %-8s hop %d: %s" % (net, k, "coupled %.1f -> %.1f mm, copper %.1f -> %.1f mm" % (
                    c0, got, was, self.length[k]) if got is not None else "stays at %.1f mm, %s" % (c0, str(self.why)[:140])))

    def match_pair(self, pair, tol=1.0):
        """Shorten the longer leg of every clock hop whose P and N copper differ."""
        p, n = self.by_net[pair + "_P"], self.by_net[pair + "_N"]
        if len(p) != len(n):
            self.say("%s: P and N have different hops" % pair)
            return
        jobs = sorted(((abs(self.length.get(a, 0) - self.length.get(b, 0)), i) for i, (a, b) in enumerate(zip(p, n))
                       if i < len(p) - 1 or pair.startswith("DQS")), reverse=True)
        for diff, i in jobs:
            if diff < tol:
                break
            k, o = (p[i], n[i]) if self.length.get(p[i], 0) > self.length.get(n[i], 0) else (n[i], p[i])
            if k not in self.neg.routes:
                continue
            was, ref, d = self.length[k], self.length.get(o, 0.0), straight(self.segs[k])
            for lim, mv, sec in ((max(ref + 0.5, 1.08 * d), 20, 40.0), (max(ref + 0.5, 1.08 * d), 100, 300.0), (max(ref + 1.0, 1.15 * d + 1), 50, 90.0),
                                 (0.5 * (was + max(ref, d)), 60, 90.0)):
                if self.step(k, lim, its=250, cap_moved=mv, secs=sec, min_gain=0.8) is not None:
                    break
            self.say("%s hop %d: %.1f against %.1f mm -> %.1f mm" % (self.segs[k][0], i, was, ref, self.length[k]))

    def flip_columns(self, net, secs=60.0):
        """Visit the two DRAMs of a column in the other order where that shortens the chain.
        One column at a time: the hop inside the pair stays, the hop into the column and
        the hop out of it are replaced, both or none."""
        ks = list(self.by_net[net])
        if len(ks) != 19:
            self.say("%s has %d hops, no pairs to flip" % (net, len(ks)))
            return
        pts = [self.segs[ks[0]][1]] + [self.segs[k][2] for k in ks]
        site = {(round(v[0], 3), round(v[1], 3)): k for k, v in self.fan.items()}
        tried, total0 = set(), sum(self.length.get(k, 0.0) for k in ks)

        def dist(p, q):
            return math.hypot(p[0] - q[0], p[1] - q[1])
        while True:
            best = None
            for c in range(9):
                i = 1 + 2 * c
                new = dist(pts[i - 1], pts[i + 1]) + dist(pts[i], pts[i + 2])
                gain = self.length.get(ks[i - 1], 0.0) + self.length.get(ks[i + 1], 0.0) - 1.25 * new - 1.0
                if gain > 3.0 and (c, tuple(pts[i - 1][:2]), tuple(pts[i + 2][:2])) not in tried and (
                        best is None or gain > best[0]):
                    best = (gain, c)
            if best is None:
                break
            c, i = best[1], 1 + 2 * best[1]
            tried.add((c, tuple(pts[i - 1][:2]), tuple(pts[i + 2][:2])))
            m = self.mark()
            old = [ks[i - 1], ks[i + 1]]
            routes = {k: self.neg.routes.get(k) for k in old}
            before = sum(self.length.get(k, 0.0) for k in old)
            for k in old:
                self.neg.remove(k)
            new, ok = [], True
            for p, q in sorted(((pts[i - 1], pts[i + 1]), (pts[i], pts[i + 2])), key=lambda e: -dist(*e)):
                self.segs.append((net, p, q, p[2], q[2], p[3], q[3]))
                k, d = len(self.segs) - 1, dist(p, q)
                new.append((p, k))
                if not any(self.step(k, f * d + add, its=200, cap_moved=mv, secs=secs) is not None
                           for f, add, mv in ((1.2, 2.0, 24), (1.6, 6.0, 45))):
                    ok = False
                    break
            after = sum(self.length.get(k, 0.0) for _p, k in new)
            if not ok or after > before - 2.0:
                self.undo(m)
                for k, r in routes.items():
                    if r is not None:
                        self.put(r)
                self.say("flip %s column %d: %s" % (net, c, "%.1f -> %.1f mm, no gain" % (before, after) if ok else "no way"))
                continue
            for k in old:
                self.length.pop(k, None)
                if k in self.old:
                    self.removed.add(k)
            ids = {id(p): k for p, k in new}
            ks[i - 1], ks[i + 1] = ids[id(pts[i - 1])], ids[id(pts[i])]
            pts[i], pts[i + 1] = pts[i + 1], pts[i]
            self.by_net[net] = list(ks)
            if net in self.slack:
                self.slack[net] += before
            self.say("flip %s column %d: %.1f -> %.1f mm" % (net, c, before, after))
        self.order[net] = ["|".join(site[round(p[0], 3), round(p[1], 3)]) for p in pts[1:-1]]
        self.say("%s: chain copper %.1f -> %.1f mm" % (net, total0, sum(self.length.get(k, 0.0) for k in ks)))

    def say(self, *a):
        print("[%4.0f s]" % (time.time() - self.t0), *a, flush=True)

    # ------------------------------------------------- copper of all soft hops
    def collect(self):
        """Copper of every soft hop."""
        graphs, orig, full = {}, FS.net_graph, self.b
        tr, fp = {}, {}
        for t in full.GetTracks():
            tr.setdefault(t.GetNetname(), []).append(t)
        for f in full.GetFootprints():
            for n in {p.GetNetname() for p in f.Pads()}:
                fp.setdefault(n, []).append(f)
        FS.net_graph = lambda b, net: graphs.setdefault(net, None) or graphs.__setitem__(net, orig(b, net)) or graphs[net]
        try:
            self.old = {}
            for k, s in enumerate(self.segs):
                if SOFT.match(s[0]):
                    self.b = NetView(tr.get(s[0], []), fp.get(s[0], []))
                    hc = self.hop_copper(k)
                    if hc is not None and (hc.tracks or hc.vias):
                        self.old[k] = hc
        finally:
            FS.net_graph = orig
            self.b = full
        self.guard_shared(tr, fp, full)
        self.say("%d CA hops with copper" % len(self.old))

    def guard_shared(self, tr, fp, full):
        """A planned hop without copper of its own runs through the site of another DRAM, or
        starts on a ball that has no via. Its copper is found with those rules relaxed and
        is never deleted, so that the hops around it can still move."""
        site = {(round(v[0], 3), round(v[1], 3)): k for k, v in self.fan.items()}
        self.guard, self.vguard, lost = {}, set(), []
        for net, ks in self.by_net.items():
            if not SOFT.match(net):
                continue
            for k in ks:
                if k in self.old:
                    continue
                self.b = NetView(tr.get(net, []), fp.get(net, []))
                keep = self.by_net[net]
                self.by_net[net] = [k]
                hub = self.end_hub

                def by_ball(adj, n, e, hub=hub):
                    h = hub(adj, n, e)
                    if h is None and (round(e[0], 3), round(e[1], 3)) in site:
                        ref, ball = site[round(e[0], 3), round(e[1], 3)]
                        h = ("pad", ref, ball) if ("pad", ref, ball) in adj else None
                    return h
                self.end_hub = by_ball
                hc = self.hop_copper(k)
                del self.end_hub
                self.by_net[net] = keep
                if hc is None:
                    lost.append("%s:%d" % (net, k))
                    continue
                for t, c in hc.tracks:
                    self.guard.setdefault(t.m_Uuid.AsString(), []).extend(c)
                self.vguard.update(v.m_Uuid.AsString() for v in hc.vias)
        self.b = full
        self.length = {k: hc.length for k, hc in self.old.items()}
        self.say("%d tracks guarded for hops without a path of their own%s" % (
            len(self.guard), ", not found: " + " ".join(lost) if lost else ""))

    def strip(self, board, hops):
        """Delete the copper of `hops` from a board loaded from self.path. Copper that a
        hop outside the list also uses (a shared stub) stays."""
        cov, vias, used, vused = {}, set(), {u: list(c) for u, c in self.guard.items()}, set(self.vguard)
        hops = set(hops)
        for k, hc in self.old.items():
            if k not in hops:
                for t, c in hc.tracks:
                    used.setdefault(t.m_Uuid.AsString(), []).extend(c)
                vused.update(v.m_Uuid.AsString() for v in hc.vias)
        for k in hops:
            hc = self.old[k]
            for t, c in hc.tracks:
                cov.setdefault(t.m_Uuid.AsString(), []).extend(c)
            vias.update(v.m_Uuid.AsString() for v in hc.vias)
        vias -= vused
        for t in list(board.GetTracks()):
            u = t.m_Uuid.AsString()
            if u in vias:
                board.Delete(t)
            elif u in cov:
                s, e = P.VECTOR2I(t.GetStart()), P.VECTOR2I(t.GetEnd())
                pos, keep = 0.0, []
                for a, c in sorted(cov[u]):
                    if a > pos + 1e-6:
                        keep.append((pos, a))
                    pos = max(pos, c)
                if pos < 1 - 1e-6:
                    keep.append((pos, 1.0))
                merged = []
                for a, c in sorted(keep + used.get(u, [])):
                    if merged and a <= merged[-1][1] + 1e-6:
                        merged[-1][1] = max(merged[-1][1], c)
                    else:
                        merged.append([a, c])
                keep = merged
                w, lay, ni = t.GetWidth(), t.GetLayer(), t.GetNet()
                board.Delete(t)
                for a, c in keep:
                    p, q = (P.VECTOR2I(int(round(s.x + x * (e.x - s.x))), int(round(s.y + x * (e.y - s.y)))) for x in (a, c))
                    if math.hypot(p.x - q.x, p.y - q.y) < 1000:
                        continue
                    n = P.PCB_TRACK(board)
                    n.SetStart(p)
                    n.SetEnd(q)
                    n.SetWidth(w)
                    n.SetLayer(lay)
                    n.SetNet(ni)
                    board.Add(n)

    def router_of(self, board):
        keep, self.b = self.b, board
        rt = self.router()
        self.b = keep
        return rt

    # --------------------------------------------------------- negotiator state
    def start(self):
        lid = {n: i for i, n in enumerate(R.LAYERS)}
        bare = P.LoadBoard(self.path)
        self.strip(bare, list(self.old))
        R.VOID_MASKS = R.ref_void_masks(self.path)
        self.neg = N.Neg(R, self.router_of(bare))
        for k, hc in self.old.items():
            on, off = {}, {}
            for t, cov in hc.tracks:
                s, e = t.GetStart(), t.GetEnd()
                L = math.hypot(e.x - s.x, e.y - s.y)
                n = max(1, int(math.ceil(L / NM / R.GRID)))
                grid = all(abs(v / 50000 - round(v / 50000)) < 0.02 for v in (s.x, s.y, e.x, e.y)) and (
                    s.x == e.x or s.y == e.y or abs(abs(s.x - e.x) - abs(s.y - e.y)) < 2000)
                dst = (on if grid else off).setdefault(lid[t.GetLayer()], set())
                for a, c in cov:
                    for i in range(n + 1):
                        u = a + (c - a) * i / n
                        dst.add((R.mm2c((s.y + u * (e.y - s.y)) / NM), R.mm2c((s.x + u * (e.x - s.x)) / NM)))
            self.put_old(k, on, off, [(R.mm2c(v.GetPosition().y / NM), R.mm2c(v.GetPosition().x / NM)) for v in hc.vias])
        self.say("negotiator ready")

    def put_old(self, k, on, off, vias):
        neg, r = self.neg, N.Route()
        r.hop, r.net, r.path = k, self.segs[k][0], None
        r.tracks = {l: np.array(sorted(on.get(l, set()) | off.get(l, set())), dtype=np.int64)
                    for l in set(on) | set(off)}
        r.vias = np.array(sorted(set(vias)), dtype=np.int64).reshape(-1, 2)
        kv = N.K_TV_CLK if r.net in R.CLOCK_NETS else N.K_TV
        vf = neg._foot(r.vias[:, 0], r.vias[:, 1], kv) if len(r.vias) else None
        r.tr, r.ov, r.cp = {}, {}, {}
        for l in range(neg.NL):
            parts = [] if vf is None else [vf]
            for src, K in ((on, N.K_TT_CLK if r.net in R.CLOCK_NETS else N.K_TT), (off, K_OFF)):
                if src.get(l):
                    a = np.array(sorted(src[l]), dtype=np.int64)
                    parts.append(neg._foot(a[:, 0], a[:, 1], K))
            if parts:
                r.tr[l] = np.unique(np.concatenate(parts))
        for l, t in r.tracks.items():
            if l in N.PARTNER_L:
                r.ov[l] = neg._foot(t[:, 0], t[:, 1], N.K_BR)
            r.cp[l] = neg._foot(t[:, 0], t[:, 1], N.K_CP)
        cells = np.unique(np.concatenate(list(r.tracks.values()) + [r.vias]), axis=0)
        r.vt = neg._foot(cells[:, 0], cells[:, 1], kv)
        r.vv = neg._foot(r.vias[:, 0], r.vias[:, 1], N.K_VV) if len(r.vias) else None
        self.put(r)

    def put(self, r):
        self.neg._apply(r, 1)
        self.neg.routes[r.hop] = r
        self.neg.by_net.setdefault(r.net, []).append(r)

    def clashes(self, hops):
        """{hop: cells} of every hop in conflict with one of `hops`, bad cells, bad vias."""
        neg, NX = self.neg, R.NX
        per, bad, badv = {}, {}, set()
        tm = {l: np.zeros(R.NY * NX, bool) for l in range(neg.NL)}
        by_net = {}
        for k in hops:
            by_net.setdefault(neg.routes[k].net, []).append(neg.routes[k])
        for net, rs in by_net.items():
            same = list(neg.by_net[net])
            for r in same:
                neg._apply(r, -1)
            for r in rs:
                n = 0
                for l, t in r.tracks.items():
                    f = t[:, 0] * NX + t[:, 1]
                    m = neg.TR[l].reshape(-1)[f] > 0
                    if m.any():
                        n += int(m.sum())
                        bad.setdefault(l, set()).update(f[m].tolist())
                if len(r.vias):
                    f = r.vias[:, 0] * NX + r.vias[:, 1]
                    m = (neg.VT.reshape(-1)[f] > 0) | (neg.VV.reshape(-1)[f] > 0)
                    n += int(m.sum())
                    badv.update(f[m].tolist())
                if n:
                    per[r.hop] = n
            for r in same:
                neg._apply(r, 1)
            # who sits in the footprint of these hops
            vt, vv = np.zeros(R.NY * NX, bool), np.zeros(R.NY * NX, bool)
            for r in rs:
                for l, idx in r.tr.items():
                    tm[l][idx] = True
                vt[r.vt] = True
                if r.vv is not None:
                    vv[r.vv] = True
            for o in neg.routes.values():
                if o.net == net:
                    continue
                n = sum(int(tm[l][t[:, 0] * NX + t[:, 1]].sum()) for l, t in o.tracks.items() if l in tm)
                if len(o.vias):
                    f = o.vias[:, 0] * NX + o.vias[:, 1]
                    n += int((vt[f] | vv[f]).sum())
                if n:
                    per[o.hop] = max(n, per.get(o.hop, 0))
            for r in rs:
                for l, idx in r.tr.items():
                    tm[l][idx] = False
        return per, bad, badv

    def cap(self, k):
        d = straight(self.segs[k])
        room = self.slack.get(self.segs[k][0], 0.0)
        if room > 3.0:
            return max(1.3 * d + 3.0, self.length.get(k, 0.0) + min(room - 2.0, 32.0))
        if not re.match("Q[AB]_", self.segs[k][0]):
            return self.length.get(k, 0.0) + 2.0
        return max(1.3 * d + 3.0, min(self.length.get(k, 0.0) + 2.0, 1.6 * d + 8.0))

    # --------------------------------------------------------------- one step
    def step(self, goal, limit, its=60, cap_moved=14, secs=20.0, min_gain=2.0):
        """Reroute `goal` within `limit` mm; returns the gain in mm or None."""
        neg = self.neg
        saved = {goal: neg.routes.get(goal)}
        len0 = dict(self.length)
        neg.hist[:] = 0
        neg.histv[:] = 0
        todo, pf, moved = [goal], 1.0, {goal}
        ok = False
        best, stall = 1e9, 0
        t1 = time.time()
        for it in range(its):
            if time.time() - t1 > secs:
                break
            for k in todo:
                prev = neg.routes.get(k)
                neg.remove(k)
                c = limit if k == goal else self.cap(k)
                p = neg.route_hop(k, self.segs[k], pf, 8.0, 6.0, soft_cap=c, soft_cost=2.0, max_expand=1_500_000)
                if p is None:
                    p = neg.route_hop(k, self.segs[k], pf, 16.0, 12.0, soft_cap=c, soft_cost=2.0, max_expand=6_000_000)
                if p is None:
                    if prev is None:
                        todo = None
                        break
                    self.put(prev)          # nowhere to go: it stays, the others have to move
                    continue
                neg.add(k, self.segs[k][0], p)
                self.length[k] = R.path_len_mm(p)
            if todo is None:
                break
            per, bad, badv = self.clashes(moved)
            if not per:
                ok = True
                break
            for k in per:
                if k not in moved:
                    saved[k] = neg.routes[k]
                    moved.add(k)
            if len(moved) > cap_moved:
                break
            n = sum(per.values())
            best, stall = (n, 0) if n < best else (best, stall + 1)
            if goal in self.length and goal in len0 and stall > (200 if secs > 60 else 14):
                break
            neg.add_history(bad, badv, 1.0)
            pf = min(pf * 1.3, 200.0)
            todo = sorted(per, key=lambda k: (k == goal, per[k]))
        self.why = "no path" if todo is None else {self.segs[k][0] + ":%d" % k: v for k, v in per.items()} if not ok else "converged"
        self.why = (it, len(moved), self.why)
        gain = None
        if ok:
            gain = sum(len0.get(k, 0.0) - self.length[k] for k in moved)
            # DQ hops stay within the length tolerance; no other hop may end up with a detour worse than it had, beyond the cap
            if any(self.length[k] > max(self.cap(k), len0.get(k, 0.0)) + (3.0 if re.match("Q[AB]_", self.segs[k][0]) else 0.5)
                   for k in moved if k != goal):
                self.why = (it, len(moved), "too long: " + " ".join(
                    "%s:%d %.1f>%.1f" % (self.segs[k][0], k, self.length[k], max(self.cap(k), len0.get(k, 0.0)))
                    for k in moved if k != goal and self.length[k] > max(self.cap(k), len0.get(k, 0.0)) + 0.5))
                gain = None
            if self.slack and gain is not None:
                # what counts is the net without room; the others pay from their budget
                grow = {}
                for k in moved:
                    n = self.segs[k][0]
                    grow[n] = grow.get(n, 0.0) + self.length[k] - len0.get(k, self.length[k])
                over = sum(max(0.0, g - max(0.0, self.slack.get(n, 0.0))) for n, g in grow.items() if g > 0.5)
                gain = len0.get(goal, self.length[goal]) - self.length[goal] - 1.5 * over
            if goal in len0 and (gain is None or gain < min_gain):
                gain = None
        if gain is None:
            for k, r in saved.items():
                neg.remove(k)
                if r is not None:
                    self.put(r)
            self.length = len0
            return None
        for k in moved:
            n = self.segs[k][0]
            if n in self.slack:
                self.slack[n] -= self.length[k] - len0.get(k, self.length[k])
        self.steps.append((goal, moved, saved, len0))
        return gain

    def tidy(self, nets):
        """Delete dead ends of the given nets: tracks with an end that touches nothing
        and vias left with one track layer and no pad. Same rule as route.prune_dangling,
        on the few nets that changed."""
        gone = 0
        for net in sorted(nets):
            trk, via, pads = {}, {}, [p for p in self.b.GetPads() if p.GetNetname() == net]
            for t in self.b.GetTracks():
                if t.GetNetname() == net:
                    (via if t.Type() == P.PCB_VIA_T else trk)[t.m_Uuid.AsString()] = t
            seg = {u: (t.GetLayer(), t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y, t.GetWidth() / 2)
                   for u, t in trk.items()}
            vp = {u: (v.GetPosition().x, v.GetPosition().y, v.GetWidth(P.F_Cu) / 2) for u, v in via.items()}

            def on_track(u, lay, x, y):
                for o, (l, x0, y0, x1, y1, h) in seg.items():
                    if o == u or l != lay or x < min(x0, x1) - h or x > max(x0, x1) + h or y < min(y0, y1) - h or y > max(y0, y1) + h:
                        continue
                    L = (x1 - x0) ** 2 + (y1 - y0) ** 2
                    k = 0 if L == 0 else max(0, min(1, ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / L))
                    if math.hypot(x - x0 - k * (x1 - x0), y - y0 - k * (y1 - y0)) <= h:
                        return True
                return False

            def held(u, lay, x, y):
                return (any(math.hypot(x - a, y - c) <= r for a, c, r in vp.values()) or on_track(u, lay, x, y)
                        or any(p.IsOnLayer(lay) and p.HitTest(P.VECTOR2I(x, y), 0) for p in pads))
            dead = []
            while True:
                bad = [u for u, (l, x0, y0, x1, y1, _h) in seg.items() if not (held(u, l, x0, y0) and held(u, l, x1, y1))]
                for u in bad:
                    del seg[u]
                lone = []
                for u, (a, c, r) in vp.items():
                    lays = {l for l, x0, y0, x1, y1, _h in seg.values()
                            if math.hypot(x0 - a, y0 - c) <= r or math.hypot(x1 - a, y1 - c) <= r}
                    if len(lays) <= 1 and not any(p.HitTest(P.VECTOR2I(a, c), 0) for p in pads):
                        lone.append(u)
                for u in lone:
                    del vp[u]
                dead += bad + lone
                if not bad and not lone:
                    break
            for u in dead:
                self.b.Delete(trk.get(u) or via[u])
            gone += len(dead)
        self.say("tidy: %d dead items removed on %d nets" % (gone, len(nets)))

    # ------------------------------------------------------------------ write
    def shared(self, k):
        """mm of the routed hop k that run within 0.1 mm of another hop of its net."""
        r = self.neg.routes[k]
        sib = [o for o in self.neg.by_net[r.net] if o.hop != k]
        n = 0
        for l, t in r.tracks.items():
            m = np.zeros(R.NY * R.NX, bool)
            for o in sib:
                if l in o.tracks:
                    m[self.neg._foot(o.tracks[l][:, 0], o.tracks[l][:, 1], N._kernel(4))] = True
            n += int(m[t[:, 0] * R.NX + t[:, 1]].sum())
        return n * R.GRID

    def unstub(self, sections, min_mm=2.5, budget=600.0, nets=()):
        """Shorten the stubs of a fly-by chain. A stub is copper that the hop into a DRAM and
        the hop out of it share: one of the two is rerouted with a cost on copper of its own net."""
        data = json.load(open(sections))
        fan = {k: (round(v[0], 3), round(v[1], 3)) for k, v in self.fan.items()}
        jobs = []
        chains = dict(data["nets"])
        for pair, e in data["clocks"].items():
            chains[pair + "_P"], chains[pair + "_N"] = {"": e["P"]}, {"": e["N"]}
        for net, sides in chains.items():
            for br in sides.values() if SOFT.match(net) and (not nets or net in nets) else ():
                for j, runs in (br.get("stubs") or {}).items():
                    mm = sum(x for t, x in runs if t != "via")
                    site = fan.get(tuple(br["pads"][int(j)].split("|", 1)))
                    if mm >= min_mm and site:
                        jobs.append((-mm, net, br["refs"][int(j)], site))
        t0, keep = time.time(), R.W_OWN
        for mm, net, ref, site in sorted(jobs):
            if time.time() - t0 > budget:
                break
            ks = [k for k in self.by_net[net] if k in self.neg.routes and any(
                math.hypot(e[0] - site[0], e[1] - site[1]) < 0.05 for e in (self.segs[k][1], self.segs[k][2]))]
            for k in sorted(ks, key=lambda k: -self.shared(k)):
                before = self.shared(k)
                if before < 1.5:
                    continue
                m = self.mark()
                R.W_OWN = 4.0
                g = self.step(k, self.length[k] + 3.0, cap_moved=100 if nets else 14, min_gain=-25.0 if nets else -4.0,
                              secs=300.0 if nets else 20.0, its=600 if nets else 60)
                R.W_OWN = keep
                if g is None:
                    if nets:
                        self.say("stub %s %s hop %d stays: %s" % (net, ref, k, str(self.why)[:300]))
                    continue
                if self.shared(k) > 0.5 * before:
                    self.undo(m)
                    continue
                self.say("stub %-8s %-4s %.1f mm: hop shares %.1f -> %.1f mm, copper %+.1f mm" % (
                    net, ref, -mm, before, self.shared(k), -g))
                break

    def save(self, dst):
        """Only the moved hops, for a later --merge with the other side."""
        with open(dst, "wb") as f:
            pickle.dump({"segs": self.segs, "removed": sorted(self.removed), "order": self.order, "paths": {k: r.path for k, r in self.neg.routes.items() if r.path is not None}}, f)
        self.say("saved %d moved hops in %d steps" % (sum(r.path is not None for r in self.neg.routes.values()), len(self.steps)))

    def write(self, dst):
        while True:
            moved = [k for k, r in self.neg.routes.items() if r.path is not None]
            out = P.LoadBoard(self.path)
            self.strip(out, [k for k in moved if k in self.old] + sorted(self.removed))
            rt = self.router_of(out)
            bad = []
            for k in sorted(moved):
                good, m, item = rt.commit_checked(self.segs[k][0], self.neg.routes[k].path, k)
                if not good:
                    bad.append(k)
                    self.say("copper check rejects %s %d: %.4f %s" % (self.segs[k][0], k, m, item))
            if not bad:
                break
            # take back the steps from the last one that touched a rejected hop
            i = max(n for n, (_g, mv, _s, _l) in enumerate(self.steps) if mv & set(bad))
            for goal, _mv, saved, len0 in reversed(self.steps[i:]):
                for k, r in saved.items():
                    self.neg.remove(k)
                    if r is not None:
                        self.put(r)
                self.length = len0
            self.say("took back %d steps" % (len(self.steps) - i))
            del self.steps[i:]
        self.b = out
        self.emit(rt)
        self.tidy({self.segs[k][0] for k in moved})
        P.SaveBoard(dst, self.b)
        self.say("written: %d hops rerouted in %d steps" % (len(moved), len(self.steps)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--open", action="append", default=[])
    ap.add_argument("--min-excess", type=float, default=6.0)
    ap.add_argument("--budget", type=float, default=1500)
    ap.add_argument("--first", default="")
    ap.add_argument("--side", choices="AB", help="move only this register side (QA_ or QB_ nets)")
    ap.add_argument("--save", action="store_true", help="dst is a pickle of the moved hops, not a board")
    ap.add_argument("--also", default="", help="regex of more nets that may be pushed aside (DQ)")
    ap.add_argument("--only", default="", help="work on the hops of these nets only, with a long search")
    ap.add_argument("--order", help="JSON {net: [ref|ball, ...]} of chains that differ from the plan")
    ap.add_argument("--swap", default="", help="nets whose DRAM columns may be visited in the other order")
    ap.add_argument("--clock", default="", help="clock or strobe pairs (Y0,DQS4) whose P and N hops are brought to the same length")
    ap.add_argument("--void", help="check1.json of si_audit.py: clear its void runs")
    ap.add_argument("--quiet", default="", help="nets whose hops move away from parallel neighbours")
    ap.add_argument("--slack", help="ca_slack.py result: nets with room may take the detours of nets without")
    ap.add_argument("--unstub", metavar="JSON", help="flyby sections of the board: shorten its stubs too")
    ap.add_argument("--merge", nargs="*", default=[], help="pickles to put on the board, no search")
    a = ap.parse_args()
    global SOFT
    if a.side:
        SOFT = re.compile("Q%s_" % a.side)
    if a.clock:
        a.also = "|".join(filter(None, [a.also, "(%s)_[PN]$" % "|".join(a.clock.split(","))]))
    if a.also:
        SOFT = re.compile("(%s|%s)" % (SOFT.pattern, a.also))
    o = Opt(a.src, os.path.join(HERE, "..", "hardware"), a.order)
    if a.slack:
        o.slack = json.load(open(a.slack))
        if not a.only:
            a.only = ",".join(n for n, v in o.slack.items() if v < 0)
    o.collect()
    if a.merge:
        merge(o, a.merge, a.dst)
        return
    o.start()
    o.steps = []
    done = set()
    for spec in a.open:
        net, xy = spec.split(":")
        if net in done:
            continue
        ax, ay, cx, cy = (float(v) for v in xy.split(","))
        o.segs.append((net, (ax, ay, None, None), (cx, cy, None, None), None, None, None, None))
        k = len(o.segs) - 1
        d = straight(o.segs[k])
        for lim, mv in ((1.3 * d + 4, 14), (2.0 * d + 10, 30), (3.0 * d + 20, 60)):
            g = o.step(k, lim, its=160, cap_moved=mv, secs=180.0)
            if g is not None:
                break
        o.say("open %s %s: %s" % (net, xy, "closed, %.1f mm" % o.length[k] if g is not None else "still open"))
        if g is not None:
            done.add(net)
    for pair in filter(None, a.clock.split(",")):
        o.match_pair(pair)
        if a.save:
            o.save(a.dst)
    for net in filter(None, a.swap.split(",")):
        o.flip_columns(net)
        if a.save:
            o.save(a.dst)
    if a.quiet:
        o.quiet([n for n in a.quiet.split(",") if n in o.by_net])
        if a.save:
            o.save(a.dst)
    if a.void:
        o.devoid(a.void)
    first = [n for n in a.first.split(",") if n]
    only = [n for n in a.only.split(",") if n]
    if a.unstub:
        o.unstub(a.unstub, nets=only)
    fails = {}
    for rnd in range(3):
        goals = [(o.segs[k][0] not in first, straight(o.segs[k]) - l, k) for k, l in o.length.items()
                 if (not only or o.segs[k][0] in only) and re.match("Q[AB]_", o.segs[k][0])
                 and l - straight(o.segs[k]) > a.min_excess and l > 1.3 * straight(o.segs[k]) + 2]
        n = 0
        if o.slack:
            goals = [(o.slack.get(o.segs[k][0], 0.0), ex, k) for _f, ex, k in goals]
        for _f, ex, k in sorted(goals):
            if time.time() - o.t0 > a.budget:
                break
            d, l = straight(o.segs[k]), o.length[k]
            if l - d <= a.min_excess or o.slack.get(o.segs[k][0], -1.0) > 4.0 or fails.get(k, 0) > rnd:
                continue
            for lim, mv in ((1.15 * d + 2, 14), (min(1.4 * d + 5, l - 3), 24)) if not only else (
                    (1.3 * d + 3, 60), (min(1.8 * d + 6, l - 3), 100)):
                g = o.step(k, lim, cap_moved=mv, **(dict(secs=300.0, its=600) if only else {}))
                if g is not None:
                    break
            if g is None:
                fails[k] = fails.get(k, 0) + 1
                if only:
                    o.say("%-9s hop %d stays at %.1f mm (straight %.1f): %s" % (o.segs[k][0], k, l, d, str(o.why)[:300]))
            else:
                n += 1
                o.say("%-9s %5.1f -> %5.1f mm (straight %.1f), net gain %.1f mm, %d hops moved" % (
                    o.segs[k][0], l, o.length[k], d, g, len(o.steps[-1][1])))
        o.say("round %d: %d of %d goals improved" % (rnd, n, len(goals)))
        if a.save:
            o.save(a.dst)
        if not n or time.time() - o.t0 > a.budget:
            break
    if a.save:
        o.save(a.dst)
    else:
        o.write(a.dst)


def merge(o, files, dst):
    """Put the moved hops of independent runs on the board. A hop whose new path does not
    pass the copper check, or that is frozen here, keeps its old copper."""
    todo, gone, order = {}, set(), dict(o.order)
    for f in files:
        d = pickle.load(open(f, "rb"))
        gone |= set(d.get("removed", ()))
        order.update(d.get("order", {}))
        for k, p in d["paths"].items():
            s = d["segs"][k]
            if s[0] in os.environ.get("CA_DROP", "").split(","):
                continue
            # CA_REBUILT: nets whose old copper was removed from the start board and routed again
            if s[0] not in os.environ.get("CA_REBUILT", "").split(",") and k < len(o.segs) and (
                    o.segs[k][0] == s[0]) and k not in o.old and k in o.by_net[s[0]]:
                o.say("%s %d is frozen, left out" % (s[0], k))
                continue
            todo[k if k < len(o.segs) else (f, k)] = (s, p)
    while True:
        out = P.LoadBoard(o.path)
        o.strip(out, [k for k in todo if k in o.old] + sorted(gone))
        rt = o.router_of(out)
        bad = []
        for n, (key, (s, p)) in enumerate(todo.items()):
            good, m, item = rt.commit_checked(s[0], p, n)
            if not good:
                bad.append(key)
                o.say("copper check rejects %s %s: %.4f %s" % (s[0], key, m, item))
        if not bad:
            break
        for key in bad:
            del todo[key]
    o.b = out
    o.emit(rt)
    o.tidy({s[0] for s, _p in todo.values()})
    P.SaveBoard(dst, o.b)
    json.dump(order, open(dst + ".order.json", "w"), indent=1)
    o.say("merged %d hops" % len(todo))


if __name__ == "__main__":
    main()
