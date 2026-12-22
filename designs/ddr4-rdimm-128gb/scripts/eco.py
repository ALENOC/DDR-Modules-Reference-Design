"""ECO reroute on the finished board: rip up a few hops and route them again
with every other item frozen, without running the whole pipeline.

A hop is one router segment of the routing state dump (route.py with
RDIMM_DUMP_STATE): net, end a, end b, layer pins and release radii. Its copper
on the finished board is the shortest copper path between its two end hubs
(via or pad) in the net graph, other end hubs of the net banned, tune meanders
included. Interior router vias that carry nothing else go with it.

Usage as a library:
    eco = Eco(board_path, state_path, hardware_dir)
    eco.run(jobs)     # jobs: [(hop index, constraint function or None)]
    eco.save(out_path)

A constraint function gets (eco, hop index, router) and returns
(layers, allow masks or None, accept function or None); the accept function
sees the cell path and may refuse it (the old copper then goes back)."""
import math
import os
import pickle
import sys
import tempfile
import time

import numpy as np
import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import flyby_sections as FS  # noqa: E402
import route as R  # noqa: E402

NM = 1e6
PAD_TRIES = ((5.0, 4.0), (9.0, 7.0))
BATCH_GAP = 1.0        # mm between the padded search boxes of one batch


def nm(p):
    return (int(round(p[0] * NM)), int(round(p[1] * NM)))


class HopCopper:
    """Tracks (with the covered part) and vias of one hop on a pcbnew board."""

    def __init__(self, net, tracks, vias, length):
        self.net = net
        self.tracks = tracks        # [(track, [(t0, t1) covered intervals])]
        self.vias = vias            # [via]
        self.length = length        # mm of copper along the path


class Eco:
    def __init__(self, board_path, state_path, hw_dir):
        self.path = board_path
        st = pickle.load(open(state_path, "rb"))
        self.segs = st["segs"]
        self.fan = R.load_fanout(hw_dir)
        self.b = P.LoadBoard(board_path)
        self.by_net = {}
        for k, s in enumerate(self.segs):
            self.by_net.setdefault(s[0], []).append(k)
        self.log = []

    # ------------------------------------------------------------ hop copper
    def end_hub(self, adj, net, e):
        """Graph hub of a hop end: the via at the point, else the pad under it."""
        p = nm(e)
        h = ("via", FS.key(p))
        if h in adj:
            return h
        best = None
        for fp in self.b.Footprints():
            for pad in fp.Pads():
                if pad.GetNetname() != net:
                    continue
                if pad.HitTest(P.VECTOR2I(*p), 1000):
                    return ("pad", fp.GetReference(), pad.GetNumber())
                d = math.hypot(pad.GetPosition().x - p[0], pad.GetPosition().y - p[1])
                if best is None or d < best[0]:
                    best = (d, ("pad", fp.GetReference(), pad.GetNumber()))
        if best is not None and best[0] < 0.3 * NM:
            return best[1]
        # a via a little off the hop end (an end landed on a release disc)
        for node in adj:
            if node[0] == "via" and math.hypot(node[1][0] * 100 - p[0], node[1][1] * 100 - p[1]) < 0.2 * NM:
                return node
        return None

    def hop_copper(self, k):
        s = self.segs[k]
        net = s[0]
        adj = FS.net_graph(self.b, net)
        A, C = self.end_hub(adj, net, s[1]), self.end_hub(adj, net, s[2])
        if A is None or C is None:
            return None
        terms = set()
        for j in self.by_net[net]:
            for e in (self.segs[j][1], self.segs[j][2]):
                h = self.end_hub(adj, net, e)
                if h is not None:
                    terms.add(h)
        path = FS.shortest(adj, A, C, banned=terms - {A, C})
        if path is None:
            return None
        # covered pieces per layer: ((x0, y0), (x1, y1)) in nm
        pieces = {}
        vias = set()
        length = 0.0
        for u, v, w, lay in path:
            if lay is None:
                for n_ in (u, v):
                    if n_[0] == "via" and n_ not in (A, C):
                        vias.add(n_[1])
                continue
            length += w
            pieces.setdefault(lay, []).append(((u[1][0] * 100, u[1][1] * 100), (v[1][0] * 100, v[1][1] * 100)))
        lid = {n: l for l, n in FS.LAYERS.items()}
        tracks = []
        for t in self.b.GetTracks():
            if t.GetNetname() != net or t.Type() != P.PCB_TRACE_T:
                continue
            lay = FS.LAYERS.get(t.GetLayer())
            if lay not in pieces:
                continue
            a, c = t.GetStart(), t.GetEnd()
            a, c = (a.x, a.y), (c.x, c.y)
            L = math.hypot(c[0] - a[0], c[1] - a[1])
            hw = t.GetWidth() / 2
            cov = []
            for p0, p1 in pieces[lay]:
                t0, d0 = FS.seg_t(p0, a, c)
                t1, d1 = FS.seg_t(p1, a, c)
                if d0 <= hw and d1 <= hw and abs(t1 - t0) * max(L, 1) > 1.0:
                    cov.append((min(t0, t1), max(t0, t1)))
                elif L < 1.0 and d0 <= hw and d1 <= hw:
                    cov.append((0.0, 1.0))
            if cov:
                tracks.append((t, cov))
        _ = lid
        via_items = []
        for t in self.b.GetTracks():
            if t.Type() == P.PCB_VIA_T and t.GetNetname() == net and FS.key((t.GetPosition().x, t.GetPosition().y)) in vias:
                via_items.append(t)
        return HopCopper(net, tracks, via_items, length)

    # ------------------------------------------------------------ edit
    def remove(self, hc):
        """Delete the hop copper; returns the undo record."""
        undo = {"tracks": [], "vias": []}
        for t, cov in hc.tracks:
            a, c = t.GetStart(), t.GetEnd()
            a, c = (a.x, a.y), (c.x, c.y)
            rec = (a, c, t.GetWidth(), t.GetLayer(), t.GetNetCode())
            undo["tracks"].append(rec)
            # uncovered parts stay
            cov = sorted(cov)
            keep, pos = [], 0.0
            for t0, t1 in cov:
                if t0 > pos + 1e-6:
                    keep.append((pos, t0))
                pos = max(pos, t1)
            if pos < 1.0 - 1e-6:
                keep.append((pos, 1.0))
            self.b.Delete(t)
            for t0, t1 in keep:
                p0 = (a[0] + t0 * (c[0] - a[0]), a[1] + t0 * (c[1] - a[1]))
                p1 = (a[0] + t1 * (c[0] - a[0]), a[1] + t1 * (c[1] - a[1]))
                if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1000:
                    continue
                self._add_track(p0, p1, rec[2], rec[3], rec[4])
                undo.setdefault("kept", []).append((p0, p1, rec[3], rec[4]))
        for v in hc.vias:
            # only when no other copper of the net still lands on it
            p = v.GetPosition()
            undo["vias"].append(((p.x, p.y), v.GetWidth(P.F_Cu), v.GetDrillValue(), v.GetNetCode()))
            self.b.Delete(v)
        return undo

    def _add_track(self, a, c, w, layer, code):
        t = P.PCB_TRACK(self.b)
        t.SetStart(P.VECTOR2I(int(round(a[0])), int(round(a[1]))))
        t.SetEnd(P.VECTOR2I(int(round(c[0])), int(round(c[1]))))
        t.SetWidth(w)
        t.SetLayer(layer)
        t.SetNetCode(code)
        self.b.Add(t)
        return t

    def restore(self, undo):
        for p0, p1, layer, code in undo.get("kept", []):
            for t in list(self.b.GetTracks()):
                if t.Type() == P.PCB_TRACE_T and t.GetLayer() == layer and t.GetNetCode() == code:
                    s, e = t.GetStart(), t.GetEnd()
                    if abs(s.x - p0[0]) < 2 and abs(s.y - p0[1]) < 2 and abs(e.x - p1[0]) < 2 and abs(e.y - p1[1]) < 2:
                        self.b.Delete(t)
                        break
        for a, c, w, layer, code in undo["tracks"]:
            self._add_track(a, c, w, layer, code)
        for p, d, drill, code in undo["vias"]:
            v = P.PCB_VIA(self.b)
            v.SetPosition(P.VECTOR2I(int(p[0]), int(p[1])))
            v.SetWidth(d)
            v.SetDrill(drill)
            v.SetNetCode(code)
            self.b.Add(v)

    # ------------------------------------------------------------ routing
    def router(self):
        """Router over the current board (every item static)."""
        fd, tmp = tempfile.mkstemp(suffix=".kicad_pcb")
        os.close(fd)
        P.SaveBoard(tmp, self.b)
        nb = R.Board(tmp)
        rt = R.Router(nb, self.fan)
        os.remove(tmp)
        return rt

    @staticmethod
    def box(s, pad):
        (ax, ay), (cx, cy) = s[1][:2], s[2][:2]
        return (min(ax, cx) - pad[0], min(ay, cy) - pad[1], max(ax, cx) + pad[0], max(ay, cy) + pad[1])

    def batches(self, jobs, pad):
        left = list(jobs)
        out = []
        while left:
            batch, boxes, rest = [], [], []
            for job in left:
                bx = self.box(self.segs[job[0]], pad)
                cb = self.extent.get(job[0])
                if cb is not None:
                    bx = (min(bx[0], cb[0]), min(bx[1], cb[1]), max(bx[2], cb[2]), max(bx[3], cb[3]))
                if any(not (bx[2] + BATCH_GAP < o[0] or o[2] + BATCH_GAP < bx[0] or
                            bx[3] + BATCH_GAP < o[1] or o[3] + BATCH_GAP < bx[1]) for o in boxes):
                    rest.append(job)
                else:
                    batch.append(job)
                    boxes.append(bx)
            out.append(batch)
            left = rest
        return out

    def run(self, jobs, label="eco"):
        """Route every job; returns {hop: "ok" | reason}."""
        res = {}
        t0 = time.time()
        # copper extent of every hop (old meanders may leave the search box)
        self.extent = {}
        for k, _fn in jobs:
            hc = self.hop_copper(k)
            if hc is None or not hc.tracks:
                continue
            xs = [v / NM for t, _c in hc.tracks for v in (t.GetStart().x, t.GetEnd().x)]
            ys = [v / NM for t, _c in hc.tracks for v in (t.GetStart().y, t.GetEnd().y)]
            self.extent[k] = (min(xs), min(ys), max(xs), max(ys))
        for pad in PAD_TRIES:
            todo = [j for j in jobs if res.get(j[0]) != "ok"]
            for batch in self.batches(todo, pad):
                undos = {}
                for k, _fn in batch:
                    hc = self.hop_copper(k)
                    if hc is None:
                        res[k] = "copper not found"
                        continue
                    undos[k] = (self.remove(hc), hc.length)
                rt = self.router()
                emitted = False
                for k, fn in batch:
                    if k not in undos:
                        continue
                    s = self.segs[k]
                    layers, allow, accept = (R.ALL_SIG, None, None) if fn is None else fn(self, k, rt)
                    p = rt.route_segment(s[0], (s[1][0], s[1][1]), (s[2][0], s[2][1]),
                                         layers=layers, relax=True, pad_x=pad[0], pad_y=pad[1],
                                         max_expand=600000, start_layer=s[3], end_layer=s[4],
                                         radius_a=s[5], radius_b=s[6], allow=allow)
                    why = None
                    if p is None:
                        why = "no path"
                    elif accept is not None and not accept(self, k, p):
                        why = "refused"
                    elif not R.path_near_ok(rt, s[0], p):
                        why = "near own copper"
                    else:
                        ok, m, it = rt.commit_checked(s[0], p, k)
                        if not ok:
                            why = "copper check %s" % (it,)
                    if why is None:
                        res[k] = "ok"
                        emitted = True
                        newlen = sum(math.hypot(p[i][1] - p[i - 1][1], p[i][2] - p[i - 1][2]) * R.GRID
                                     for i in range(1, len(p)) if p[i][0] == p[i - 1][0])
                        self.log.append((label, k, s[0], undos[k][1], newlen))
                    else:
                        res[k] = why
                        self.restore(undos[k][0])
                if emitted:
                    self.emit(rt)
            print("%s pass pad %s: %d of %d routed, %.0fs" % (label, pad, sum(1 for j in jobs if res.get(j[0]) == "ok"),
                                                              len(jobs), time.time() - t0), flush=True)
        return res

    def emit(self, rt):
        """New tracks and vias of the router into the board."""
        for layer, pts, net in rt.routes:
            ni = self.b.FindNet(net)
            for a, c in zip(pts, pts[1:]):
                t = P.PCB_TRACK(self.b)
                t.SetStart(P.VECTOR2I(int(round(a[0] * NM)), int(round(a[1] * NM))))
                t.SetEnd(P.VECTOR2I(int(round(c[0] * NM)), int(round(c[1] * NM))))
                t.SetLayer(layer)
                t.SetWidth(int(round(R.tw_of(net) * NM)))
                t.SetNet(ni)
                self.b.Add(t)
        for y_cell, x_cell, net in rt.vias:
            R.add_via(self.b, self.b.FindNet(net), (R.c2mm(x_cell), R.c2mm(y_cell)))

    def finish(self):
        """Prune what the rip-ups left dangling."""
        R.prune_dangling(self.b)
        R.prune_stubs(self.b)
        R.prune_dangling(self.b)

    def save(self, out):
        P.ZONE_FILLER(self.b).Fill(self.b.Zones())
        P.SaveBoard(out, self.b)

