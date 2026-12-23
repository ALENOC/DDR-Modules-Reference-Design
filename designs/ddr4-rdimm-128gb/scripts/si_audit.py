"""SI and EMI audit of the routed RDIMM board with numeric pass criteria.

usage: si_audit.py [--board PCB] [--chains JSON] [--out DIR] [--fill]
                   [--sections JSON] [--kisi-dir DIR] [--pdn-json JSON]

Every check prints PASS or FAIL with numbers and the worst offenders (net, layer,
location in card-local mm, origin at the top left of the outline) and writes
DIR/audit.json plus one JSON file per check. The board is read with pcbnew; if its
zones are not filled they are filled in memory with the project rules (--fill forces
it). Coordinates in the report are card local (board mm minus the gen_pcb origin).

Checks: 1 return path over plane splits, 2 layer change return path, 3 CA to CK skew,
4 DQ and DQS, 5 clock pairs, 6 crosstalk geometry, 7 impedance, 8 edge and EMI,
9 decoupling.

Criteria come from the Micron 3DS datasheet text (/tmp/dl_micron/m3ds.txt) where it
gives one; that text carries no numeric tIS/tIH/tDQSQ/tQH, so those budgets use JESD79-4
values that are stated as assumptions in the report. Everything labelled "design rule"
is a limit chosen for this module.
"""

import argparse
import json
import math
import os
import re
import subprocess
import sys
import time

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import pcbnew as P  # noqa: E402
import design as D  # noqa: E402
import gen_pcb as G  # noqa: E402
import flyby_sections as FS  # noqa: E402
import si_flyby as SF  # noqa: E402

DOCS = os.path.join(os.path.dirname(D.HERE), "docs")
OX, OY = G.OX, G.OY
SIG = SF.SIGNAL_LAYERS
LID = {"F.Cu": P.F_Cu, "In1.Cu": P.In1_Cu, "In2.Cu": P.In2_Cu, "In3.Cu": P.In3_Cu, "In4.Cu": P.In4_Cu,
       "In5.Cu": P.In5_Cu, "In6.Cu": P.In6_Cu, "In7.Cu": P.In7_Cu, "In8.Cu": P.In8_Cu,
       "In9.Cu": P.In9_Cu, "In10.Cu": P.In10_Cu, "In11.Cu": P.In11_Cu, "In12.Cu": P.In12_Cu, "B.Cu": P.B_Cu}
LNAME = {v: k for k, v in LID.items()}
REF = SF.REF_PLANE
PLANE_NET = {"In1.Cu": "GND", "In3.Cu": "GND", "In5.Cu": "VDD", "In8.Cu": "GND", "In10.Cu": "GND", "In12.Cu": "VPP"}
SUPPLY = set(G.SUPPLY_NETS)
GND_PLANES = ("In1.Cu", "In3.Cu", "In8.Cu", "In10.Cu")
STEP = 0.1          # mm, track sampling step


# ------------------------------------------------------------------ results
class Result:
    def __init__(self, num, name, criterion):
        self.num, self.name, self.criterion = num, name, criterion
        self.verdict = "PASS"
        self.value = ""
        self.worst = []
        self.notes = []
        self.data = {}

    def fail(self, cond):
        if cond:
            self.verdict = "FAIL"

    def line(self):
        return f"[{self.verdict}] {self.num}. {self.name}: {self.value} | criterion: {self.criterion}"

    def dump(self):
        return {"check": self.num, "name": self.name, "verdict": self.verdict, "value": self.value,
                "criterion": self.criterion, "worst": self.worst, "notes": self.notes, "data": self.data}


def loc(x, y):
    return f"({x:.2f}, {y:.2f})"


# ------------------------------------------------------------------ board data
class Board:
    """Copper of the board as numpy arrays, in card local mm."""

    def __init__(self, path, fill=False):
        self.path = path
        self.b = P.LoadBoard(path)
        zones = list(self.b.Zones())
        unfilled = any(not z.IsFilled() for z in zones if not z.GetIsRuleArea())
        if fill or unfilled:
            t = time.time()
            P.ZONE_FILLER(self.b).Fill(self.b.Zones())
            print(f"zones refilled in memory ({time.time() - t:.0f} s)")
        self._tracks()
        self._vias()
        self._parts()
        self._edge()
        self.planes = {}

    def _tracks(self):
        recs = {n: [] for n in SIG}
        self.net_of = {}
        for t in self.b.GetTracks():
            if t.GetClass() != "PCB_TRACK":
                continue
            lay = LNAME.get(t.GetLayer())
            if lay not in recs:
                continue
            a, c = t.GetStart(), t.GetEnd()
            recs[lay].append((a.x / 1e6 - OX, a.y / 1e6 - OY, c.x / 1e6 - OX, c.y / 1e6 - OY,
                              t.GetWidth() / 1e6, t.GetNetname()))
        self.tracks = {}
        for lay, rows in recs.items():
            arr = np.array([r[:5] for r in rows], float).reshape(-1, 5)
            self.tracks[lay] = {"xy": arr, "net": np.array([r[5] for r in rows], object)}

    def _vias(self):
        v = []
        for t in self.b.GetTracks():
            if t.GetClass() == "PCB_VIA":
                p = t.GetPosition()
                v.append((p.x / 1e6 - OX, p.y / 1e6 - OY, t.GetWidth(P.F_Cu) / 1e6,
                          t.GetDrillValue() / 1e6, t.GetNetname()))
        self.vias = v

    def _parts(self):
        self.parts = {}
        self.pads = []
        for fp in self.b.GetFootprints():
            ref = fp.GetReference()
            c = fp.GetPosition()
            bb = fp.GetBoundingBox(False)
            self.parts[ref] = {"x": c.x / 1e6 - OX, "y": c.y / 1e6 - OY, "value": fp.GetValue(),
                               "fp": str(fp.GetFPID().GetLibItemName()),
                               "bbox": (bb.GetX() / 1e6 - OX, bb.GetY() / 1e6 - OY,
                                        (bb.GetX() + bb.GetWidth()) / 1e6 - OX,
                                        (bb.GetY() + bb.GetHeight()) / 1e6 - OY),
                               "back": fp.IsFlipped()}
            for p in fp.Pads():
                q = p.GetPosition()
                self.pads.append((ref, p.GetNumber(), q.x / 1e6 - OX, q.y / 1e6 - OY, p.GetNetname()))

    def _edge(self):
        segs = []
        for d in self.b.GetDrawings():
            if d.GetLayer() == P.Edge_Cuts:
                a, c = d.GetStart(), d.GetEnd()
                segs.append((a.x / 1e6 - OX, a.y / 1e6 - OY, c.x / 1e6 - OX, c.y / 1e6 - OY))
        self.edge = np.array(segs, float)
        bb = self.b.GetBoardEdgesBoundingBox()
        self.bbox = (bb.GetX() / 1e6 - OX, bb.GetY() / 1e6 - OY,
                     (bb.GetX() + bb.GetWidth()) / 1e6 - OX, (bb.GetY() + bb.GetHeight()) / 1e6 - OY)

    # ---- planes
    def plane(self, lay, res=0.05):
        """Raster of the filled reference plane: codes (0 = no copper), net names, the
        outer outlines in mm."""
        if lay in self.planes:
            return self.planes[lay]
        x0, y0, x1, y1 = self.bbox
        w, h = int((x1 - x0) / res) + 2, int((y1 - y0) / res) + 2
        codes = np.zeros((h, w), np.uint8)
        names = {0: ""}
        zs = [z for z in self.b.Zones() if z.IsOnLayer(LID[lay]) and not z.GetIsRuleArea()]
        for z in sorted(zs, key=lambda z: z.GetAssignedPriority()):
            net = z.GetNetname()
            code = next((c for c, n in names.items() if n == net), None)
            if code is None:
                code = len(names)
                names[code] = net
            ps = z.GetFilledPolysList(LID[lay])
            img = Image.new("L", (w, h), 0)
            dr = ImageDraw.Draw(img)
            for i in range(ps.OutlineCount()):
                pts = [((p.x / 1e6 - OX - x0) / res, (p.y / 1e6 - OY - y0) / res) for p in ps.COutline(i).CPoints()]
                dr.polygon(pts, fill=255)
                for k in range(ps.HoleCount(i)):
                    hp = [((p.x / 1e6 - OX - x0) / res, (p.y / 1e6 - OY - y0) / res) for p in ps.CHole(i, k).CPoints()]
                    dr.polygon(hp, fill=0)
            codes[np.array(img) > 0] = code
        self.planes[lay] = {"codes": codes, "names": names, "x0": x0, "y0": y0, "res": res}
        return self.planes[lay]

    def fill_edge_dist(self, lay, x, y, reach=0.5, close_mm=1.0):
        """Distance (mm, negative outside) from points to the edge of the plane fill, the
        copper raster closed over voids narrower than close_mm (via antipads) so that the
        edge is the outline of the fill, searched up to `reach` mm."""
        from PIL import ImageFilter
        pl = self.plane(lay)
        if "closed" not in pl:
            k = 2 * int(round(close_mm / pl["res"] / 2)) + 1
            img = Image.fromarray(((pl["codes"] > 0) * 255).astype(np.uint8))
            img = img.filter(ImageFilter.MaxFilter(k)).filter(ImageFilter.MinFilter(k))
            pl["closed"] = np.array(img) > 0
        cl = pl["closed"]
        res = pl["res"]
        ix = np.round((np.asarray(x) - pl["x0"]) / res).astype(int)
        iy = np.round((np.asarray(y) - pl["y0"]) / res).astype(int)
        H, W = cl.shape
        inside = cl[np.clip(iy, 0, H - 1), np.clip(ix, 0, W - 1)]
        R = int(reach / res)
        best = np.full(len(ix), reach)
        for dy in range(-R, R + 1):
            for dx in range(-R, R + 1):
                d = math.hypot(dx, dy) * res
                if d >= reach:
                    continue
                jy, jx = iy + dy, ix + dx
                out = (jy < 0) | (jy >= H) | (jx < 0) | (jx >= W)
                v = np.ones(len(ix), bool)
                ok = ~out
                v[ok] = cl[jy[ok], jx[ok]]
                hit = (~v) | out
                best = np.where(hit & (d < best), d, best)
        return np.where(inside, best, -best)

    def lookup(self, lay, x, y):
        pl = self.plane(lay)
        ix = np.clip(((np.asarray(x) - pl["x0"]) / pl["res"]).astype(int), 0, pl["codes"].shape[1] - 1)
        iy = np.clip(((np.asarray(y) - pl["y0"]) / pl["res"]).astype(int), 0, pl["codes"].shape[0] - 1)
        return pl["codes"][iy, ix]


def sample(xy, step=STEP):
    """Sample segments (n x 4+) every <= step mm. Returns X, Y, seg index, ds (mm of
    track each sample stands for)."""
    x1, y1, x2, y2 = xy[:, 0], xy[:, 1], xy[:, 2], xy[:, 3]
    ln = np.hypot(x2 - x1, y2 - y1)
    n = np.maximum(1, np.ceil(ln / step)).astype(int)
    cnt = n + 1
    idx = np.repeat(np.arange(len(xy)), cnt)
    start = np.cumsum(cnt) - cnt
    k = np.arange(cnt.sum()) - np.repeat(start, cnt)
    t = k / np.repeat(n, cnt)
    X = x1[idx] + t * (x2 - x1)[idx]
    Y = y1[idx] + t * (y2 - y1)[idx]
    ds = (ln / n)[idx]
    return X, Y, idx, ds


def near_pairs(A, B, r, same=False, chunk=40000):
    """Index pairs (i in A, j in B) with distance < r, by cell hashing. With same=True
    A is B and each pair appears once (i < j)."""
    if len(A) == 0 or len(B) == 0:
        return np.zeros(0, int), np.zeros(0, int)
    K = 1 << 20
    cb = np.floor(B / r).astype(np.int64)
    kb = cb[:, 0] * K + cb[:, 1]
    order = np.argsort(kb, kind="stable")
    sk = kb[order]
    ca = np.floor(A / r).astype(np.int64)
    out_i, out_j = [], []
    offs = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)]
    for s in range(0, len(A), chunk):
        a = A[s:s + chunk]
        ka = ca[s:s + chunk, 0] * K + ca[s:s + chunk, 1]
        for dx, dy in offs:
            nk = ka + dx * K + dy
            lo = np.searchsorted(sk, nk, "left")
            hi = np.searchsorted(sk, nk, "right")
            c = hi - lo
            tot = int(c.sum())
            if tot == 0:
                continue
            ii = np.repeat(np.arange(len(a)), c)
            base = np.repeat(lo - (np.cumsum(c) - c), c)
            jj = order[base + np.arange(tot)]
            d = np.hypot(a[ii, 0] - B[jj, 0], a[ii, 1] - B[jj, 1])
            m = d < r
            ii, jj = ii[m] + s, jj[m]
            if same:
                keep = ii < jj
                ii, jj = ii[keep], jj[keep]
            out_i.append(ii)
            out_j.append(jj)
    if not out_i:
        return np.zeros(0, int), np.zeros(0, int)
    return np.concatenate(out_i), np.concatenate(out_j)


def seg_point_dist(px, py, segs):
    """Distance of points to the nearest of the given segments (m x 4), chunked."""
    out = np.full(len(px), np.inf)
    for s in segs:
        dx, dy = s[2] - s[0], s[3] - s[1]
        ll = dx * dx + dy * dy
        t = np.clip(((px - s[0]) * dx + (py - s[1]) * dy) / ll, 0, 1) if ll > 0 else np.zeros(len(px))
        out = np.minimum(out, np.hypot(px - (s[0] + t * dx), py - (s[1] + t * dy)))
    return out


def is_signal(net):
    return bool(net) and net not in SUPPLY and not net.startswith("unconnected")


def finger_band(b):
    """Card local y above which the J1 fingers and their exits sit."""
    ys = [y for ref, n, x, y, net in b.pads if ref == "J1"]
    return min(ys) - 1.0


# ------------------------------------------------------------------ check 1
def check1(b):
    r = Result(1, "Return path over plane splits",
               "no signal track crosses a boundary between two plane nets and none runs more than 1.0 mm over no copper "
               "(design rule; reference plane per signal layer from the stackup)")
    crossings, voids = [], []
    total_len = 0.0
    by_layer = {}
    for lay in SIG:
        T = b.tracks[lay]
        if len(T["xy"]) == 0:
            continue
        ref = REF[lay]
        pl = b.plane(ref)
        sig = np.array([is_signal(n) for n in T["net"]])
        xy = T["xy"][sig]
        nets = T["net"][sig]
        X, Y, idx, ds = sample(xy)
        codes = b.lookup(ref, X, Y)
        total_len += float(ds.sum())
        # crossings: change of non-zero code along a segment
        order = np.arange(len(X))
        nzmask = codes > 0
        # per segment, sequence of non-zero codes
        seg_nz = idx[nzmask]
        c_nz = codes[nzmask]
        px, py = X[nzmask], Y[nzmask]
        change = (seg_nz[1:] == seg_nz[:-1]) & (c_nz[1:] != c_nz[:-1])
        for i in np.nonzero(change)[0]:
            n = nets[seg_nz[i]]
            pair = tuple(sorted((pl["names"][c_nz[i]], pl["names"][c_nz[i + 1]])))
            crossings.append((lay, n, pair, float(px[i]), float(py[i])))
        # void runs: contiguous void length along a path. A run is a maximal stretch of
        # consecutive void samples inside one segment; runs of joined segments continue
        # one another only when the void continues across the joint (both runs touch
        # the shared end point), so a track that grazes many antipad edges does not
        # add up.
        void = ~nzmask
        first = np.searchsorted(idx, np.arange(len(xy)), "left")
        last = np.searchsorted(idx, np.arange(len(xy)), "right") - 1
        runs = []            # (segment, length, first sample, touches first end, touches last end)
        for s in range(len(xy)):
            f, l = first[s], last[s]
            if f > l:
                continue
            v = void[f:l + 1]
            if not v.any():
                continue
            d = np.diff(np.concatenate([[0], v.astype(np.int8), [0]]))
            st = np.nonzero(d == 1)[0]
            en = np.nonzero(d == -1)[0]
            for a0, a1 in zip(st, en):
                runs.append((s, float(ds[f + a0:f + a1].sum()), f + a0, a0 == 0, a1 == l - f + 1))
        parent = list(range(len(runs)))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a
        jn = {}
        for ri, (s, L_, m0, t0, t1) in enumerate(runs):
            for touch, e in ((t0, first[s]), (t1, last[s])):
                if touch:
                    k = (nets[s], int(round(X[e] * 1000)), int(round(Y[e] * 1000)))
                    if k in jn:
                        parent[find(ri)] = find(jn[k])
                    else:
                        jn[k] = ri
        comp = {}
        for ri in range(len(runs)):
            comp.setdefault(find(ri), []).append(ri)
        for rootrun, rs in comp.items():
            L = float(sum(runs[r_][1] for r_ in rs))
            if L > 1.0:
                r0 = max(rs, key=lambda r_: runs[r_][1])
                m = runs[r0][2]
                voids.append((lay, nets[runs[r0][0]], L, float(X[m]), float(Y[m]), ref))
        by_layer[lay] = {"ref": ref, "length_mm": float(ds.sum())}
    # summarise crossings by (layer, net)
    agg = {}
    for lay, n, pair, x, y in crossings:
        e = agg.setdefault((lay, n), {"count": 0, "pair": pair, "at": (x, y)})
        e["count"] += 1
    expected = {k: v for k, v in agg.items() if k[0] in ("In11.Cu", "B.Cu") and set(v["pair"]) == {"VPP", "VTT"}}
    unexpected = {k: v for k, v in agg.items() if k not in expected}
    r.fail(bool(agg) or bool(voids))
    r.value = (f"{len(agg)} net/layer pairs cross a plane boundary ({sum(v['count'] for v in agg.values())} crossings; "
               f"{len(expected)} are the expected In9/B over VPP-VTT, {len(unexpected)} other); "
               f"{len(voids)} void runs over 1.0 mm; {total_len / 1000:.1f} m of signal copper sampled")
    for (lay, n), v in sorted(unexpected.items(), key=lambda kv: -kv[1]["count"])[:8]:
        r.worst.append(f"{n} {lay} crosses {v['pair'][0]}/{v['pair'][1]} x{v['count']} at {loc(*v['at'])}")
    for (lay, n), v in sorted(expected.items(), key=lambda kv: -kv[1]["count"])[:5]:
        r.worst.append(f"(expected) {n} {lay} crosses VPP/VTT x{v['count']} at {loc(*v['at'])}")
    for lay, n, L, x, y, ref in sorted(voids, key=lambda v: -v[2])[:8]:
        r.worst.append(f"{n} {lay} runs {L:.2f} mm over no copper on {ref} at {loc(x, y)}")
    r.data = {"crossings": [{"layer": k[0], "net": k[1], "pair": list(v["pair"]), "count": v["count"],
                             "at": v["at"], "expected": k in expected} for k, v in agg.items()],
              "void_runs": [{"layer": l, "net": n, "length_mm": L, "at": (x, y)} for l, n, L, x, y, _ in voids],
              "n_expected_pairs": len(expected), "n_unexpected_pairs": len(unexpected)}
    return r


# ------------------------------------------------------------------ check 2
ESC_PASSIVE = 1.2      # mm, escape disc around a B.Cu passive pad (same value as route.py)
ESC_J1 = 3.5           # mm, escape band above a J1 B.Cu finger (same value as route.py)


def courtyard_zones(b):
    """Boxes (x0, y0, x1, y1, board mm) of the register and DRAM courtyards, the places where
    a via may change to or from In9/B, and the escape discs / bands of B.Cu pads of other parts."""
    boxes, escapes = [], []
    for fp in b.b.GetFootprints():
        ref = fp.GetReference()
        dram = ref == "U1" or (ref.startswith("U") and ref[1:].isdigit() and 16 <= int(ref[1:]) <= 51)
        if dram:
            for lay in (P.F_CrtYd, P.B_CrtYd):
                c = fp.GetCourtyard(lay)
                if c.OutlineCount():
                    bb = c.BBox()
                    boxes.append((bb.GetLeft() / 1e6 - OX, bb.GetTop() / 1e6 - OY,
                                  bb.GetRight() / 1e6 - OX, bb.GetBottom() / 1e6 - OY))
                    break
            continue
        for pad in fp.Pads():
            if pad.IsOnLayer(P.B_Cu) and not pad.IsOnLayer(P.F_Cu):
                bb = pad.GetBoundingBox()
                escapes.append((ref, bb.GetCenter().x / 1e6 - OX, bb.GetCenter().y / 1e6 - OY))
    return boxes, escapes


def check2(b):
    r = Result(2, "Layer change return path",
               "GND to GND layer changes (F/In2 with In6/In8) have a GND via within 1.0 mm; changes to or from In9/B "
               "(VPP/VTT reference) only inside the register and DRAM courtyards (or at the escape of a B.Cu pad: "
               f"{ESC_PASSIVE} mm disc for passives, {ESC_J1} mm band above the J1 B.Cu fingers); GND to VDD changes "
               "(In2/In3 pair) are allowed and reported (design rule, return path through the plane cavities)")
    ends = {}
    for lay in SIG:
        T = b.tracks[lay]
        for i in range(len(T["xy"])):
            n = T["net"][i]
            if not is_signal(n):
                continue
            x1, y1, x2, y2 = T["xy"][i, :4]
            ends.setdefault(n, []).append((lay, x1, y1, x2, y2))
    gnd = np.array([(v[0], v[1]) for v in b.vias if v[4] == "GND"])
    boxes, escapes = courtyard_zones(b)

    def allowed9(x, y):
        for x0, y0, x1, y1 in boxes:
            if x0 <= x <= x1 and y0 <= y <= y1:
                return True
        for ref, ex, ey in escapes:
            if ref == "J1":
                if abs(x - ex) <= ESC_J1 and ey - ESC_J1 <= y <= ey:
                    return True
            elif math.hypot(x - ex, y - ey) <= ESC_PASSIVE:
                return True
        return False
    order = {n: i for i, n in enumerate(SIG)}
    gg, gv, v9 = [], [], []
    for (x, y, d, drill, net) in b.vias:
        if not is_signal(net) or net not in ends:
            continue
        rad = d / 2 + 0.06
        layers = sorted({lay for lay, x1, y1, x2, y2 in ends[net]
                         if min(math.hypot(x1 - x, y1 - y), math.hypot(x2 - x, y2 - y)) <= rad},
                        key=order.get)
        for la, lb in zip(layers, layers[1:]):
            ra, rb = REF[la], REF[lb]
            if ra == rb:
                continue
            row = {"net": net, "from": la, "to": lb, "x": x, "y": y}
            if "In12.Cu" in (ra, rb):
                row["ok"] = allowed9(x, y)
                v9.append(row)
            elif ra in GND_PLANES and rb in GND_PLANES:
                row["dist"] = (float(np.hypot(gnd[:, 0] - x, gnd[:, 1] - y).min()) if len(gnd) else math.inf)
                gg.append(row)
            else:
                gv.append(row)
    bad_gg = [w for w in gg if w["dist"] > 1.0]
    bad_9 = [w for w in v9 if not w["ok"]]
    r.fail(bool(bad_gg) or bool(bad_9))
    r.value = (f"GND-GND changes: {len(gg)}, {len(bad_gg)} without a GND via within 1.0 mm; changes to/from In9/B: "
               f"{len(v9)}, {len(bad_9)} outside the courtyards and pad escapes; GND-VDD changes (allowed, reported): "
               f"{len(gv)}")
    for w in sorted(bad_gg, key=lambda w: -w["dist"] if math.isfinite(w["dist"]) else -1e9)[:5]:
        r.worst.append(f"{w['net']} {w['from']}->{w['to']} GND-GND, nearest GND via "
                       f"{'none' if not math.isfinite(w['dist']) else format(w['dist'], '.2f') + ' mm'} at {loc(w['x'], w['y'])}")
    for w in bad_9[:5]:
        r.worst.append(f"{w['net']} {w['from']}->{w['to']} outside the courtyards at {loc(w['x'], w['y'])}")
    pairs = {}
    for w in gv:
        k = (w["from"], w["to"])
        pairs[k] = pairs.get(k, 0) + 1
    r.worst.append("GND-VDD changes by layer pair: " + "; ".join(
        f"{a}->{c} {n}" for (a, c), n in sorted(pairs.items(), key=lambda kv: -kv[1])[:8]))
    r.data = {"gnd_gnd": len(gg), "gnd_gnd_bad": len(bad_gg), "in9_b": len(v9), "in9_b_bad": len(bad_9),
              "gnd_vdd": len(gv), "gnd_vdd_by_pair": [{"from": a, "to": c, "n": n} for (a, c), n in pairs.items()],
              "gnd_vdd_locations": [{"net": w["net"], "from": w["from"], "to": w["to"], "at": (w["x"], w["y"])}
                                    for w in gv[:200]],
              "worst_gnd_gnd": [{k: (v if not (isinstance(v, float) and math.isinf(v)) else None) for k, v in w.items()}
                                for w in sorted(bad_gg, key=lambda w: -w["dist"] if math.isfinite(w["dist"]) else -1e9)[:50]],
              "worst_in9_b": bad_9[:50]}
    return r


# ------------------------------------------------------------------ delays
def first_layer(runs):
    return next((t for t, _ in runs if t != "via"), None)


def last_layer(runs):
    return next((t for t, _ in reversed(runs) if t != "via"), None)


_ROWS = SF.stackup_layers()
_M = SF.stackup_models()
VIA_PS_PER_MM = 3.3356 * math.sqrt(4.4)      # barrel in FR4, er about 4.4


def via_ps(la, lb):
    if la is None or lb is None or la == lb:
        return 0.0
    return SF.via_length_mm(_ROWS, la, lb) * VIA_PS_PER_MM


def runs_ps(runs):
    """Delay (ps) and via count of a run list: layer specific ps/mm plus the barrel
    delay of every via between the neighbouring layers."""
    t, nv, prev = 0.0, 0, None
    for kind, ln in runs:
        if kind == "via":
            nv += 1
            continue
        if prev is not None and prev != kind:
            t += via_ps(prev, kind)
        t += ln * _M[kind]["ps_per_mm"]
        prev = kind
    return t, nv


def runs_mm(runs):
    return sum(x for t, x in runs if t != "via")


def arrivals(br):
    """Arrival time (ps) from the first pad of the chain to every node (DRAM nodes include
    their stub), None where an earlier section is open. Junction vias between sections
    and into stubs add their barrel delay."""
    segs, stubs = br["segments"], {int(k): v for k, v in (br.get("stubs") or {}).items()}
    out = [0.0]
    t, prev, ok = 0.0, None, True
    for k, seg in enumerate(segs):
        if seg is None or not ok:
            ok = False
            out.append(None)
            continue
        d, _ = runs_ps(seg)
        fl, ll = first_layer(seg), last_layer(seg)
        if prev is not None and fl is not None:
            t += via_ps(prev, fl)
        t += d
        prev = ll or prev
        node = t
        if (k + 1) in stubs:
            st = stubs[k + 1]
            sd, _ = runs_ps(st)
            node = t + via_ps(prev, first_layer(st)) + sd
        out.append(node)
    return out


def chain_len_to(br, k):
    """Copper length (mm) from the first pad to node k (with the stub), None if open."""
    segs, stubs = br["segments"], {int(j): v for j, v in (br.get("stubs") or {}).items()}
    tot = 0.0
    for j in range(k):
        if segs[j] is None:
            return None
        tot += runs_mm(segs[j])
    if k in stubs:
        tot += runs_mm(stubs[k])
    return tot


TCK = {"DDR4-2933": 1e6 / 1466.5, "DDR4-3200": 625.0}
# assumed CA setup + hold window: JESD79-4 DDR4-2400 tIS(base) 62 ps + tIH(base) 87 ps (not in the provided
# datasheet text); the faster bins use an Rx mask of similar or smaller aperture, so 149 ps is conservative
CA_WINDOW_PS = 149.0
CA_PCB_SHARE = 0.5


def ca_budget(rate):
    return CA_PCB_SHARE * (TCK[rate] - CA_WINDOW_PS) / 2


# ------------------------------------------------------------------ check 3
def check3(data):
    r = Result(3, "CA to CK skew per DRAM",
               "|CA arrival - CK arrival| at each DRAM <= 50 % of (tCK - (tIS + tIH)) / 2: "
               + ", ".join(f"{k} {ca_budget(k):.0f} ps" for k in TCK)
               + " (tIS 62 ps + tIH 87 ps from JESD79-4 DDR4-2400 assumed, not in the provided datasheet text; "
               "the other 50 % of the window is left to register output skew, jitter and crosstalk)")
    clk = {}
    for k, ent in data["clocks"].items():
        if not ent.get("P") or not ent.get("N"):
            continue
        aP, aN = arrivals(ent["P"]), arrivals(ent["N"])
        for i, ref in enumerate(ent["P"]["refs"]):
            if ref in D.DRAMS and aP[i] is not None and aN[i] is not None:
                clk[ref] = (k, (aP[i] + aN[i]) / 2)
    rows = []        # (ref, net, side, skew)
    missing_ck, open_ca = set(), 0
    for net, brs in data["nets"].items():
        if net in ("QRST_n", "DRAM_ALERT_n"):
            continue
        for side, br in brs.items():
            arr = arrivals(br)
            for i, ref in enumerate(br["refs"]):
                if ref not in D.DRAMS:
                    continue
                if arr[i] is None:
                    open_ca += 1
                    continue
                if ref not in clk:
                    missing_ck.add(ref)
                    continue
                rows.append((ref, net, side, arr[i] - clk[ref][1]))
    per = {}
    for ref, net, side, sk in rows:
        e = per.setdefault(ref, {"min": (1e9, ""), "max": (-1e9, ""), "n": 0})
        e["n"] += 1
        if sk < e["min"][0]:
            e["min"] = (sk, net)
        if sk > e["max"][0]:
            e["max"] = (sk, net)
    allsk = np.array([x[3] for x in rows]) if rows else np.zeros(1)
    over = {k: int((np.abs(allsk) > ca_budget(k)).sum()) for k in TCK}
    n_exp = len(rows) + open_ca + len(missing_ck)
    cov_bad = open_ca > 0 or bool(missing_ck)
    r.fail(over["DDR4-3200"] > 0 or over["DDR4-2933"] > 0 or cov_bad)
    worst = sorted(rows, key=lambda x: -abs(x[3]))[:8]
    r.value = (f"coverage {len(rows)} measured of {n_exp} expected DRAM/CA pairs"
               f"{' (FAIL: incomplete coverage)' if cov_bad else ''}; {len(rows)} DRAM/CA pairs measured ({len(per)} DRAMs, {open_ca} DRAM/CA pairs unmeasurable behind open "
               f"sections, {len(missing_ck)} DRAMs without a complete clock path); skew {allsk.min():.0f} to "
               f"{allsk.max():.0f} ps, mean {allsk.mean():.0f} ps; over budget: "
               + ", ".join(f"{k} {n} (budget +-{ca_budget(k):.0f} ps)" for k, n in over.items()))
    for ref, net, side, sk in worst:
        r.worst.append(f"{ref} {net}/{side}: CA - CK {sk:+.0f} ps (clock {clk[ref][0]})")
    r.data = {"n_pairs": len(rows), "per_dram": {ref: {"min_ps": e["min"][0], "min_net": e["min"][1],
                                                      "max_ps": e["max"][0], "max_net": e["max"][1], "n": e["n"]}
                                                  for ref, e in per.items()},
              "over_budget": over, "budget_ps": {k: ca_budget(k) for k in TCK}, "open_ca_pairs": open_ca,
              "drams_without_clock": sorted(missing_ck)}
    return r


# ------------------------------------------------------------------ check 4
UI_PS = {"DDR4-2933": 1e6 / 2933.0, "DDR4-3200": 312.5}
# assumed: JESD79-4 tDQSQ 0.16 UI (DDR4-2400..3200) as the DRAM side data-to-strobe skew; the module may use half of it
TDQSQ_UI = 0.16
DQ_SHARE = 0.5


def dq_budget(rate):
    return DQ_SHARE * TDQSQ_UI * UI_PS[rate]


def branch_paths(adj, j1, ends):
    """Shortest copper paths from the J1 pad to each DRAM pad of a data net and the
    junction where they part: returns {end: edges}, trunk edges, per end the branch edges."""
    paths = {}
    for e in ends:
        banned = set(ends) - {e}
        paths[e] = FS.shortest(adj, j1, e, banned)
    return paths


def check4(b, board):
    r = Result(4, "DQ and DQS",
               "DQ - DQS delay mismatch per nibble (J1 finger to DRAM ball) <= 50 % of tDQSQ: "
               + ", ".join(f"{k} +-{dq_budget(k):.1f} ps" for k in UI_PS)
               + " (tDQSQ 0.16 UI from JESD79-4 assumed, not in the provided datasheet text); stub (the shorter branch after the "
               "J1-to-chips junction) <= 5 mm (design rule)")
    npins = D.net_pins()
    nets = sorted(n for n in npins if re.fullmatch(r"DQ\d+_\d|DQS\d+_[PN]", n))
    info = {}
    open_nets = []
    for net in nets:
        pins = npins[net]
        j1 = next(p for ref, p in pins if ref == "J1")
        ends = [("pad", ref, p) for ref, p in pins if ref != "J1"]
        adj = FS.net_graph(board, net)
        src = ("pad", "J1", j1)
        if src not in adj or any(e not in adj for e in ends):
            open_nets.append(net)
            continue
        paths = branch_paths(adj, src, ends)
        if any(p is None for p in paths.values()):
            open_nets.append(net)
            continue
        # junction: last node common to both paths
        nodes = {e: [paths[e][0][0]] + [x[1] for x in paths[e]] for e in ends}
        common = 0
        if len(ends) == 2:
            a, c = nodes[ends[0]], nodes[ends[1]]
            while common + 1 < min(len(a), len(c)) and a[common + 1] == c[common + 1]:
                common += 1
        ent = {"ends": {}, "trunk_mm": None}
        for e in ends:
            edges = paths[e]
            runs = FS.runs_of(edges)
            d, nv = runs_ps(runs)
            ent["ends"][e[1]] = {"ps": d, "mm": runs_mm(runs), "vias": nv}
            if len(ends) == 2:
                tr = FS.runs_of(edges[:common])
                br = FS.runs_of(edges[common:])
                ent["ends"][e[1]]["branch_mm"] = runs_mm(br)
                ent["trunk_mm"] = runs_mm(tr)
                # junction through-delay is already inside the end to end delay
        info[net] = ent
    # per DRAM nibble skew
    per = {}
    bad_branch = []
    for ref in sorted(D.DRAMS):
        dq = [n for n in info if re.fullmatch(r"DQ\d+_\d", n) and ref in info[n]["ends"]]
        dqs = [n for n in info if re.fullmatch(r"DQS\d+_[PN]", n) and ref in info[n]["ends"]]
        if len(dq) < 4 or len(dqs) < 2:
            per[ref] = None
            continue
        strobe = sum(info[n]["ends"][ref]["ps"] for n in dqs) / len(dqs)
        sk = {n: info[n]["ends"][ref]["ps"] - strobe for n in dq}
        per[ref] = {"max_ps": max(sk.values(), key=abs), "worst_net": max(sk, key=lambda n: abs(sk[n])),
                    "dqs_pn_ps": abs(info[dqs[0]]["ends"][ref]["ps"] - info[dqs[1]]["ends"][ref]["ps"])}
    # the stub of a T is the shorter branch after the junction (the longer one continues the
    # through path to the far chip)
    for net, ent in info.items():
        br = {ref: e["branch_mm"] for ref, e in ent["ends"].items() if "branch_mm" in e}
        if len(br) == 2:
            ref = min(br, key=br.get)
            ent["stub_ref"], ent["stub_mm"] = ref, br[ref]
            if br[ref] > 5.0:
                bad_branch.append((net, ref, br[ref]))
    done = {ref: v for ref, v in per.items() if v}
    over = {k: sum(1 for v in done.values() if abs(v["max_ps"]) > dq_budget(k)) for k in UI_PS}
    n_nib_exp = len(D.DRAMS)
    cov4 = len(done) < n_nib_exp or bool(open_nets)
    r.fail(any(over.values()) or bool(bad_branch) or cov4)
    br_all = [e["branch_mm"] for ent in info.values() for e in ent["ends"].values() if "branch_mm" in e]
    r.value = (f"coverage {len(done)} measured of {n_nib_exp} expected nibbles"
               f"{' (FAIL: incomplete coverage)' if cov4 else ''}; {len(info)} of {len(nets)} data nets traced J1 to chips ({len(open_nets)} open), {len(done)} of "
               f"{len(D.DRAMS)} DRAM nibbles measurable; worst DQ-DQS "
               f"{max((abs(v['max_ps']) for v in done.values()), default=0):.1f} ps; nibbles over budget: "
               + ", ".join(f"{k} {n}" for k, n in over.items())
               + f"; stubs over 5 mm: {len(bad_branch)} of {len(info)} nets; branch length after the junction "
               f"{min(br_all, default=0):.1f} to {max(br_all, default=0):.1f} mm, stub (shorter) median "
               f"{float(np.median([e['stub_mm'] for e in info.values() if 'stub_mm' in e] or [0])):.1f} mm")
    for ref, v in sorted(done.items(), key=lambda kv: -abs(kv[1]["max_ps"]))[:6]:
        r.worst.append(f"{ref} nibble: {v['worst_net']} DQ - DQS {v['max_ps']:+.1f} ps")
    for net, ref, mm in sorted(bad_branch, key=lambda x: -x[2])[:6]:
        r.worst.append(f"{net} stub to {ref}: {mm:.1f} mm after the junction")
    r.data = {"nibbles": per, "branches_over_5mm": bad_branch, "open_nets": open_nets,
              "budget_ps": {k: dq_budget(k) for k in UI_PS},
              "nets": {n: e for n, e in info.items()}}
    return r


# ------------------------------------------------------------------ check 5
def net_samples(b, net):
    """Samples of one net per layer: {layer: (X, Y, ds)}."""
    out = {}
    for lay in SIG:
        T = b.tracks[lay]
        m = T["net"] == net
        if m.any():
            X, Y, idx, ds = sample(T["xy"][m])
            out[lay] = (X, Y, ds)
    return out


def zdiff(lay, gap):
    """Differential impedance of an edge coupled pair on a layer (IPC-2141): microstrip
    2 Z0 (1 - 0.48 exp(-0.96 s / h)), stripline 2 Z0 (1 - 0.347 exp(-2.9 s / b))."""
    m = _M[lay]
    if m["kind"] == "microstrip":
        return 2 * m["z0"] * (1 - 0.48 * math.exp(-0.96 * gap / m["h"]))
    h1, h2 = m["h"]
    bb = h1 + h2 + m["t"]
    return 2 * m["z0"] * (1 - 0.347 * math.exp(-2.9 * gap / bb))


def check5(b, data, flyby):
    r = Result(5, "Clock pairs",
               "intra-pair length mismatch per hop (segment plus the stub of its far DRAM) <= 0.25 mm (design rule); "
               "uncoupled length reported only")
    worst, rows = [], []
    for k, ent in sorted(data["clocks"].items()):
        P_, N_ = ent["P"], ent["N"]
        hops = []
        for i, (sp, sn) in enumerate(zip(P_["segments"], N_["segments"])):
            if sp is None or sn is None:
                continue
            stp = {int(j): v for j, v in (P_.get("stubs") or {}).items()}.get(i + 1)
            stn = {int(j): v for j, v in (N_.get("stubs") or {}).items()}.get(i + 1)
            lp = runs_mm(sp) + (runs_mm(stp) if stp else 0.0)
            ln = runs_mm(sn) + (runs_mm(stn) if stn else 0.0)
            hops.append((i, P_["refs"][i], P_["refs"][i + 1], lp, ln, abs(lp - ln)))
        n_open = sum(1 for s in P_["segments"] + N_["segments"] if s is None)
        lenP = sum(h[3] for h in hops)
        lenN = sum(h[4] for h in hops)
        # coupled geometry from the copper itself
        sp_, sn_ = net_samples(b, f"{k}_P"), net_samples(b, f"{k}_N")
        coupled = unc = 0.0
        gaps = {}
        for lay in SIG:
            if lay not in sp_:
                continue
            XP, YP, dsP = sp_[lay]
            if lay in sn_:
                XN, YN, dsN = sn_[lay]
                ii, jj = near_pairs(np.c_[XP, YP], np.c_[XN, YN], 0.40)
                dd = np.hypot(XP[ii] - XN[jj], YP[ii] - YN[jj])
                best = np.full(len(XP), np.inf)
                np.minimum.at(best, ii, dd)
            else:
                best = np.full(len(XP), np.inf)
            cm = best < 0.40
            coupled += float(dsP[cm].sum())
            unc += float(dsP[~cm].sum())
            if cm.any():
                gaps.setdefault(lay, []).extend((best[cm] - TRACK_W).tolist())
        zl = []
        zsum = 0.0
        for lay, gl in gaps.items():
            gap = float(np.median(gl))
            zl.append((lay, len(gl), gap, zdiff(lay, gap)))
        tot = sum(n for _, n, _, _ in zl)
        zd_c = sum(n * z for _, n, _, z in zl) / tot if tot else float("nan")
        row = {"clock": k, "side": ent["side"], "hops": len(hops), "open_sections": n_open,
               "len_P_mm": lenP, "len_N_mm": lenN, "coupled_mm": coupled, "uncoupled_mm": unc,
               "gap_mm": {lay: g for lay, _, g, _ in zl}, "zdiff_coupled": zd_c,
               "worst_hop_mm": max((h[5] for h in hops), default=0.0)}
        rows.append(row)
        for h in hops:
            worst.append((h[5], k, h))
    bad = [w for w in worst if w[0] > 0.25]
    n_hop_exp = sum(len(ent["P"]["segments"]) for ent in data["clocks"].values() if ent.get("P"))
    cov5 = len(worst) < n_hop_exp or len(data["clocks"]) < 4
    r.fail(bool(bad) or cov5)
    nh = len(worst)
    r.value = (f"coverage {nh} measured of {n_hop_exp} expected hops"
               f"{' (FAIL: incomplete coverage)' if cov5 else ''}; {nh} measurable hops on {len(rows)} pairs, {len(bad)} above 0.25 mm; worst "
               f"{max((w[0] for w in worst), default=0):.2f} mm; "
               + "; ".join(f"{x['clock']}: P {x['len_P_mm']:.1f} / N {x['len_N_mm']:.1f} mm, uncoupled "
                           f"{x['uncoupled_mm']:.1f} of {x['coupled_mm'] + x['uncoupled_mm']:.1f} mm"
                           f"{' (' + str(x['open_sections']) + ' open sections)' if x['open_sections'] else ''}"
                           for x in rows))
    for d, k, h in sorted(worst, key=lambda w: -w[0])[:8]:
        r.worst.append(f"{k} hop {h[1]}->{h[2]}: P {h[3]:.2f} mm, N {h[4]:.2f} mm, mismatch {d:.2f} mm")
    r.data = {"pairs": rows, "hops_over": [{"clock": k, "from": h[1], "to": h[2], "P": h[3], "N": h[4], "d": d}
                                          for d, k, h in bad]}
    return r


# ------------------------------------------------------------------ check 6
def bga_boxes(b, margin=1.0):
    out = []
    for ref, p in b.parts.items():
        if p["fp"].startswith("FBGA"):
            x0, y0, x1, y1 = p["bbox"]
            out.append((x0 - margin, y0 - margin, x1 + margin, y1 + margin))
    return out


def in_boxes(X, Y, boxes):
    m = np.zeros(len(X), bool)
    for x0, y0, x1, y1 in boxes:
        m |= (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
    return m


def group_of(net):
    return re.sub(r"_[PN]$", "", net)


def check6(b, kisi_dir):
    r = Result(6, "Crosstalk geometry",
               "same layer: no victim runs more than 5 mm at centre spacing < 0.3 mm (3 W) next to one other net outside "
               "the BGA fields (design rule, body + 1.0 mm); broadside In2/In3, In5/In6, In8/In9: no overlap closer than "
               "0.1 mm laterally for more than 3 mm (design rule); KiSI crosstalk < 5 % of swing")
    boxes = bga_boxes(b)
    W = 0.3
    rows = []
    for lay in SIG:
        T = b.tracks[lay]
        sig = np.array([is_signal(n) for n in T["net"]])
        if not sig.any():
            continue
        xy, nets = T["xy"][sig], T["net"][sig]
        X, Y, idx, ds = sample(xy)
        dx = (xy[:, 2] - xy[:, 0])[idx]
        dy = (xy[:, 3] - xy[:, 1])[idx]
        nrm = np.maximum(np.hypot(dx, dy), 1e-9)
        ux, uy = dx / nrm, dy / nrm
        names = np.unique(nets)
        nid = np.searchsorted(names, nets)[idx]
        grp = np.array([group_of(n) for n in names])
        gid = np.unique(grp, return_inverse=True)[1][nid]
        ii, jj = near_pairs(np.c_[X, Y], np.c_[X, Y], W, same=True)
        par = np.abs(ux[ii] * uy[jj] - uy[ii] * ux[jj]) < 0.35
        diff = gid[ii] != gid[jj]
        m = par & diff
        ii, jj = ii[m], jj[m]
        inside = in_boxes(X, Y, boxes)
        for victim, aggr in ((ii, jj), (jj, ii)):
            key = np.unique(victim.astype(np.int64) * len(names) + nid[aggr])
            vs, ag = key // len(names), key % len(names)
            # coupled length per (victim net, aggressor net, inside/outside)
            sel_in = inside[vs]
            for flag in (False, True):
                s = sel_in == flag
                if not s.any():
                    continue
                kk = nid[vs[s]].astype(np.int64) * len(names) + ag[s]
                uk, inv = np.unique(kk, return_inverse=True)
                length = np.bincount(inv, weights=ds[vs[s]])
                for u, L in zip(uk, length):
                    first = vs[s][np.nonzero(kk == u)[0][0]]
                    rows.append((lay, names[u // len(names)], names[u % len(names)], flag, float(L),
                                 float(X[first]), float(Y[first])))
    # per victim worst outside / inside
    out_worst, in_worst = {}, {}
    for lay, v, a, inside_, L, x, y in rows:
        tgt = in_worst if inside_ else out_worst
        k = (v, lay)
        if k not in tgt or L > tgt[k][0]:
            tgt[k] = (L, a, x, y)
    over = {k: v for k, v in out_worst.items() if v[0] > 5.0}
    # broadside
    broad = []
    for la, lb in (("In6.Cu", "In7.Cu"),):
        sa, sb = [], []
        for lay, lst in ((la, sa), (lb, sb)):
            T = b.tracks[lay]
            sig = np.array([is_signal(n) for n in T["net"]])
            if not sig.any():
                lst.append(None)
                continue
            xy, nets = T["xy"][sig], T["net"][sig]
            X, Y, idx, ds = sample(xy)
            dx, dy = (xy[:, 2] - xy[:, 0])[idx], (xy[:, 3] - xy[:, 1])[idx]
            nrm = np.maximum(np.hypot(dx, dy), 1e-9)
            lst.append((X, Y, dx / nrm, dy / nrm, nets[idx], ds))
        if sa[0] is None or sb[0] is None:
            continue
        A, B = sa[0], sb[0]
        ii, jj = near_pairs(np.c_[A[0], A[1]], np.c_[B[0], B[1]], 0.1)
        m = (np.abs(A[2][ii] * B[3][jj] - A[3][ii] * B[2][jj]) < 0.35) & (A[4][ii] != B[4][jj])
        ii, jj = ii[m], jj[m]
        cnt = {}
        for i, j in zip(ii.tolist(), jj.tolist()):
            k = (A[4][i], B[4][j])
            e = cnt.setdefault(k, [0.0, A[0][i], A[1][i]])
            e[0] += A[5][i]
        for k, (L, x, y) in cnt.items():
            broad.append((la, lb, k[0], k[1], L, x, y))
    broad_bad = [x for x in broad if x[4] > 3.0]
    # KiSI crosstalk
    kisi = None
    path = os.path.join(kisi_dir or "", "current-crosstalk.json")
    if kisi_dir and os.path.exists(path):
        kx = json.load(open(path))
        vals = [(max(v.get("next") or 0, v.get("fext") or 0), v["net"], v.get("worst_aggressor")) for v in kx["rows"]]
        kisi = max(vals) if vals else (0, "", "")
    fail = bool(over) or bool(broad_bad) or (kisi is not None and kisi[0] >= 5.0)
    r.fail(fail)
    r.value = (f"same layer: {len(over)} victims over 5 mm outside the BGA fields (worst "
               f"{max((v[0] for v in out_worst.values()), default=0):.1f} mm), inside the fields worst "
               f"{max((v[0] for v in in_worst.values()), default=0):.1f} mm (report only); broadside: {len(broad_bad)} "
               f"net pairs over 3 mm (worst {max((x[4] for x in broad), default=0):.1f} mm); KiSI crosstalk "
               + (f"worst {kisi[0]:.2f} % ({kisi[1]} from {kisi[2]})" if kisi else "not available"))
    for (v, lay), (L, a, x, y) in sorted(over.items(), key=lambda kv: -kv[1][0])[:8]:
        r.worst.append(f"{v} on {lay} runs {L:.1f} mm below 0.3 mm centre spacing next to {a} at {loc(x, y)}")
    for la, lb, na, nb, L, x, y in sorted(broad_bad, key=lambda t: -t[4])[:6]:
        r.worst.append(f"broadside {na} ({la}) over {nb} ({lb}) {L:.1f} mm at {loc(x, y)}")
    for (v, lay), (L, a, x, y) in sorted(in_worst.items(), key=lambda kv: -kv[1][0])[:3]:
        r.worst.append(f"(inside BGA field, report only) {v} on {lay} {L:.1f} mm next to {a} at {loc(x, y)}")
    r.data = {"same_layer_over": [{"victim": v, "layer": lay, "mm": L, "aggressor": a, "at": (x, y)}
                                  for (v, lay), (L, a, x, y) in over.items()],
              "same_layer_outside_top": [{"victim": v, "layer": lay, "mm": L, "aggressor": a}
                                         for (v, lay), (L, a, x, y) in sorted(out_worst.items(), key=lambda kv: -kv[1][0])[:30]],
              "same_layer_inside_top": [{"victim": v, "layer": lay, "mm": L, "aggressor": a}
                                        for (v, lay), (L, a, x, y) in sorted(in_worst.items(), key=lambda kv: -kv[1][0])[:30]],
              "broadside_over_3mm": [{"a": na, "layer_a": la, "b": nb, "layer_b": lb, "mm": L, "at": (x, y)}
                                     for la, lb, na, nb, L, x, y in broad_bad],
              "kisi_worst_pct": kisi[0] if kisi else None}
    return r


# ------------------------------------------------------------------ check 7
TRACK_W = SF.TRACK_W


def check7(data, flyby, check5_res):
    r = Result(7, "Impedance",
               "loaded chain impedance within 15 % of the 28.7 ohm CA termination, loaded clock pair differential impedance "
               "within 15 % of the 82 ohm termination (design rule)")
    lines = []
    for lay, m in _M.items():
        lines.append(f"{lay} {m['z0']:.1f} ohm ({m['kind']}, IPC-2141, w {TRACK_W} mm)")
    r.notes.append("single ended Z0 of a 0.10 mm track: " + "; ".join(lines))
    mism = []
    for row in flyby["ca"]:
        for rate in SF.RATES:
            zl = row[f"zl_{rate}"]
            mism.append((abs(zl - 28.7) / 28.7, row["net"], row["side"], rate, zl))
    cmism = []
    for p in check5_res.data["pairs"]:
        k = p["clock"]
        zc = p["zdiff_coupled"]
        pl = data["clocks"][k]["P"]
        if any(s is None for s in pl["segments"]):
            continue
        z0, zl, *_ = SF.loaded_impedance(pl, SF.RATES["DDR4-3200"]["cck"] + SF.CPKG_CK + SF.C_BALL_PF)
        # uncoupled copper stays at 2 Z0; weight by length
        c, u = p["coupled_mm"], p["uncoupled_mm"]
        zun = 2 * z0
        zd = (zc * c + zun * u) / (c + u) if (c + u) else zc
        zdl = zd * zl / z0
        cmism.append((abs(zdl - 82.0) / 82.0, k, zd, zdl))
        p["zdiff_unloaded"], p["zdiff_loaded"] = zd, zdl
    worst_ca = max(mism, default=(0, "", "", "", 0))
    worst_ck = max(cmism, default=(0, "", 0, 0))
    bad_ca = [m for m in mism if m[0] > 0.15]
    bad_ck = [m for m in cmism if m[0] > 0.15]
    r.fail(bool(bad_ca) or bool(bad_ck))
    r.value = (f"CA: {len(flyby['ca'])} complete chains, loaded Z "
               f"{min((m[4] for m in mism), default=0):.1f} to {max((m[4] for m in mism), default=0):.1f} ohm vs 28.7 ohm, worst "
               f"mismatch {worst_ca[0] * 100:.1f} % ({worst_ca[1]}/{worst_ca[2]} {worst_ca[3]}), {len(bad_ca)} chain/rate cases "
               f"over 15 %; clock: {len(cmism)} pairs, loaded Zdiff "
               + (", ".join(f"{m[1]} {m[3]:.0f} ohm" for m in cmism) or "n/a")
               + f" vs 82 ohm (unloaded " + (", ".join(f"{m[2]:.0f}" for m in cmism) or "n/a") + "), "
               f"{len(bad_ck)} over 15 %")
    for m in sorted(mism, reverse=True)[:5]:
        r.worst.append(f"{m[1]}/{m[2]} at {m[3]}: loaded Z {m[4]:.1f} ohm, {m[0] * 100:.1f} % off 28.7 ohm")
    for m in sorted(cmism, reverse=True)[:4]:
        r.worst.append(f"{m[1]} pair: loaded Zdiff {m[3]:.0f} ohm (unloaded {m[2]:.0f}), {m[0] * 100:.1f} % off 82 ohm")
    r.data = {"single_ended": {lay: {"z0": m["z0"], "er_eff": m["er_eff"], "ps_per_mm": m["ps_per_mm"]} for lay, m in _M.items()},
              "ca_worst": list(worst_ca), "clock": cmism,
              "ca_over_15pct": len(bad_ca)}
    return r


# ------------------------------------------------------------------ check 8
def outline_loop(segs):
    """Order the Edge.Cuts segments into one closed loop: list of (x0, y0, x1, y1)."""
    segs = [tuple(s) for s in segs]
    key = lambda p: (round(p[0], 3), round(p[1], 3))    # noqa: E731
    by = {}
    for i, s in enumerate(segs):
        by.setdefault(key(s[:2]), []).append(i)
        by.setdefault(key(s[2:]), []).append(i)
    used, order = set(), []
    cur = 0
    p = key(segs[0][:2])
    order.append((segs[0][:2], segs[0][2:]))
    used.add(0)
    p = key(segs[0][2:])
    while len(used) < len(segs):
        nxt = [i for i in by.get(p, []) if i not in used]
        if not nxt:
            break
        i = nxt[0]
        used.add(i)
        s = segs[i]
        if key(s[:2]) == p:
            order.append((s[:2], s[2:]))
            p = key(s[2:])
        else:
            order.append((s[2:], s[:2]))
            p = key(s[:2])
    return [(a[0], a[1], c[0], c[1]) for a, c in order]


def check8(b):
    r = Result(8, "Edge and EMI",
               "inner signal tracks >= 0.3 mm inside the outline of their reference plane fill; no outer signal track "
               "within 0.5 mm of the board edge except the J1 fingers and their exits; GND stitching vias at the "
               "edge no more than 5 mm apart outside the finger band (all design rules)")
    fy = finger_band(b)
    jx = [x for ref, n, x, y, net in b.pads if ref == "J1"]
    fx0, fx1 = min(jx) - 1.5, max(jx) + 1.5
    edge = b.edge
    # (a) inner tracks vs the plane fill outline
    inner = [l for l in SIG if l not in ("F.Cu", "B.Cu")]
    viol_in = {}
    n_in = 0
    for lay in inner:
        T = b.tracks[lay]
        sig = np.array([is_signal(n) for n in T["net"]])
        if not sig.any():
            continue
        xy, nets = T["xy"][sig], T["net"][sig]
        w = xy[:, 4]
        X, Y, idx, ds = sample(xy)
        near = seg_point_dist(X, Y, edge) < 3.0
        if not near.any():
            continue
        Xn, Yn, In = X[near], Y[near], idx[near]
        dist = b.fill_edge_dist(REF[lay], Xn, Yn) - w[In] / 2
        n_in += int(near.sum())
        bad = dist < 0.3
        for i in np.nonzero(bad)[0]:
            k = (lay, nets[In[i]])
            e = viol_in.get(k)
            if e is None or dist[i] < e[0]:
                viol_in[k] = (float(dist[i]), float(Xn[i]), float(Yn[i]), float(Yn[i]) >= fy)
    # (b) outer tracks near the board edge
    viol_out = {}
    for lay in ("F.Cu", "B.Cu"):
        T = b.tracks[lay]
        sig = np.array([is_signal(n) for n in T["net"]])
        if not sig.any():
            continue
        xy, nets = T["xy"][sig], T["net"][sig]
        X, Y, idx, ds = sample(xy)
        d = seg_point_dist(X, Y, edge) - xy[idx, 4] / 2
        exempt = (Y >= fy) & (X >= fx0) & (X <= fx1)
        for i in np.nonzero((d < 0.5) & ~exempt)[0]:
            k = (lay, nets[idx[i]])
            if k not in viol_out or d[i] < viol_out[k][0]:
                viol_out[k] = (float(d[i]), float(X[i]), float(Y[i]))
    # (c) GND stitching at the edge
    loop = outline_loop(edge)
    seglen = np.array([math.hypot(s[2] - s[0], s[3] - s[1]) for s in loop])
    cum = np.concatenate([[0], np.cumsum(seglen)])
    per = float(cum[-1])
    ds_ = 0.05
    sgrid = np.arange(0, per, ds_)
    px = np.zeros(len(sgrid))
    py = np.zeros(len(sgrid))
    si = np.searchsorted(cum, sgrid, "right") - 1
    t = (sgrid - cum[si]) / seglen[si]
    for k, s in enumerate(loop):
        m = si == k
        px[m] = s[0] + t[m] * (s[2] - s[0])
        py[m] = s[1] + t[m] * (s[3] - s[1])
    excluded = (py >= fy) & (px >= fx0) & (px <= fx1)
    stitch = []
    for (x, y, d, drill, net) in b.vias:
        if net != "GND":
            continue
        dist = seg_point_dist(np.array([x]), np.array([y]), edge)[0]
        if dist <= 3.0:
            j = int(np.argmin(np.hypot(px - x, py - y)))
            if not excluded[j]:
                stitch.append(j)
    stitch = sorted(set(stitch))
    gaps = []
    if stitch:
        cyc = stitch + [stitch[0] + len(sgrid)]
        for a, c in zip(cyc, cyc[1:]):
            idxs = np.arange(a, c) % len(sgrid)
            free = (~excluded[idxs]).sum() * ds_
            gaps.append((free, a % len(sgrid), c % len(sgrid)))
    gmax = max(gaps, default=(per, 0, 0))
    # also the stretch from the finger band ends, counted in gaps because excluded samples are free
    r.fail(bool(viol_in) or bool(viol_out) or gmax[0] > 5.0)
    r.value = (f"(a) {len(viol_in)} inner net/layer pairs within 0.3 mm of the plane fill edge "
               f"({sum(1 for v in viol_in.values() if v[3])} in the finger band), worst "
               f"{min((v[0] for v in viol_in.values()), default=0.3):.2f} mm; (b) {len(viol_out)} outer net/layer pairs within "
               f"0.5 mm of the board edge outside the fingers, worst "
               f"{min((v[0] for v in viol_out.values()), default=0.5):.2f} mm; (c) {len(stitch)} edge GND stitching vias outside "
               f"the finger band, largest gap {gmax[0]:.1f} mm")
    for (lay, n), v in sorted(viol_in.items(), key=lambda kv: kv[1][0])[:6]:
        r.worst.append(f"(a) {n} {lay}: {v[0]:.2f} mm from the {REF[lay]} fill edge at {loc(v[1], v[2])}"
                       f"{' (finger band)' if v[3] else ''}")
    for (lay, n), v in sorted(viol_out.items(), key=lambda kv: kv[1][0])[:6]:
        r.worst.append(f"(b) {n} {lay}: {v[0]:.2f} mm from the board edge at {loc(v[1], v[2])}")
    if gaps:
        g = gmax
        r.worst.append(f"(c) largest GND stitching gap {g[0]:.1f} mm between perimeter positions "
                       f"{loc(px[g[1]], py[g[1]])} and {loc(px[g[2]], py[g[2]])}")
    r.data = {"inner_violations": [{"layer": l, "net": n, "dist_mm": v[0], "at": (v[1], v[2]), "finger_band": v[3]}
                                   for (l, n), v in viol_in.items()],
              "outer_violations": [{"layer": l, "net": n, "dist_mm": v[0], "at": (v[1], v[2])} for (l, n), v in viol_out.items()],
              "edge_gnd_vias": len(stitch), "max_gap_mm": gmax[0], "perimeter_mm": per,
              "gaps_over_5mm": [{"mm": g[0], "from": (px[g[1]], py[g[1]]), "to": (px[g[2]], py[g[2]])}
                                for g in gaps if g[0] > 5.0][:20],
              "finger_band": {"y_min": fy, "x_range": (fx0, fx1)}}
    return r


# ------------------------------------------------------------------ check 9
def check9(b, pdn):
    r = Result(9, "Decoupling",
               "module PDN |Z| (100 kHz to 100 MHz) below the VDD target of si_pdn (5 % of 1.2 V over one rank stepping from "
               "IDD2N to IDD4W), and at every DRAM that |Z| plus the plane spreading impedance from its nearest VDD cap "
               "stays below the per package target (60 mV over one package stepping from IDD2N to IDD4W)")
    caps = {"VDD": [], "VPP": []}
    for ref, num, x, y, net in b.pads:
        if re.fullmatch(r"C\d+", ref) and net in caps:
            caps[net].append((x, y, ref))
    rows = {}
    chips = [ref for ref in sorted(D.DRAMS)] + ["U1"]
    for ref in chips:
        res = {}
        for rail in ("VDD", "VPP"):
            balls = [(x, y) for rr, n, x, y, net in b.pads if rr == ref and net == rail]
            cp = caps[rail]
            if not balls or not cp:
                res[rail] = None
                continue
            B = np.array(balls)
            C = np.array([(x, y) for x, y, _ in cp])
            d = np.hypot(B[:, None, 0] - C[None, :, 0], B[:, None, 1] - C[None, :, 1])
            i, j = np.unravel_index(np.argmin(d), d.shape)
            res[rail] = (float(d[i, j]), cp[j][2])
        rows[ref] = res
    mu0 = 4e-7 * math.pi
    h_mm = [c["d_mm"] for c in pdn["vdd"]["cavities"]]
    h_par = 1.0 / sum(1.0 / h for h in h_mm) * 1e-3       # m, the two cavities in parallel
    r0 = 0.3                                              # mm, radius of the ball/via cluster the current leaves from
    f = 100e6
    zt = pdn["vdd"]["z_target_mohm"] * 1e-3
    zpk = pdn["vdd"]["peak_0.1_100MHz_mohm"] * 1e-3
    zt_pkg = 0.06 / ((SP_IDD4W - SP_IDD2N) * 1e-3)
    out = {}
    for ref, res in rows.items():
        if res.get("VDD"):
            d = res["VDD"][0]
            l = mu0 * h_par / (2 * math.pi) * math.log(max(d, 2 * r0) / r0)
            out[ref] = (2 * math.pi * f * l, d)
    z_add_max = max((v[0] for v in out.values()), default=0.0)
    over = [(zpk + v[0], ref, v[1]) for ref, v in out.items() if zpk + v[0] > zt_pkg]
    r.fail(zpk > zt or bool(over))
    vdd_d = sorted(((v["VDD"][0], ref, v["VDD"][1]) for ref, v in rows.items() if v["VDD"]), reverse=True)
    vpp_d = sorted(((v["VPP"][0], ref, v["VPP"][1]) for ref, v in rows.items() if v["VPP"]), reverse=True)
    r.value = (f"{len(chips)} parts; nearest VDD cap distance {vdd_d[-1][0]:.1f} to {vdd_d[0][0]:.1f} mm "
               f"(median {np.median([d[0] for d in vdd_d]):.1f}); nearest VPP cap {vpp_d[-1][0]:.1f} to {vpp_d[0][0]:.1f} mm "
               f"(median {np.median([d[0] for d in vpp_d]):.1f}); module PDN peak {zpk * 1e3:.1f} mOhm vs target "
               f"{zt * 1e3:.1f} mOhm; with the plane spreading at 100 MHz (worst {z_add_max * 1e3:.0f} mOhm) "
               f"{len(over)} DRAMs exceed the per package target {zt_pkg * 1e3:.0f} mOhm")
    for d, ref, c in vdd_d[:4]:
        r.worst.append(f"{ref}: nearest VDD cap {c} {d:.1f} mm, spreading {out[ref][0] * 1e3:.0f} mOhm at 100 MHz")
    for d, ref, c in vpp_d[:4]:
        r.worst.append(f"{ref}: nearest VPP cap {c} {d:.1f} mm")
    r.notes.append(f"radial spreading inductance mu0 h / (2 pi) ln(d / {r0} mm) with h = {h_par * 1e3:.3f} mm (the two "
                   f"VDD cavities in parallel); VPP has {len(caps['VPP'])} cap pads for {len(chips)} parts and no impedance "
                   "target, so its distances are report only; the chip's own die and package capacitance is not modelled")
    r.data = {"per_part": {ref: {k: (list(v) if v else None) for k, v in res.items()} for ref, res in rows.items()},
              "spreading_mohm": {ref: v[0] * 1e3 for ref, v in out.items()},
              "z_target_mohm": zt * 1e3, "z_target_pkg_mohm": zt_pkg * 1e3, "z_peak_mohm": zpk * 1e3}
    return r


SP_IDD4W, SP_IDD2N = 270.0, 69.0      # mA per 4H x4 package at DDR4-3200, Micron 3DS Table 40 (m3ds.txt lines 3553, 3545)


# ------------------------------------------------------------------ main
def jdefault(o):
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, float) and math.isinf(o):
        return None
    return str(o)


def main():
    ap = argparse.ArgumentParser(description="SI and EMI audit with numeric criteria")
    ap.add_argument("--board", default=G.PCB_PATH)
    ap.add_argument("--chains", default=None, help="routed_chains.json (default: design order)")
    ap.add_argument("--out", default=os.path.join(DOCS, "si-audit"))
    ap.add_argument("--fill", action="store_true", help="refill zones in memory")
    ap.add_argument("--kisi-dir", default=None, help="directory with current-crosstalk.json (default OUT/si)")
    ap.add_argument("--only", default=None, help="comma list of check numbers")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    only = {int(x) for x in args.only.split(",")} if args.only else set(range(1, 10))
    t0 = time.time()
    b = Board(args.board, fill=args.fill)
    print(f"board loaded in {time.time() - t0:.0f} s: "
          + ", ".join(f"{l} {len(b.tracks[l]['xy'])}" for l in SIG) + f", {len(b.vias)} vias")
    sec_path = os.path.join(args.out, "flyby-sections.json")
    data = FS.measure(args.board, args.chains, sec_path, board=b.b)
    flyby = SF.simulate(data)
    pdn_path = os.path.join(args.out, "si-pdn.json")
    if 9 in only:
        subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "si_pdn.py"),
                        "--board", args.board, "--out", args.out], check=True, capture_output=True)
        pdn = json.load(open(pdn_path))
    results = []
    kd = args.kisi_dir or os.path.join(args.out, "si")
    steps = [(1, lambda: check1(b)), (2, lambda: check2(b)), (3, lambda: check3(data)),
             (4, lambda: check4(b, b.b)), (5, lambda: check5(b, data, flyby)),
             (6, lambda: check6(b, kd)), (7, None), (8, lambda: check8(b)), (9, lambda: check9(b, pdn))]
    c5 = None
    for num, fn in steps:
        if num not in only:
            continue
        t = time.time()
        if num == 7:
            if c5 is None:
                c5 = check5(b, data, flyby)
            res = check7(data, flyby, c5)
        else:
            res = fn()
            if num == 5:
                c5 = res
        results.append(res)
        print(res.line())
        for n in res.notes:
            print("   note:", n)
        for w in res.worst:
            print("   -", w)
        print(f"   ({time.time() - t:.0f} s)")
        json.dump(res.dump(), open(os.path.join(args.out, f"check{num}.json"), "w"), indent=1, default=jdefault)
    summary = [{"check": r.num, "name": r.name, "verdict": r.verdict, "value": r.value, "criterion": r.criterion}
               for r in results]
    json.dump({"board": os.path.abspath(args.board), "chains": args.chains, "checks": summary},
              open(os.path.join(args.out, "audit.json"), "w"), indent=1, default=jdefault)
    print("\nSUMMARY: " + ", ".join(f"{r.num} {r.verdict}" for r in results))


if __name__ == "__main__":
    main()
