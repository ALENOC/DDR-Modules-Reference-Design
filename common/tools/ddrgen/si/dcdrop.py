"""DC check of a supply net on its real copper: voltage drop, current per via, per track and per contact.

The filled zones of every layer are a grid of square cells with the sheet resistance of the copper, every track is a
resistor, every via a plated barrel between the layers it touches. Feeding pads sit at zero volt behind a contact
resistance, the loads draw a fixed current. The solution is the drop at every load and the current in every part.

Allowed currents follow IPC-2221: I = k dT^0.44 A^0.725 with A in square mils, k = 0.048 outside and 0.024 inside the
board. The formula is on the safe side for short tracks between planes. Vias count as inner copper."""
import collections
import math
import re

import numpy as np
from PIL import Image, ImageDraw
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.sparse.linalg import LinearOperator, cg, spsolve

M = 1e6
RHO = 1.72e-8 * (1 + 0.0039 * 45)       # ohm m, copper at 65 C
PLATING = 0.020                         # mm of copper in the hole, IPC-6012 class 2 average


def allowed(area_mm2, inner, dt=10.0):
    """A for a temperature rise of dt kelvin."""
    return (0.024 if inner else 0.048) * dt ** 0.44 * (area_mm2 * 1550.0) ** 0.725


def via_area(drill):
    return math.pi * (drill + PLATING) * PLATING


def copper(board):
    """{layer id: copper thickness in mm} and {layer id: depth in mm} from the stackup in the board file."""
    text = open(board.GetFileName(), encoding="utf-8").read(200000)
    i = text.index("(stackup")
    t, z, depth = {}, {}, 0.0
    for m in re.finditer(r'\(layer "([^"]+)"\s*\(type "([^"]+)"\)(.*?)(?=\(layer "|\(copper_finish|\(dielectric_constraints)', text[i:], re.S):
        name, kind, rest = m.groups()
        d = sum(float(x) for x in re.findall(r"\(thickness ([0-9.]+)", rest))
        if kind == "copper":
            lay = board.GetLayerID(name)
            t[lay], z[lay] = d, depth + d / 2
        if kind == "copper" or kind in ("core", "prepreg"):
            depth += d
    if set(t) != set(board.GetEnabledLayers().CuStack()):
        raise SystemExit("the stackup of %s does not list every copper layer" % board.GetFileName())
    return t, z


def solve(board, net, feed, load, grid=0.25, r_feed=0.010, extra=()):
    """feed: [(ref, pad number)], load: {(ref, pad number): A}. extra: other parts in the path of the current, each
    ((ref, pad), (ref, pad), ohm). Returns a dictionary, see the last lines."""
    import pcbnew as P
    thick, depth = copper(board)
    bb = board.GetBoardEdgesBoundingBox()
    x0, y0 = bb.GetLeft() / M - 0.5, bb.GetTop() / M - 0.5
    nx, ny = int((bb.GetWidth() / M + 1) / grid), int((bb.GetHeight() / M + 1) / grid)
    cu = [x for x in board.GetEnabledLayers().CuStack()]
    rows, cols, vals = [], [], []
    count = [0]
    mask, first = {}, {}

    up = {}

    def find(i):
        while up.get(i, i) != i:
            up[i] = up.get(up[i], up[i])
            i = up[i]
        return i

    def res(a, b, ohm):
        if ohm < 0.9e-3 * 0.2:                                   # the same place: one node instead of a tiny resistor
            a, b = find(a), find(b)
            if a != b:
                up[a] = b
            return
        g = 1.0 / ohm
        rows.extend((a, b, a, b))
        cols.extend((a, b, b, a))
        vals.extend((g, g, -g, -g))

    for lay in cu:                                              # planes and copper areas
        im = Image.new("1", (nx, ny), 0)
        any_ = False
        for z in board.Zones():
            if z.GetNetname() != net or not z.IsOnLayer(lay):
                continue
            q = z.GetFilledPolysList(lay)
            for i in range(q.OutlineCount()):
                one = Image.new("1", (nx, ny), 0) if q.HoleCount(i) else im
                d = ImageDraw.Draw(one)
                o = q.Outline(i)
                pts = [((o.CPoint(k).x / M - x0) / grid - 0.5, (o.CPoint(k).y / M - y0) / grid - 0.5) for k in range(o.PointCount())]
                if len(pts) < 3:
                    continue
                d.polygon(pts, fill=1)
                for h in range(q.HoleCount(i)):
                    c = q.Hole(i, h)
                    d.polygon([((c.CPoint(k).x / M - x0) / grid - 0.5, (c.CPoint(k).y / M - y0) / grid - 0.5) for k in range(c.PointCount())], fill=0)
                if one is not im:
                    im = Image.fromarray(np.array(im) | np.array(one))
                any_ = True
        if not any_:
            continue
        m = np.array(im)
        ids = np.full(m.shape, -1, np.int64)
        ids[m] = np.arange(m.sum()) + count[0]
        count[0] += int(m.sum())
        g = thick[lay] * 1e-3 / RHO
        for a, b in ((ids[:, :-1], ids[:, 1:]), (ids[:-1], ids[1:])):
            k = (a >= 0) & (b >= 0)
            a, b = a[k], b[k]
            rows.append(np.concatenate((a, b, a, b)))
            cols.append(np.concatenate((a, b, b, a)))
            vals.append(np.concatenate((np.full(2 * len(a), g), np.full(2 * len(a), -g))))
        mask[lay] = ids
    rows_a, cols_a, vals_a = [r for r in rows], [c for c in cols], [v for v in vals]
    rows, cols, vals = [], [], []

    def cell(lay, x, y, reach=0):
        ids = mask.get(lay)
        if ids is None:
            return []
        i, j = int((y - y0) / grid), int((x - x0) / grid)
        w = ids[max(0, i - reach):i + reach + 1, max(0, j - reach):j + reach + 1]
        return [int(q) for q in w[w >= 0]]

    node = {}

    def at(key):
        if key not in node:
            node[key] = count[0]
            count[0] += 1
        return node[key]

    tiny = 1e-6
    pads = [(f.GetReference(), p) for f in board.GetFootprints() for p in f.Pads() if p.GetNetname() == net]
    tracks = [t for t in board.GetTracks() if t.GetNetname() == net and t.Type() != P.PCB_VIA_T]
    vias = [t for t in board.GetTracks() if t.GetNetname() == net and t.Type() == P.PCB_VIA_T]
    key = lambda lay, v: (lay, round(v.x / 2000), round(v.y / 2000))            # noqa: E731
    parts = []
    ends = collections.defaultdict(set)
    for t in tracks:
        lay, L, w = t.GetLayer(), t.GetLength() / M, t.GetWidth() / M
        if L < 1e-3:
            continue
        a, b = at(key(lay, t.GetStart())), at(key(lay, t.GetEnd()))
        res(a, b, RHO * L * 1e-3 / (w * thick[lay] * 1e-6))
        parts.append(("track", a, b, RHO * L * 1e-3 / (w * thick[lay] * 1e-6), t, w * thick[lay], lay not in (P.F_Cu, P.B_Cu)))
        for v in (t.GetStart(), t.GetEnd()):
            ends[lay].add((v.x, v.y))
    tip = {lay: np.array(sorted(e), float).reshape(-1, 2) for lay, e in ends.items()}
    for t in tracks:                                            # an end on the body of another track of the net
        lay = t.GetLayer()
        s, e, w = t.GetStart(), t.GetEnd(), t.GetWidth() / 2
        L2 = (e.x - s.x) ** 2 + (e.y - s.y) ** 2
        z = tip[lay]
        near = (z[:, 0] >= min(s.x, e.x) - w) & (z[:, 0] <= max(s.x, e.x) + w) & (z[:, 1] >= min(s.y, e.y) - w) & (z[:, 1] <= max(s.y, e.y) + w)
        for x, y in ((int(q[0]), int(q[1])) for q in z[near]):
            if L2 and (x, y) not in ((s.x, s.y), (e.x, e.y)):
                u = ((x - s.x) * (e.x - s.x) + (y - s.y) * (e.y - s.y)) / L2
                if 0 < u < 1 and math.hypot(x - s.x - u * (e.x - s.x), y - s.y - u * (e.y - s.y)) < w:
                    r = RHO * t.GetLength() / M * 1e-3 / (t.GetWidth() / M * thick[lay] * 1e-6)
                    n = at((lay, round(x / 2000), round(y / 2000)))
                    res(n, at(key(lay, s)), max(tiny, r * u))
                    res(n, at(key(lay, e)), max(tiny, r * (1 - u)))
    for lay, es in ends.items():
        for x, y in es:
            for c in cell(lay, x / M, y / M)[:1]:
                res(at((lay, round(x / 2000), round(y / 2000))), c, tiny)
    boxes = {}
    for lay in cu:
        on = [(ref, q) for ref, q in pads if q.IsOnLayer(lay)]
        bb_ = [q.GetBoundingBox() for _r, q in on]
        boxes[lay] = on, np.array([(z.GetLeft(), z.GetTop(), z.GetRight(), z.GetBottom()) for z in bb_], float).reshape(-1, 4)
    tips = {lay: (sorted(e), np.array(sorted(e), float).reshape(-1, 2)) for lay, e in ends.items()}
    for v in vias:
        p, d = v.GetPosition(), v.GetDrill() / M
        prev = None
        for lay in cu:
            r = max(1, int(round(d / 2 / grid)))
            c = cell(lay, p.x / M, p.y / M, r)
            hit = []
            if lay in tips:
                near = np.hypot(tips[lay][1][:, 0] - p.x, tips[lay][1][:, 1] - p.y) < v.GetWidth(lay) / 2
                hit = [tips[lay][0][k] for k in np.flatnonzero(near)]
            on, z = boxes[lay]
            near = (z[:, 0] <= p.x) & (z[:, 2] >= p.x) & (z[:, 1] <= p.y) & (z[:, 3] >= p.y)
            pad = [on[k] for k in np.flatnonzero(near) if on[k][1].HitTest(p)]
            if not c and not hit and not pad:
                continue
            n = at(("via", p.x, p.y, lay))
            for q in c:
                res(n, q, tiny * 100)
            for q in hit:
                res(n, at((lay, round(q[0] / 2000), round(q[1] / 2000))), tiny)
            for ref, q in pad:
                res(n, at(("pad", ref, q.GetNumber(), q.GetPosition().x, q.GetPosition().y)), tiny)
            if prev is not None:
                h = depth[lay] - depth[prev[1]]
                o = RHO * h * 1e-3 / (via_area(d) * 1e-6)
                res(prev[0], n, o)
                parts.append(("via", prev[0], n, o, v, via_area(d), True))
            prev = (n, lay)
    where = collections.defaultdict(list)
    for ref, q in pads:
        n = at(("pad", ref, q.GetNumber(), q.GetPosition().x, q.GetPosition().y))
        where[ref, q.GetNumber()].append(n)
        for lay in cu:
            if not q.IsOnLayer(lay):
                continue
            box = q.GetBoundingBox()
            r = int(max(box.GetWidth(), box.GetHeight()) / M / 2 / grid) + 1
            ids = mask.get(lay)
            if ids is not None:
                i, j = int((q.GetPosition().y / M - y0) / grid), int((q.GetPosition().x / M - x0) / grid)
                for a in range(max(0, i - r), min(ny, i + r + 1)):
                    for b in range(max(0, j - r), min(nx, j + r + 1)):
                        if ids[a, b] >= 0 and q.HitTest(P.VECTOR2I(int((x0 + (b + 0.5) * grid) * M), int((y0 + (a + 0.5) * grid) * M))):
                            res(n, int(ids[a, b]), tiny * 100)
            for x, y in ends.get(lay, ()):
                if box.GetLeft() <= x <= box.GetRight() and box.GetTop() <= y <= box.GetBottom() and q.HitTest(P.VECTOR2I(int(x), int(y))):
                    res(n, at((lay, round(x / 2000), round(y / 2000))), tiny)
    for a, b, ohm in extra:
        res(where[a][0], where[b][0], ohm)
    n = count[0]
    cur = np.zeros(n)
    ground = np.zeros(n)
    total = 0.0
    lost = []
    for k, amp in load.items():
        if not where.get(k):
            lost.append(k)
            continue
        for q in where[k]:
            cur[q] -= amp / len(where[k])
        total += amp
    fed = [(k, q) for k in feed for q in where.get(k, ())]
    for _k, q in fed:
        ground[q] += 1.0 / r_feed
    own = np.arange(n)
    for i in up:
        own[i] = find(i)
    r_ = own[np.concatenate([np.atleast_1d(q) for q in rows_a] + [np.array(rows, np.int64), np.arange(n)])]
    c_ = own[np.concatenate([np.atleast_1d(q) for q in cols_a] + [np.array(cols, np.int64), np.arange(n)])]
    v_ = np.concatenate([np.atleast_1d(q) for q in vals_a] + [np.array(vals, float), ground])
    live = np.zeros(n, bool)                                     # only copper that hangs together with a feeding pad
    G = coo_matrix((v_, (r_, c_)), shape=(n, n)).tocsr()
    _k, lab = connected_components(G, directed=False)
    live[np.isin(lab, np.unique(lab[own[[q for _k2, q in fed]]]))] = True
    live &= own == np.arange(n)
    for k in list(load):
        if where.get(k) and not all(live[own[q]] for q in where[k]):
            lost.append(k)
    use = np.flatnonzero(live)
    rhs = np.bincount(own, weights=cur, minlength=n)[use]
    A = G[use][:, use].tocsr()
    if len(use) < 20000:
        v = spsolve(A.tocsc(), rhs)
    else:                                                        # planes: conjugate gradients, a few MB instead of a few GB
        d = 1.0 / A.diagonal()
        v, bad = cg(A, rhs, rtol=1e-9, maxiter=20000, M=LinearOperator(A.shape, lambda x: d * x))
        if bad or np.abs(A @ v - rhs).sum() > 1e-4 * total:
            raise SystemExit("%s: the solution did not converge" % net)
    V = np.zeros(n)
    V[use] = v
    V = V[own]
    out = [(abs(V[a] - V[b]) / o, area, inner, t, kind) for kind, a, b, o, t, area, inner in parts]
    drop = {k: -float(np.mean([V[q] for q in where[k]])) for k in load if where.get(k)}
    return {"drop": drop, "total": total, "lost": lost,
            "feed": {k: float(-V[q] / r_feed) for k, q in fed},
            "via": sorted(((i, i / allowed(a, True), t) for i, a, _n, t, k in out if k == "via"), key=lambda q: -q[1]),
            "track": sorted(((i, i / allowed(a, inn), t) for i, a, inn, t, k in out if k == "track"), key=lambda q: -q[1]),
            "V": V, "mask": mask, "origin": (x0, y0, grid)}


def pads_of(board, net, parts):
    """[(ref, pad number)] of the pads of `net` on the parts whose reference matches the expression."""
    return [(f.GetReference(), p.GetNumber()) for f in board.GetFootprints() if re.fullmatch(parts, f.GetReference())
            for p in f.Pads() if p.GetNetname() == net]


def share(board, net, parts, amp):
    """Load of `amp` per part, spread over its pads of the net."""
    q = pads_of(board, net, parts)
    n = collections.Counter(r for r, _p in q)
    return {k: amp / n[k[0]] for k in q}


def report(board, cases, out, title, intro):
    """Solve every case and write the page `out`. cases: dictionaries with name, net, feed, load, limit (mV), basis and,
    when needed, grid, r_feed, contact (what the feeding pads are). Returns the rows; stops when a limit is exceeded."""
    import json
    rows, L = [], ["# " + title, ""] + intro + [
        "", "| Supply | Current | Largest drop (limit) | at | Most loaded via | Most loaded track | Per feeding pad | Result |",
        "|---|---:|---:|---|---:|---:|---:|---|"]
    for c in cases:
        r = solve(board, c["net"], c["feed"], c["load"], grid=c.get("grid", 0.25), r_feed=c.get("r_feed", 0.010))
        if r["lost"]:
            raise SystemExit("%s: no copper to %s" % (c["name"], r["lost"][:4]))
        at = max(r["drop"], key=r["drop"].get)
        mv = 1e3 * r["drop"][at]
        v = r["via"][0] if r["via"] else None
        # a track is judged by its heat when it is short: 3 mm between larger copper stay cool
        t = next((q for q in r["track"] if q[2].GetLength() / M > 0.05), None)
        ok = mv <= c["limit"] and (v is None or v[1] <= 1.0) and (t is None or t[1] <= 1.0)
        rows.append({"supply": c["name"], "net": c["net"], "amps": r["total"], "drop_mv": mv, "limit_mv": c["limit"], "at": "%s.%s" % at,
                     "via_a": v[0] if v else 0.0, "via_share": v[1] if v else 0.0, "track_a": t[0] if t else 0.0,
                     "track_share": t[1] if t else 0.0, "feed_a": max(r["feed"].values()), "ok": bool(ok), "basis": c["basis"]})
        q = rows[-1]
        L.append("| %s | %.2f A | %.1f mV (%.0f) | %s | %s | %s | %.2f A | %s |" % (
            q["supply"], q["amps"], mv, c["limit"], q["at"], "%.2f A, %.0f %%" % (q["via_a"], 100 * q["via_share"]) if v else "none",
            "%.2f A, %.0f %%" % (q["track_a"], 100 * q["track_share"]) if t else "none", q["feed_a"], "ok" if ok else "**too thin**"))
        print("%-22s %.2f A %6.1f mV of %.0f  via %3.0f %%  track %3.0f %%  %s" % (
            q["supply"], q["amps"], mv, c["limit"], 100 * q["via_share"], 100 * q["track_share"], "ok" if ok else "TOO THIN"), flush=True)
    L += ["", "The percentage is the share of the current that heats the part by 10 kelvin (IPC-2221). Vias count as inner copper with",
          "%.0f um of plating, copper is taken at 65 C. The formula is made for long tracks in still air, so it is on the safe side here." % (PLATING * 1000),
          "The drop includes 10 mohm per card contact where the supply enters through the edge connector.", "", "Currents used:", ""]
    L += ["- %s: %s" % (q["supply"], q["basis"]) for q in rows]
    open(out + ".md", "w").write("\n".join(L) + "\n")
    json.dump(rows, open(out + ".json", "w"), indent=1)
    bad = [q["supply"] for q in rows if not q["ok"]]
    if bad:
        raise SystemExit("too thin: " + ", ".join(bad))
    return rows
