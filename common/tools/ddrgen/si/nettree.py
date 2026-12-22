"""Channel model of a routed net as a tree of its real copper.

`extract` reads one net from a pcbnew board: every track is split where another
track end or a via of the net lands on it, vias join the layers, pads are nodes.
The shortest-path tree from the source pad keeps every branch, so routing stubs
and the front/back split of a two rank module are part of the model.

`solve` returns the voltage per volt of source EMF at the die of every load:
lossy RLGC lines (ddrgen.si.flyby), a shunt capacitance per via, and at each load
a package line followed by the die capacitance and an optional ODT resistor.

`eye` gives the worst case (peak distortion) eye, `prbs` a PRBS7 waveform and
`arrival` the 50 % crossing of the step response. No jitter, no crosstalk.
"""
import heapq
import math
from dataclasses import dataclass

import numpy as np

from . import flyby as FB

NM = 1e6


@dataclass
class Load:
    c_pf: float                 # die (silicon pad) capacitance
    r_odt: float = math.inf     # on-die termination, small signal
    pkg_ps: float = 20.0        # package delay
    pkg_z0: float = 45.0        # package line impedance


def extract(board, net, source, tol_nm=2000, touch=False, chain=None):
    """{'root', 'edges': {node: [(child, layer, mm)]}, 'pads': {ref: node}, 'mm': {ref: length}}
    `source` is the reference of the driving part (its pads of the net join). With `touch`
    track ends that only overlap as copper are joined too; used when a pad is not reached. `chain`
    lists the parts of a fly-by net in order: only the copper on the way from one to the next is used."""
    import pcbnew as P
    tracks, vias, pads = [], [], []
    for t in board.GetTracks():
        if t.GetNetname() != net:
            continue
        if t.Type() == P.PCB_VIA_T:
            vias.append((t.GetPosition().x, t.GetPosition().y))
        else:
            s, e = t.GetStart(), t.GetEnd()
            tracks.append((t.GetLayer(), (s.x, s.y), (e.x, e.y), t.GetWidth() / 2))
    for fp in board.GetFootprints():
        for p in fp.Pads():
            if p.GetNetname() == net:
                pads.append((fp.GetReference(), p))
    adj = {}

    def link(a, b, mm, lay):
        adj.setdefault(a, []).append((b, mm, lay))
        adj.setdefault(b, []).append((a, mm, lay))

    lname = {}
    pts = {}                    # layer -> points where copper may join
    for lay, s, e, _h in tracks:
        lname[lay] = board.GetStandardLayerName(lay)
        pts.setdefault(lay, set()).update((s, e))
    for v in vias:
        for lay in pts:
            pts[lay].add(v)
    for lay, s, e, half in tracks:
        L = math.hypot(e[0] - s[0], e[1] - s[1])
        on = {0.0: s, 1.0: e}
        if L > 0:
            for q in pts[lay]:
                k = ((q[0] - s[0]) * (e[0] - s[0]) + (q[1] - s[1]) * (e[1] - s[1])) / L ** 2
                if 0 < k < 1:
                    d = math.hypot(q[0] - s[0] - k * (e[0] - s[0]), q[1] - s[1] - k * (e[1] - s[1]))
                    if d <= half:
                        on[k] = q
        ks = sorted(on)
        for a, b in zip(ks, ks[1:]):
            if on[a] != on[b]:
                link((lay,) + on[a], (lay,) + on[b], (b - a) * L / NM, "%s@%.3f" % (lname[lay], 2 * half / NM))
    if touch:
        for lay, qs in pts.items():
            qs = sorted(q for q in qs if (lay,) + q in adj)
            for i, q in enumerate(qs):
                for r in qs[i + 1:]:
                    if r[0] - q[0] > 50_000:
                        break
                    if math.hypot(q[0] - r[0], q[1] - r[1]) <= 50_000:
                        link((lay,) + q, (lay,) + r, 0.0, None)
    for i, v in enumerate(vias):
        for lay in pts:
            for q in pts[lay]:
                if math.hypot(q[0] - v[0], q[1] - v[1]) <= 100_000 and (lay,) + q in adj:
                    link(("via", v), (lay,) + q, 0.0, None)
    refs = {}
    for ref, p in pads:
        node = ("pad", ref, p.GetNumber())
        refs.setdefault(ref, node)
        for lay in pts:
            if not p.IsOnLayer(lay):
                continue
            for q in pts[lay]:
                # copper overlap counts, as in KiCad: half a track width of reach
                if p.HitTest(P.VECTOR2I(*q), 50_000):
                    link(node, (lay,) + q, 0.0, None)
    root = refs[source]
    if chain and all(x in refs for x in chain):
        use = {}
        for x, y in zip(chain, chain[1:]):
            way = _way(adj, refs[x], refs[y])
            if way is None:
                use = None
                break
            for u, v, mm, lay in way:
                use.setdefault(u, set()).add((v, mm, lay))
                use.setdefault(v, set()).add((u, mm, lay))
        if use:
            adj = {k: sorted(v, key=str) for k, v in use.items()}
    dist, prev, heap, n = {root: 0.0}, {}, [(0.0, 0, root)], 0
    while heap:
        d, _n, u = heapq.heappop(heap)
        if d > dist[u] + 1e-9:
            continue
        for v, mm, lay in adj.get(u, ()):
            if d + mm < dist.get(v, 1e9) - 1e-9:
                dist[v] = d + mm
                prev[v] = (u, lay, mm)
                n += 1
                heapq.heappush(heap, (d + mm, n, v))
    edges = {}
    for v, (u, lay, mm) in prev.items():
        edges.setdefault(u, []).append((v, lay, mm))
    missing = [r for r, nd in refs.items() if nd not in dist]
    if missing and not touch:
        return extract(board, net, source, tol_nm, True, chain)
    return {"net": net, "root": root, "edges": edges, "pads": {r: nd for r, nd in refs.items() if nd in dist},
            "mm": {r: dist[nd] for r, nd in refs.items() if nd in dist}, "missing": missing,
            "copper_mm": sum(math.hypot(e[0] - s[0], e[1] - s[1]) for _l, s, e, _h in tracks) / NM,
            "vias": len(vias)}


def _way(adj, a, b):
    """Shortest way from node a to node b: [(from, to, mm, layer)] or None."""
    dist, prev, heap, n = {a: 0.0}, {}, [(0.0, 0, a)], 0
    while heap:
        d, _n, u = heapq.heappop(heap)
        if u == b:
            break
        if d > dist[u] + 1e-9:
            continue
        for v, mm, lay in adj.get(u, ()):
            if d + mm < dist.get(v, 1e9) - 1e-9:
                dist[v] = d + mm
                prev[v] = (u, mm, lay)
                n += 1
                heapq.heappush(heap, (d + mm, n, v))
    if b not in dist:
        return None
    out = []
    while b != a:
        u, mm, lay = prev[b]
        out.append((u, b, mm, lay))
        b = u
    return out


def _pkg(f, ld):
    gl = 1j * 2 * np.pi * f * ld.pkg_ps * 1e-12
    return np.cosh(gl), ld.pkg_z0 * np.sinh(gl), np.sinh(gl) / ld.pkg_z0, np.cosh(gl)


def solve(tree, layers, loads, drv, f, rate, c_via_pf=0.3, source=None, host=None):
    """{ref: V_die / EMF} for every load. Write or CA: the host drives through
    drv (resistance plus host line). Read: `source` names the driving load, its
    ODT is replaced by drv.r, and the host end is `host`, a Load behind drv's line."""
    w = 2 * np.pi * f
    one = np.ones_like(f, dtype=complex)
    root = tree["root"]
    order, stack = [], [root]
    while stack:
        u = stack.pop()
        order.append(u)
        stack.extend(v for v, _l, _m in tree["edges"].get(u, ()))
    pad_ref = {nd: r for r, nd in tree["pads"].items() if r in loads}
    y_own, die = {}, {}
    for u in order:
        y = 0 * one
        if u[0] == "via":
            y = y + 1j * w * c_via_pf * 1e-12
        if u in pad_ref and pad_ref[u] != source:
            ld = loads[pad_ref[u]]
            a, b, c, d = _pkg(f, ld)
            yl = 1j * w * ld.c_pf * 1e-12 + 1.0 / ld.r_odt
            y = y + (c + d * yl) / (a + b * yl)
            die[pad_ref[u]] = 1.0 / (a + b * yl)
        y_own[u] = y
    mb = FB._mb_abcd(f, drv, rate)
    if source is not None:
        yh = 1j * w * host.c_pf * 1e-12 + 1.0 / host.r_odt
        a, b, c, d = mb
        y_own[root] = y_own[root] + (c + d * yh) / (a + b * yh)
    abcd = {}
    y_in = dict(y_own)
    for u in reversed(order):
        for v, lay, mm in tree["edges"].get(u, ()):
            m = FB._line_abcd(f, mm * 1e-3, _line(layers, lay)) if lay and mm > 0 else (one, 0 * one, 0 * one, one)
            abcd[v] = (u, m)
            a, b, c, d = m
            y_in[u] = y_in[u] + (c + d * y_in[v]) / (a + b * y_in[v])
    volt = {}
    if source is None:
        a, b, c, d = mb
        # EMF, driver resistance, host line, root admittance
        den = (a + b * y_in[root]) + drv.r * (c + d * y_in[root])
        volt[root] = 1.0 / den
        for u in order:
            for v, _lay, _mm in tree["edges"].get(u, ()):
                a, b, c, d = abcd[v][1]
                volt[v] = volt[u] / (a + b * y_in[v])
    else:
        # walk from the driving pad to the root, carrying the admittance seen away from it
        s = tree["pads"][source]
        path = [s]
        while path[-1] != root:
            path.append(abcd[path[-1]][0])
        away = {root: y_own[root] + sum((_branch(abcd[v][1], y_in[v]) for v, _l, _m in tree["edges"].get(root, ())
                                         if v != path[-2]), 0 * one)}
        for u, child in zip(reversed(path[:-1]), list(reversed(path[:-1]))[1:] + [None]):
            par = abcd[u][0]
            a, b, c, d = abcd[u][1]
            away[u] = (c + a * away[par]) / (d + b * away[par]) + y_own[u] + sum(
                (_branch(abcd[v][1], y_in[v]) for v, _l, _m in tree["edges"].get(u, ()) if v != child), 0 * one)
        ld = loads[source]
        a, b, c, d = _pkg(f, ld)
        yl = away[s]
        yc = 1j * w * ld.c_pf * 1e-12
        y_die = yc + (c + d * yl) / (a + b * yl)
        v_die = 1.0 / (1.0 + drv.r * y_die)
        volt[s] = v_die / (a + b * yl)
        for u, par in zip(path, path[1:]):
            a, b, c, d = abcd[u][1]
            volt[par] = volt[u] / (d + b * away[par])
        a, b, c, d = mb
        return {"host": volt[root] / (a + b * yh)}
    return {r: volt[nd] * die[r] for nd, r in pad_ref.items() if nd in volt}


def _line(layers, label):
    """Layer model of a run labelled "In2.Cu@0.115": the entry of that exact width,
    else the entry of the layer."""
    return layers.get(label) or layers[label.split("@")[0]]


def _branch(m, y):
    a, b, c, d = m
    return (c + d * y) / (a + b * y)


def grid(fmax=40e9, window=25e-9):
    df = 1.0 / window
    f = np.arange(int(fmax / df) + 1) * df
    f[0] = df * 1e-3
    return f, df


def pulse(H, f, df, ui, rise_ps, swing):
    H = H.copy()
    H[0] = H[0].real
    sigma = rise_ps * 1e-12 / 1.683
    edge = np.exp(-0.5 * (2 * np.pi * f * sigma) ** 2)
    spec = (1 - np.exp(-2j * np.pi * f * ui)) / (2j * np.pi * f)
    spec[0] = ui
    n = 2 * (len(f) - 1)
    return np.fft.irfft(H * spec * edge * swing, n) * n * df, 1.0 / (n * df)


def eye(p, dt, ui, level=0.0, dfe=0, dfe_max=0.05, n_isi=30):
    """Worst case eye of a pulse response: height at the best phase, width in UI
    where the opening exceeds `level`, and the opening against the phase. `dfe`
    postcursors are cancelled up to dfe_max volt each (receiver equaliser), with
    the tap weights fixed at the best sampling phase. Returns (height, width,
    phases, heights, (open from, open to) in seconds)."""
    ip = int(np.argmax(p))
    x = np.arange(-1.0, 1.0001, 1 / 64)
    t = np.arange(len(p)) * dt
    n_isi = min(n_isi, int(0.45 * t[-1] / ui))       # stay inside the periodic record
    m = np.arange(-n_isi, n_isi + 1)
    v = np.interp(((ip * dt + x[:, None] * ui + m[None, :] * ui)) % t[-1], t, p)
    cur = v[:, n_isi]
    isi = np.abs(np.delete(v, n_isi, axis=1)).sum(axis=1)
    h = cur - isi
    if dfe:
        k0 = int(np.argmax(h))
        for _ in range(2):
            taps = np.clip(v[k0, n_isi + 1:n_isi + 1 + dfe], -dfe_max, dfe_max)
            w = v.copy()
            w[:, n_isi + 1:n_isi + 1 + dfe] -= taps
            h = cur - np.abs(np.delete(w, n_isi, axis=1)).sum(axis=1)
            k0 = int(np.argmax(h))
    k0 = int(np.argmax(h))
    lo = hi = k0
    if h[k0] < level:
        return float(h[k0]), 0.0, x, h, None
    while lo > 0 and h[lo - 1] >= level:
        lo -= 1
    while hi < len(h) - 1 and h[hi + 1] >= level:
        hi += 1
    return float(h[k0]), float(min(1.0, x[hi] - x[lo])), x, h, (ip * dt + x[lo] * ui, ip * dt + x[hi] * ui)


def arrival(H, f, df, rise_ps):
    """Time (ps) of the 50 % crossing of the step response."""
    H = H.copy()
    H[0] = H[0].real
    sigma = rise_ps * 1e-12 / 1.683
    n = 2 * (len(f) - 1)
    s = np.cumsum(np.fft.irfft(H * np.exp(-0.5 * (2 * np.pi * f * sigma) ** 2), n))
    half = 0.5 * s[n // 2]
    i = int(np.argmax(s >= half))
    return (i - 1 + (half - s[i - 1]) / (s[i] - s[i - 1])) / (n * df) * 1e12


def prbs(p, dt, ui, periods=2):
    """Voltage of a PRBS7 pattern through pulse response p. Returns (v, spu), one
    sample every ui / spu, resampled so that a bit is a whole number of samples."""
    spu = 64
    t = np.arange(0, len(p) * dt, ui / spu)
    pk = np.interp(t, np.arange(len(p)) * dt, p)
    state, bits = 0x7F, []
    for _ in range(127 * periods):
        b = ((state >> 6) ^ (state >> 5)) & 1
        state = ((state << 1) | b) & 0x7F
        bits.append(b)
    u = np.zeros(len(bits) * spu)
    u[::spu] = bits
    n = len(u) + len(pk)
    return np.fft.irfft(np.fft.rfft(u, n) * np.fft.rfft(pk, n), n)[:len(u)], spu
