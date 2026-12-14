"""Move inner layer signal tracks that run closer than 0.3 mm to the edge of
their reference plane fill (si_audit check 8a) a little further inside it.

usage: python3 edge_nudge.py BOARD.kicad_pcb

Also fixes check 1 void runs (a track over more than 1 mm of plane void) the
same way. The violations come from si_audit.py --only 1,8. For each one the straight run
of collinear same-net segments through the reported point is offset
sideways by 0.05 to 0.30 mm (both sides, smallest first), joined back to its
original end points with 45 degree jogs. A candidate must keep 0.1 mm to all
other-net copper on the layer and must clear the violation in a new
si_audit run without adding another one; else the board goes back."""
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
OX = OY = 50.0
CLEAR = 0.1
OFFSETS = (0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50)
SUPPLY = {"GND", "VDD", "VPP", "VTT"}
NM = 1e6


def audit8(path):
    """Violations of si_audit check 8a (inner track near the plane fill edge)
    and check 1 (void run over 1 mm) on a board file:
    {(kind, layer, net): (x, y)} in board mm, kind "edge" or "void"."""
    out = tempfile.mkdtemp()
    subprocess.run([sys.executable, os.path.join(HERE, "si_audit.py"), "--board", path,
                    "--out", out, "--only", "1,8"], capture_output=True, text=True)
    res = {}
    d8 = json.load(open(os.path.join(out, "check8.json")))
    for v in d8["data"]["inner_violations"]:
        res[("edge", v["layer"], v["net"])] = (v["at"][0] + OX, v["at"][1] + OY)
    d1 = json.load(open(os.path.join(out, "check1.json")))
    for v in d1["data"]["void_runs"]:
        res[("void", v["layer"], v["net"])] = (v["at"][0] + OX, v["at"][1] + OY)
    shutil.rmtree(out, ignore_errors=True)
    return res


def seg_pt(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


def seg_seg(a, b, c, d):
    """Distance between segments ab and cd (no crossing test needed for a
    check against tracks that never crossed: crossing gives 0 through the
    end point distances only when they touch, so test crossing too)."""
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(seg_pt(*c, *a, *b), seg_pt(*d, *a, *b), seg_pt(*a, *c, *d), seg_pt(*b, *c, *d))


def mm(v):
    return (v.x / NM, v.y / NM)


def same(p, q, tol=1e-4):
    return abs(p[0] - q[0]) < tol and abs(p[1] - q[1]) < tol


def find_run(b, lid, net, x, y):
    tr = [t for t in b.GetTracks() if t.Type() == P.PCB_TRACE_T and t.GetLayer() == lid
          and t.GetNetname() == net]
    hit = None
    for t in tr:
        a, c = mm(t.GetStart()), mm(t.GetEnd())
        if seg_pt(x, y, *a, *c) < 0.02:
            hit = t
            break
    if hit is None:
        return None
    a, c = mm(hit.GetStart()), mm(hit.GetEnd())
    L = math.hypot(c[0] - a[0], c[1] - a[1])
    if L == 0:
        return None
    u = ((c[0] - a[0]) / L, (c[1] - a[1]) / L)
    run = [hit]

    def collinear(t):
        p, q = mm(t.GetStart()), mm(t.GetEnd())
        return all(abs((r[0] - a[0]) * u[1] - (r[1] - a[1]) * u[0]) < 1e-4 for r in (p, q))
    grown = True
    while grown:
        grown = False
        ends = [mm(t.GetStart()) for t in run] + [mm(t.GetEnd()) for t in run]
        for t in tr:
            if t in run or not collinear(t):
                continue
            p, q = mm(t.GetStart()), mm(t.GetEnd())
            if any(same(p, e) or same(q, e) for e in ends):
                run.append(t)
                grown = True
    proj = []
    for t in run:
        for p in (mm(t.GetStart()), mm(t.GetEnd())):
            proj.append(((p[0] - a[0]) * u[0] + (p[1] - a[1]) * u[1], p))
    proj.sort()
    return run, proj[0][1], proj[-1][1], u, hit.GetWidth() / NM, hit.GetNet()


def obstacles(b, lid, net):
    segs, discs = [], []
    for t in b.GetTracks():
        if t.GetNetname() == net:
            continue
        if t.Type() == P.PCB_VIA_T:
            # hole clearance 0.2 mm: the drill edge counts as copper + 0.1
            discs.append((mm(t.GetPosition()), max(t.GetWidth(lid) / NM / 2,
                                                   t.GetDrillValue() / NM / 2 + 0.1)))
        elif t.Type() == P.PCB_TRACE_T and t.GetLayer() == lid:
            segs.append((mm(t.GetStart()), mm(t.GetEnd()), t.GetWidth() / NM / 2))
    for fp in b.Footprints():
        for pad in fp.Pads():
            if pad.GetNetname() == net or not pad.IsOnLayer(lid):
                continue
            s = pad.GetSize(lid) if hasattr(pad, "GetSize") else pad.GetSize()
            discs.append((mm(pad.GetPosition()), max(s.x, s.y) / NM / 2))
    return segs, discs


def clear_ok(new, w, obs):
    segs, discs = obs
    for a, c in new:
        for p, q, hw in segs:
            if seg_seg(a, c, p, q) < CLEAR + w / 2 + hw - 1e-6:
                return False
        for p, r in discs:
            if seg_pt(p[0], p[1], *a, *c) < CLEAR + w / 2 + r - 1e-6:
                return False
    return True


def fixed_end(b, net, lid, p):
    """True when p sits on a via or a pad of the net, or another same-net
    track end lies close by without sharing the point (a join made by copper
    overlap): an end that cannot move."""
    for t in b.GetTracks():
        if t.Type() == P.PCB_TRACE_T and t.GetNetname() == net and t.GetLayer() == lid:
            for q in (mm(t.GetStart()), mm(t.GetEnd())):
                d = math.hypot(q[0] - p[0], q[1] - p[1])
                if 1e-4 < d < 0.11:
                    return True
    for t in b.GetTracks():
        if t.Type() == P.PCB_VIA_T and t.GetNetname() == net and same(mm(t.GetPosition()), p, 1e-3):
            return True
    for fp in b.Footprints():
        for pad in fp.Pads():
            if pad.GetNetname() == net and pad.IsOnLayer(lid) and same(mm(pad.GetPosition()), p, 1e-3):
                return True
    return False


def neighbours(b, net, lid, run, moved):
    """Same-net segments on the layer, outside the run, joined at a moved end:
    [(track, start, end, old point, new point)]."""
    res = []
    for t in b.GetTracks():
        if t.Type() != P.PCB_TRACE_T or t.GetLayer() != lid or t.GetNetname() != net or t in run:
            continue
        p, q = mm(t.GetStart()), mm(t.GetEnd())
        for o, n in moved:
            if same(p, o) or same(q, o):
                res.append((t, p, q, o, n))
    return res


def free_ends(b, net, lid):
    """Track ends of the net on the layer that touch no other copper of the
    net (no other track, via or pad within its copper): a dangling end."""
    segs, discs = [], []
    for t in b.GetTracks():
        if t.GetNetname() != net:
            continue
        if t.Type() == P.PCB_VIA_T:
            discs.append((mm(t.GetPosition()), t.GetWidth(lid) / NM / 2))
        elif t.Type() == P.PCB_TRACE_T and t.GetLayer() == lid:
            segs.append((t, mm(t.GetStart()), mm(t.GetEnd()), t.GetWidth() / NM / 2))
    for fp in b.Footprints():
        for pad in fp.Pads():
            if pad.GetNetname() == net and pad.IsOnLayer(lid):
                s = pad.GetSize(lid) if hasattr(pad, "GetSize") else pad.GetSize()
                discs.append((mm(pad.GetPosition()), min(s.x, s.y) / NM / 2))
    n = 0
    for t, a, c, _hw in segs:
        for e in (a, c):
            if any(math.hypot(e[0] - p[0], e[1] - p[1]) <= r + 1e-4 for p, r in discs):
                continue
            if any(o is not t and seg_pt(e[0], e[1], *p, *q) <= hw + 1e-4 for o, p, q, hw in segs):
                continue
            n += 1
    return n


def save_copy(b, path, tmpdir):
    stem = os.path.join(tmpdir, "nudge")
    P.SaveBoard(stem + ".kicad_pcb", b)
    base = os.path.splitext(path)[0]
    for e in (".kicad_pro", ".kicad_dru"):
        if os.path.exists(base + e):
            shutil.copy(base + e, stem + e)
    return stem + ".kicad_pcb"


def main(path):
    b = P.LoadBoard(path)
    viol = audit8(path)
    tmpdir = tempfile.mkdtemp()
    fixed = 0
    for (kind, lay, net), (x, y) in sorted(viol.items()):
        if net in SUPPLY:
            continue
        lid = getattr(P, lay.replace(".", "_"), None)
        found = find_run(b, lid, net, x, y) if lid is not None else None
        if found is None:
            print("edge nudge %s %s: run not found" % (net, lay), flush=True)
            continue
        run, A, B, u, w, netinfo = found
        Lrun = math.hypot(B[0] - A[0], B[1] - A[1])
        obs = obstacles(b, lid, net)
        ends0 = free_ends(b, net, lid)
        nrm = (-u[1], u[0])
        done = False
        for d in OFFSETS:
            if Lrun < 2 * d + 0.1:
                break
            for s in (1, -1):
                ox, oy = nrm[0] * d * s, nrm[1] * d * s
                # an end on a via or pad stays and gets a 45 degree jog; a free
                # end (joining another segment) moves with the run and drags
                # the joined segment end along
                new, moved = [], []
                if fixed_end(b, net, lid, A):
                    A2 = (A[0] + ox + u[0] * d, A[1] + oy + u[1] * d)
                    new.append((A, A2))
                else:
                    A2 = (A[0] + ox, A[1] + oy)
                    moved.append((A, A2))
                if fixed_end(b, net, lid, B):
                    B2 = (B[0] + ox - u[0] * d, B[1] + oy - u[1] * d)
                    tail = [(B2, B)]
                else:
                    B2 = (B[0] + ox, B[1] + oy)
                    tail = []
                    moved.append((B, B2))
                new += [(A2, B2)] + tail
                nb = neighbours(b, net, lid, run, moved)
                chk = new + [(q2 if same(p, o) else p, q2 if same(q, o) else q)
                             for t, p, q, o, q2 in nb]
                if not clear_ok(chk, w, obs):
                    continue
                saved = [(mm(t.GetStart()), mm(t.GetEnd())) for t in run]
                for t, p, q, o, q2 in nb:
                    if same(p, o):
                        t.SetStart(P.VECTOR2I(int(round(q2[0] * NM)), int(round(q2[1] * NM))))
                    else:
                        t.SetEnd(P.VECTOR2I(int(round(q2[0] * NM)), int(round(q2[1] * NM))))
                for t in run:
                    b.Delete(t)
                added = []
                for p, q in new:
                    t = P.PCB_TRACK(b)
                    t.SetStart(P.VECTOR2I(int(round(p[0] * NM)), int(round(p[1] * NM))))
                    t.SetEnd(P.VECTOR2I(int(round(q[0] * NM)), int(round(q[1] * NM))))
                    t.SetLayer(lid)
                    t.SetWidth(int(round(w * NM)))
                    t.SetNet(netinfo)
                    b.Add(t)
                    added.append(t)
                # no new dangling end (a branch joined inside the run)
                after = audit8(save_copy(b, path, tmpdir)) if free_ends(b, net, lid) <= ends0 else {(kind, lay, net): None}
                if (kind, lay, net) not in after and set(after) <= set(viol):
                    print("edge nudge %s %s: run of %.2f mm offset %.2f mm" % (net, lay, Lrun, d * s), flush=True)
                    fixed += 1
                    done = True
                    run = added
                    break
                for t in added:
                    b.Delete(t)
                for t, p, q, o, q2 in nb:
                    t.SetStart(P.VECTOR2I(int(round(p[0] * NM)), int(round(p[1] * NM))))
                    t.SetEnd(P.VECTOR2I(int(round(q[0] * NM)), int(round(q[1] * NM))))
                run = []
                for p, q in saved:
                    t = P.PCB_TRACK(b)
                    t.SetStart(P.VECTOR2I(int(round(p[0] * NM)), int(round(p[1] * NM))))
                    t.SetEnd(P.VECTOR2I(int(round(q[0] * NM)), int(round(q[1] * NM))))
                    t.SetLayer(lid)
                    t.SetWidth(int(round(w * NM)))
                    t.SetNet(netinfo)
                    b.Add(t)
                    run.append(t)
            if done:
                break
        if not done:
            print("edge nudge %s %s: no candidate" % (net, lay), flush=True)
    shutil.rmtree(tmpdir, ignore_errors=True)
    P.SaveBoard(path, b)
    print("edge nudge: %d of %d violations fixed" % (fixed, len(viol)), flush=True)


if __name__ == "__main__":
    main(sys.argv[1])
