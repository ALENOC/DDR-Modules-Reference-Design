"""Replace the 90 degree corners of the tracks by a 45 degree piece.

The corners are cut by up to 0.3 mm. Where that breaks a clearance, the cut is made smaller, or the
corner stays. Corners on vias and pads and T junctions are not touched. KiCad DRC decides.
usage: chamfer.py <board.kicad_pcb>   (the .kicad_pro and .kicad_dru files have to be next to it)"""
import collections
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

import pcbnew as P

CUTS = (0.30, 0.15, 0.08, 0.0)          # mm


def corners(b):
    tracks = [t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK"]
    ends = collections.defaultdict(list)
    for i, t in enumerate(tracks):
        for e in (0, 1):
            p = t.GetEnd() if e else t.GetStart()
            ends[t.GetNetCode(), t.GetLayer(), p.x, p.y].append((i, e))
    vias = {(v.GetNetCode(), v.GetPosition().x, v.GetPosition().y) for v in b.GetTracks() if v.GetClass() == "PCB_VIA"}
    pads = collections.defaultdict(list)
    for f in b.GetFootprints():
        for p in f.Pads():
            pads[p.GetNetCode()].append(p)

    def angle(t):
        return math.degrees(math.atan2(t.GetEnd().y - t.GetStart().y, t.GetEnd().x - t.GetStart().x))
    out = []
    for (nc, lay, x, y), es in sorted(ends.items()):
        if len(es) != 2 or (nc, x, y) in vias:
            continue
        a, c = [tracks[i] for i, _e in es]
        if abs(abs(angle(a) - angle(c)) % 180 - 90) > 1 or a.GetWidth() != c.GetWidth():
            continue
        if any(p.IsOnLayer(lay) and p.HitTest(P.VECTOR2I(x, y)) for p in pads[nc]):
            continue
        out.append(((nc, lay, x, y), es))
    return tracks, out


def build(src, dst, level):
    b = P.LoadBoard(src)
    tracks, cs = corners(b)
    n = 0
    for key, es in cs:
        nc, lay, x, y = key
        k = min([CUTS[level.get(key, 0)] * 1e6] + [tracks[i].GetLength() / 2 for i, _e in es])
        if k < 30000:
            continue
        q = []
        for i, e in es:
            t = tracks[i]
            o = t.GetStart() if e else t.GetEnd()
            d = math.hypot(o.x - x, o.y - y)
            q.append(P.VECTOR2I(int(round(x + (o.x - x) * k / d)), int(round(y + (o.y - y) * k / d))))
        for (i, e), w in zip(es, q):
            (tracks[i].SetEnd if e else tracks[i].SetStart)(w)
        s = P.PCB_TRACK(b)
        s.SetStart(q[0])
        s.SetEnd(q[1])
        s.SetWidth(tracks[es[0][0]].GetWidth())
        s.SetLayer(lay)
        s.SetNetCode(nc)
        b.Add(s)
        n += 1
    P.ZONE_FILLER(b).Fill(b.Zones())
    P.SaveBoard(dst, b)
    return [k for k, _e in cs], n


def main(path):
    base = os.path.splitext(path)[0]
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, os.path.basename(path))
        level = {}
        for _ in range(8):
            keys, n = build(path, out, level)
            for ext in (".kicad_pro", ".kicad_dru"):
                shutil.copy(base + ext, tmp)
            rep = os.path.join(tmp, "drc.json")
            subprocess.run(["kicad-cli", "pcb", "drc", "--severity-error", "--format", "json", "-o", rep, out],
                           check=True, stdout=subprocess.DEVNULL)
            r = json.load(open(rep))
            pos = [(i["pos"]["x"] * 1e6, i["pos"]["y"] * 1e6) for v in r["violations"] for i in v["items"]]
            if not pos and not r["unconnected_items"]:
                shutil.copy(out, path)
                print("chamfer: %d of %d corners at 45 degrees" % (n, len(keys)))
                return
            near = [k for k in keys if level.get(k, 0) < len(CUTS) - 1 and
                    any(math.hypot(k[2] - x, k[3] - y) < 7e5 for x, y in pos)]
            if not near:
                break
            for k in near:
                level[k] = level.get(k, 0) + 1
    raise SystemExit("chamfer: violations that no corner explains, board left as it was")


if __name__ == "__main__":
    main(sys.argv[1])
