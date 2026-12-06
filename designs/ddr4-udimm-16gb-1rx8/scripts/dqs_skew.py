"""Skew between the two legs of each DQS pair.

On every DRAM the DQS_P ball sits above the DQS_N ball, while at the contacts
DQS_P lies right of DQS_N, so the two legs cross between the package and the
coupled run: route.py takes DQS_P over DQS_N on In4.Cu with one via more. That
leg is the slower one (a longer path, part of it on the slower stripline, and
the extra via), so the other leg is lengthened on B.Cu with one-sided bumps
close to the DRAM end of its coupled run, away from its partner.

Delay of a leg: length times the delay per mm of each layer (ca_bus.VEL) plus
VIA_PS for every via after the first. VIA_PS is set so that the KiSI 4-port
check of the routed pairs reads no skew between the legs.

The length model leaves a few ps per pair against the KiSI check (the bumps are
uncoupled microstrip, the via stubs differ). `--kisi` measures the compensated
pairs with KiSI and keeps a per-pair correction in dqs-tune.json, which the
build then reads, so the build itself does not need KiSI.

usage: dqs_skew.py [--kisi] [BOARD_IN] [BOARD_OUT]
"""

import math
import os
import sys

import numpy as np
import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import ca_bus as C  # noqa: E402
import design as D  # noqa: E402
import gen_pcb as G  # noqa: E402
import route as R  # noqa: E402

OX, OY = G.OX, G.OY
B = 4                    # B.Cu in ca_bus.LAYERS
VIA_PS = 5.6             # ps: one via more on a leg (KiSI, see the docstring)
CH = 0.15                # mm: 45 degree chamfer of a bump
H_OUT = 0.3              # mm: straight run at the outer side of a bump
GAP = 0.3                # mm: straight run on the axis between two bumps
START = 0.3              # mm: first bump this far below the top of the coupled run
A_MAX = 1.3              # mm: largest bump amplitude
TOL = 0.01               # mm: length left after the bisection


def leg(board, net):
    tracks = [t for t in board.GetTracks() if t.GetNetname() == net and t.GetClass() == "PCB_TRACK"]
    vias = [t for t in board.GetTracks() if t.GetNetname() == net and t.GetClass() == "PCB_VIA"]
    return tracks, vias


def delay(board, net):
    tracks, vias = leg(board, net)
    ps = sum(P.ToMM(t.GetLength()) * C.VEL[C.LAYERS.index(t.GetLayer())] for t in tracks)
    return ps + VIA_PS * max(0, len(vias) - 1)


def coupled_run(board, net):
    """The longest vertical wide track of the leg on B.Cu: (track, x, y_top, y_bot)."""
    tracks, _ = leg(board, net)
    best = None
    for t in tracks:
        if t.GetLayer() != P.B_Cu or t.GetWidth() <= P.FromMM(0.12):
            continue
        s, e = t.GetStart(), t.GetEnd()
        if s.x != e.x:
            continue
        if best is None or t.GetLength() > best.GetLength():
            best = t
    if best is None:
        return None
    s, e = best.GetStart(), best.GetEnd()
    x = P.ToMM(s.x) - OX
    ys = sorted((P.ToMM(s.y) - OY, P.ToMM(e.y) - OY))
    return best, x, ys[0], ys[1]


def bumps(n, a, side):
    """Local points (across, along) of n one-sided bumps going down from (0, 0)."""
    pts = [(0.0, 0.0)]
    v = 0.0
    for k in range(n):
        if k:
            v += GAP
            pts.append((0.0, v))
        pts += [(side * CH, v + CH), (side * (a - CH), v + CH), (side * a, v + 2 * CH),
                (side * a, v + 2 * CH + H_OUT), (side * (a - CH), v + 3 * CH + H_OUT),
                (side * CH, v + 3 * CH + H_OUT), (0.0, v + 4 * CH + H_OUT)]
        v += 4 * CH + H_OUT
    return pts


def extra(n, a):
    pts = bumps(n, a, 1)
    return C.plength(pts) - pts[-1][1]


def shapes(need):
    """(bumps, amplitude) that add need mm, fewest bumps first."""
    a_min = 2 * CH + 0.1
    for n in range(1, 6):
        if extra(n, A_MAX) < need or extra(n, a_min) > need:
            continue
        lo, hi = a_min, A_MAX
        while hi - lo > 1e-4:
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if extra(n, mid) < need else (lo, mid)
        yield n, hi


def clear(own, code, pts, width, x_axis):
    """Every cell within the extra half width of the track centre is free.
    Points closer to the axis than one chamfer are the run itself, already
    clear of its partner at the pair pitch, and are not checked."""
    r = max(0, math.ceil((width - C.TW) / 2 / C.STEP))
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        k = max(1, int(math.hypot(bx - ax, by - ay) / (C.STEP / 3)))
        for s in range(k + 1):
            x, y = ax + (bx - ax) * s / k, ay + (by - ay) * s / k
            if abs(x - x_axis) < CH - 1e-6:
                continue
            ci, cj = int(round(x / C.STEP)), int(round(y / C.STEP))
            for dj in range(-r, r + 1):
                for di in range(-r, r + 1):
                    j, i = cj + dj, ci + di
                    if not (0 <= j < own.shape[0] and 0 <= i < own.shape[1]):
                        return False
                    o = own[j, i]
                    if o != -1 and o != code:
                        return False
    return True


def compensate(board, trim):
    """Bumps on the faster leg of each pair; trim {byte: ps} is added to the
    modelled skew. Returns the legs that found no room."""
    grid = R.Grid(board)
    failed = []
    for k in range(8):
        pn, nn = f"DQS{k}_P", f"DQS{k}_N"
        skew = delay(board, pn) - delay(board, nn) + trim.get(str(k), 0.0)
        short, other = (nn, pn) if skew > 0 else (pn, nn)
        run = coupled_run(board, short)
        mate = coupled_run(board, other)
        need = abs(skew) / C.VEL[B]
        if D.WIDE and need < extra(1, 2 * CH + 0.1):
            continue
        if run is None or mate is None:
            failed.append(short)
            continue
        t, x, y_top, y_bot = run
        side = -1 if x < mate[1] else 1
        width = P.ToMM(t.GetWidth())
        code = board.FindNet(short).GetNetCode()
        done, n = None, 0
        for n, a in shapes(need):
            local = bumps(n, a, side)
            y0 = y_top + START
            while y0 + local[-1][1] <= y_bot - START:
                pts = [(x + u, y0 + v) for u, v in local]
                if clear(grid.own[B], code, pts, width, x):
                    done = pts
                    break
                y0 += C.STEP
            if done:
                break
        if done is None:
            failed.append(short)
            print(f"{short}: no room for {need:.2f} mm")
            continue
        net = t.GetNet()
        board.Remove(t)
        C._KEEP.append(t)
        for a, b in zip([(x, y_top)] + done, done + [(x, y_bot)]):
            if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-6:
                continue
            u = C.add_track(board, short, P.B_Cu, a, b, width)
            u.SetNet(net)
            grid.add_item(u)
        print(f"DQS{k}: {short} +{need:.3f} mm ({n} bump(s))")
    return failed


def kisi_skews(path):
    """Skew P minus N (ps) of every pair from the KiSI 4-port check of a copy
    of the board, with the project's KiSI configuration."""
    import json
    import shutil
    import subprocess
    import tempfile
    from concurrent.futures import ThreadPoolExecutor
    kisi = os.environ.get("KISI", os.path.expanduser("~/.local/opt/kisi-release/kisi.mjs"))
    hw = os.path.join(os.path.dirname(D.HERE), "hardware")
    tmp = tempfile.mkdtemp(prefix="dqs-kisi-")
    shutil.copy(path, os.path.join(tmp, "board.kicad_pcb"))
    shutil.copy(os.path.join(hw, f"{D.PROJECT}.kicad_pro"), os.path.join(tmp, "board.kicad_pro"))
    cfg = json.load(open(os.path.join(hw, f"{D.PROJECT}.kisi.json")))
    cfg["board"] = "board.kicad_pcb"
    json.dump(cfg, open(os.path.join(tmp, "board.kisi.json"), "w"))

    def one(k):
        p = subprocess.run(["node", kisi, "net", os.path.join(tmp, "board.kicad_pcb"), f"DQS{k}_P"],
                           capture_output=True, text=True, timeout=1800)
        mm = json.loads(p.stdout)["mixed_mode"]
        return mm["delay_ps"]["p"] - mm["delay_ps"]["n"]
    with ThreadPoolExecutor(8) as ex:
        out = dict(zip(range(8), ex.map(one, range(8))))
    shutil.rmtree(tmp)
    return out


def main():
    import json
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    src = args[0] if args else G.PCB_PATH
    dst = args[1] if len(args) > 1 else src
    tune_path = os.path.join(D.HERE, "dqs-tune.json")
    trim = json.load(open(tune_path)) if os.path.exists(tune_path) else {}
    if "--kisi" in sys.argv:
        # measure the compensated board with KiSI and fold what the length
        # model misses into the trim, until every pair reads below 0.3 ps
        tmp = dst + ".dqs.kicad_pcb"
        for it in range(4):
            board = P.LoadBoard(src)
            C._FP.clear()
            C.footprint(board, "J1")
            failed = compensate(board, trim)
            P.SaveBoard(tmp, board)
            res = kisi_skews(tmp)
            print(f"KiSI pass {it}: " + " ".join(f"DQS{k} {v:+.2f}" for k, v in res.items()))
            for k, v in res.items():
                pn, nn = f"DQS{k}_P", f"DQS{k}_N"
                # A failed pair still has its original copper, so KiSI just
                # measured the raw skew. Replace the model offset for that pair.
                offset = (delay(board, nn) - delay(board, pn)
                          if pn in failed or nn in failed else trim.get(str(k), 0.0))
                trim[str(k)] = round(offset + v, 2)
            if max(abs(v) for v in res.values()) < 0.3:
                break
        for f in (tmp,) + tuple(os.path.splitext(tmp)[0] + e for e in (".kicad_pro", ".kicad_prl")):
            if os.path.exists(f):
                os.remove(f)
        with open(tune_path, "w") as f:
            json.dump(trim, f, indent=1, sort_keys=True)
    board = P.LoadBoard(src)
    C._FP.clear()
    C.footprint(board, "J1")
    failed = compensate(board, trim)
    with open(os.path.join(D.HERE, "..", "docs", "routing-log.txt"), "a") as f:
        f.write(f"DQS leg skew compensation (dqs_skew.py): failed {' '.join(failed) or 'none'}\n")
    P.SaveBoard(dst, board)


if __name__ == "__main__":
    main()
