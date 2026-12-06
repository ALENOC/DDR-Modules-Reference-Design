"""Intra-byte DQ/DM length matching and outer-layer neck widening.

1. Widens any outer-layer DQ/DM 0.10 mm segment outside the BGA ball fields
   and contact stubs (e.g. DQ62) to W_DQ_OUT where clearance permits.
2. Adds DRC-checked 45-degree meanders on wide straight segments to tighten
   each byte lane's (8x DQ + DM_N) copper spread below TARGET_SPREAD_MM,
   keeping clear of DQS differential pairs.

usage: dq_match.py [BOARD_IN] [BOARD_OUT]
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
CH = 0.15
H_OUT = 0.15
GAP = 0.15
START = 0.15
AMP_MAX = 1.35
TARGET_SPREAD_MM = 1.50
DQS_KEEPOUT_MM = 0.25

_KEEP = []


def in_bga_or_stub(x, y):
    if y > 27.0:
        return True
    for ref in D.DRAMS:
        cx, cy = D.dram_center(ref)
        if abs(x - cx) <= 3.7 and abs(y - cy) <= 5.4:
            return True
    return False


def segment_clear(grid, dqs_mask, li, code, pts, width, orig_axis_p0=None, orig_axis_p1=None):
    """Check track points against R.Grid and DQS keepout mask."""
    own = grid.own[li]
    r = max(1, math.ceil((width / 2 + 0.01) / C.STEP))
    h, w = own.shape

    def on_orig_axis(x, y):
        if orig_axis_p0 is None:
            return False
        ax, ay = orig_axis_p0
        bx, by = orig_axis_p1
        vx, vy = bx - ax, by - ay
        ll = vx * vx + vy * vy
        if ll < 1e-12:
            return False
        u = ((x - ax) * vx + (y - ay) * vy) / ll
        if not (-0.02 <= u <= 1.02):
            return False
        perp = abs((x - ax) * (-vy) + (y - ay) * vx) / math.sqrt(ll)
        return perp < CH - 1e-5

    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        k = max(1, int(math.hypot(bx - ax, by - ay) / (C.STEP / 3)))
        for s in range(k + 1):
            x, y = ax + (bx - ax) * s / k, ay + (by - ay) * s / k
            if on_orig_axis(x, y):
                continue
            ci, cj = int(round(x / C.STEP)), int(round(y / C.STEP))
            j0, j1 = cj - r, cj + r + 1
            i0, i1 = ci - r, ci + r + 1
            if j0 < 0 or j1 > h or i0 < 0 or i1 > w:
                return False
            sub = own[j0:j1, i0:i1]
            if not ((sub == -1) | (sub == code)).all():
                return False
            if dqs_mask is not None and dqs_mask[li, j0:j1, i0:i1].any():
                return False
    return True


def build_dqs_keepout(board):
    mask = np.zeros((len(R.LAYERS), R.NY, R.NX), bool)
    X = np.arange(R.NX)[None, :] * C.STEP
    Y = np.arange(R.NY)[:, None] * C.STEP
    for t in board.GetTracks():
        if t.GetClass() != "PCB_TRACK" or not t.GetNetname().startswith("DQS"):
            continue
        if t.GetLayer() not in R.LAYERS:
            continue
        li = R.LAYERS.index(t.GetLayer())
        ax, ay = P.ToMM(t.GetStart().x) - OX, P.ToMM(t.GetStart().y) - OY
        bx, by = P.ToMM(t.GetEnd().x) - OX, P.ToMM(t.GetEnd().y) - OY
        rr = P.ToMM(t.GetWidth()) / 2 + DQS_KEEPOUT_MM
        i0 = max(0, R.mm2c(min(ax, bx) - rr))
        i1 = min(R.NX - 1, R.mm2c(max(ax, bx) + rr))
        j0 = max(0, R.mm2c(min(ay, by) - rr))
        j1 = min(R.NY - 1, R.mm2c(max(ay, by) + rr))
        if i1 < i0 or j1 < j0:
            continue
        vx, vy = bx - ax, by - ay
        ll = vx * vx + vy * vy
        xs, ys = X[:, i0:i1 + 1], Y[j0:j1 + 1, :]
        tt = np.clip(((xs - ax) * vx + (ys - ay) * vy) / ll, 0.0, 1.0) if ll > 1e-12 else 0.0
        d = np.hypot(xs - (ax + tt * vx), ys - (ay + tt * vy))
        mask[li, j0:j1 + 1, i0:i1 + 1] |= d <= rr
    return mask


def directional_bumps(n, amp, pattern, L, start_u):
    """Build local (w, u) polyline for n bumps inside [0, L]."""
    pts = [(0.0, 0.0)]
    v = start_u
    if v > 1e-4:
        pts.append((0.0, v))
    for k in range(n):
        if k:
            v += GAP
            pts.append((0.0, v))
        s = pattern[k]
        pts += [
            (s * CH, v + CH),
            (s * (amp - CH), v + CH),
            (s * amp, v + 2 * CH),
            (s * amp, v + 2 * CH + H_OUT),
            (s * (amp - CH), v + 3 * CH + H_OUT),
            (s * CH, v + 3 * CH + H_OUT),
            (0.0, v + 4 * CH + H_OUT),
        ]
        v += 4 * CH + H_OUT
    if v > L - START + 1e-6:
        return None
    if v < L - 1e-4:
        pts.append((0.0, L))
    return pts


def extra_of_local(pts, L):
    return C.plength(pts) - L


def to_board_pts(ax, ay, ux, uy, local_pts):
    nx, ny = -uy, ux
    return [(ax + u * ux + w * nx, ay + u * uy + w * ny) for w, u in local_pts]


def widen_necks(board, grid, dqs_mask):
    w_out = float(os.environ.get("W_DQ_OUT", "0.180"))
    if w_out <= R.TW + 1e-4:
        return
    widened = []
    for t in list(board.GetTracks()):
        if t.GetClass() != "PCB_TRACK":
            continue
        net = t.GetNetname()
        if not (net.startswith("DQ") or net.startswith("DM")) or net.startswith("DQS"):
            continue
        if t.GetLayer() not in (P.F_Cu, P.B_Cu) or P.ToMM(t.GetWidth()) >= w_out - 0.01:
            continue
        if P.ToMM(t.GetLength()) < 1.0:
            continue
        ax, ay = P.ToMM(t.GetStart().x) - OX, P.ToMM(t.GetStart().y) - OY
        bx, by = P.ToMM(t.GetEnd().x) - OX, P.ToMM(t.GetEnd().y) - OY
        if in_bga_or_stub(ax, ay) or in_bga_or_stub(bx, by):
            continue
        li = R.LAYERS.index(t.GetLayer())
        code = t.GetNetCode()
        if segment_clear(grid, dqs_mask, li, code, [(ax, ay), (bx, by)], w_out, (ax, ay), (bx, by)):
            t.SetWidth(P.FromMM(w_out))
            grid.add_item(t)
            widened.append(f"{net}({P.ToMM(t.GetLength()):.2f}mm)")
    if widened:
        print("widened outer DQ/DM segments:", ", ".join(widened))


def net_length(board, net):
    return sum(P.ToMM(t.GetLength()) for t in board.GetTracks()
               if t.GetNetname() == net and t.GetClass() == "PCB_TRACK")


def safe_u_bounds(ax, ay, bx, by, L):
    """Return [u_lo, u_hi] along segment (ax,ay)->(bx,by) outside BGA fields and stubs."""
    ux, uy = (bx - ax) / L, (by - ay) / L
    steps = max(2, int(math.ceil(L / 0.1)))
    best_a, best_b, cur_a = 0.0, 0.0, None
    for s in range(steps + 1):
        u = L * s / steps
        x, y = ax + u * ux, ay + u * uy
        if not in_bga_or_stub(x, y) and 19.7 <= y <= 27.0:
            if cur_a is None:
                cur_a = u
            if u - cur_a > best_b - best_a:
                best_a, best_b = cur_a, u
        else:
            cur_a = None
    return best_a, best_b


def candidate_segments(board, net):
    segs = []
    for t in board.GetTracks():
        if t.GetNetname() != net or t.GetClass() != "PCB_TRACK":
            continue
        if t.GetLayer() not in (P.F_Cu, P.B_Cu, P.In4_Cu):
            continue
        L = P.ToMM(t.GetLength())
        w = P.ToMM(t.GetWidth())
        if w < 0.16 or L < 1.1:
            continue
        ax, ay = P.ToMM(t.GetStart().x) - OX, P.ToMM(t.GetStart().y) - OY
        bx, by = P.ToMM(t.GetEnd().x) - OX, P.ToMM(t.GetEnd().y) - OY
        u_lo, u_hi = safe_u_bounds(ax, ay, bx, by, L)
        if u_hi - u_lo < 1.1:
            continue
        layer_pri = 0 if t.GetLayer() in (P.F_Cu, P.B_Cu) else 1
        segs.append((layer_pri, -(u_hi - u_lo), t, ax, ay, bx, by, L, w, u_lo, u_hi))
    segs.sort(key=lambda item: (item[0], item[1]))
    return [item[2:] for item in segs]


def meander_segment(board, grid, dqs_mask, net, code, seg_info, need):
    t, ax, ay, bx, by, L, width, u_lo, u_hi = seg_info
    li = R.LAYERS.index(t.GetLayer())
    ux, uy = (bx - ax) / L, (by - ay) / L
    bump_len = 4 * CH + H_OUT
    u_start_min = u_lo + START
    u_end_max = u_hi - START
    safe_span = u_hi - u_lo
    max_n = int((safe_span - 2 * START + GAP) / (bump_len + GAP))
    if max_n < 1:
        return 0.0
    a_min = 2 * CH + 0.08
    ni_obj = t.GetNet()
    layer = t.GetLayer()
    u_step = 0.20

    for n in range(1, max_n + 1):
        patterns = [(-1,) * n, (1,) * n]
        if n >= 2:
            patterns.append(tuple((-1 if k % 2 == 0 else 1) for k in range(n)))
            patterns.append(tuple((1 if k % 2 == 0 else -1) for k in range(n)))
        span_u = n * bump_len + (n - 1) * GAP
        if u_start_min + span_u > u_end_max + 1e-6:
            continue
        max_pts = directional_bumps(n, AMP_MAX, (1,) * n, L, u_start_min)
        if not max_pts:
            continue
        max_extra = extra_of_local(max_pts, L)
        min_pts = directional_bumps(n, a_min, (1,) * n, L, u_start_min)
        min_extra = extra_of_local(min_pts, L)
        if min_extra > need + 0.05:
            continue
        goal = min(need, max_extra)
        u_max_start = u_end_max - span_u
        if u_max_start < u_start_min - 1e-6:
            continue
        lo_a, hi_a = a_min, AMP_MAX
        while hi_a - lo_a > 1e-3:
            mid_a = 0.5 * (lo_a + hi_a)
            pts_m = directional_bumps(n, mid_a, (1,) * n, L, u_start_min)
            lo_a, hi_a = (mid_a, hi_a) if (pts_m and extra_of_local(pts_m, L) < goal) else (lo_a, mid_a)
        for pat in patterns:
            u0 = u_start_min
            while u0 <= u_max_start + 1e-6:
                local = directional_bumps(n, hi_a, pat, L, u0)
                if local:
                    bpts = to_board_pts(ax, ay, ux, uy, local)
                    if segment_clear(grid, dqs_mask, li, code, bpts, width, (ax, ay), (bx, by)):
                        added = extra_of_local(local, L)
                        board.Remove(t)
                        _KEEP.append(t)
                        for p0, p1 in zip(bpts, bpts[1:]):
                            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-6:
                                continue
                            u = C.add_track(board, net, layer, p0, p1, width)
                            u.SetNet(ni_obj)
                            grid.add_item(u)
                        return added
                u0 += u_step

    best = None
    for n in range(max_n, 0, -1):
        span_u = n * bump_len + (n - 1) * GAP
        u_max_start = u_end_max - span_u
        if u_max_start < u_start_min - 1e-6:
            continue
        patterns = [(-1,) * n, (1,) * n]
        if n >= 2:
            patterns.append(tuple((-1 if k % 2 == 0 else 1) for k in range(n)))
            patterns.append(tuple((1 if k % 2 == 0 else -1) for k in range(n)))
        for amp in (1.05, 0.90, 0.75, 0.60, 0.45, 0.35):
            if amp < a_min:
                continue
            local0 = directional_bumps(n, amp, (1,) * n, L, u_start_min)
            if not local0:
                continue
            ex = extra_of_local(local0, L)
            if ex > need + 0.1 or ex < 0.25:
                continue
            if best and ex <= best[0]:
                continue
            for pat in patterns:
                u0 = u_start_min
                found = False
                while u0 <= u_max_start + 1e-6:
                    local = directional_bumps(n, amp, pat, L, u0)
                    bpts = to_board_pts(ax, ay, ux, uy, local)
                    if segment_clear(grid, dqs_mask, li, code, bpts, width, (ax, ay), (bx, by)):
                        best = (ex, bpts)
                        found = True
                        break
                    u0 += u_step
                if found:
                    break
    if best:
        ex, bpts = best
        board.Remove(t)
        _KEEP.append(t)
        for p0, p1 in zip(bpts, bpts[1:]):
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-6:
                continue
            u = C.add_track(board, net, layer, p0, p1, width)
            u.SetNet(ni_obj)
            grid.add_item(u)
        return ex
    return 0.0


def match_bytes(board, grid, dqs_mask):
    for byte in range(8):
        nets = [f"DQ{8 * byte + i}" for i in range(8)] + [f"DM{byte}_N"]
        lens0 = {n: net_length(board, n) for n in nets}
        max0 = max(lens0.values())
        min0 = min(lens0.values())
        target = max0
        for _ in range(2):
            cur_lens = {n: net_length(board, n) for n in nets}
            for n in sorted(cur_lens, key=lambda k: cur_lens[k]):
                need = target - net_length(board, n) - 0.15
                if need <= 0.45:
                    continue
                code = board.FindNet(n).GetNetCode()
                for seg_info in candidate_segments(board, n):
                    need_now = target - net_length(board, n) - 0.15
                    if need_now <= 0.45:
                        break
                    meander_segment(board, grid, dqs_mask, n, code, seg_info, need_now)
        lens1 = {n: net_length(board, n) for n in nets}
        print(f"Byte {byte}: spread {max0 - min0:.2f} -> {max(lens1.values()) - min(lens1.values()):.2f} mm "
              f"({min(lens1.values()):.2f}..{max(lens1.values()):.2f} mm)")


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else G.PCB_PATH
    dst = sys.argv[2] if len(sys.argv) > 2 else src
    board = P.LoadBoard(src)
    grid = R.Grid(board)
    dqs_mask = build_dqs_keepout(board)
    widen_necks(board, grid, dqs_mask)
    match_bytes(board, grid, dqs_mask)
    P.SaveBoard(dst, board)
    print("board written to", dst)


if __name__ == "__main__":
    main()
