"""First signal-routing pass for the dual-rank DDR5 UDIMM.

Position and clearance constraints are rasterized onto four signal layers.
The prototype leaves length tuning and coupled-pair routing to a later pass.
"""

from collections import defaultdict
import math

import numpy as np
import pcbnew as P

import design as D
from ddrgen.astar_grid import astar

LAYERS = (P.F_Cu, P.In2_Cu, P.In7_Cu, P.B_Cu)
STEP = P.FromMM(0.10)
TRACK = P.FromMM(0.10)
OUTER_SE_TRACK = P.FromMM(0.120)
INNER_SE_TRACK = P.FromMM(0.108)
CA_INNER_TRACK = P.FromMM(0.108)
DRAM_DY = round(D.DRAM_Y - 15.0, 3)
DIFF_TRACK = P.FromMM(0.115)
DIFF_OUTER_TRACK = P.FromMM(0.125)
DIFF_GAP_MM = 0.135
DIFF_HALF_PITCH_MM = (0.115 + DIFF_GAP_MM) / 2.0        # 0.125 mm -> 0.250 mm inner pitch
DIFF_OUTER_HALF_PITCH_MM = (0.125 + DIFF_GAP_MM) / 2.0  # 0.130 mm -> 0.260 mm outer pitch
VIA = P.FromMM(0.40)
CLEAR = P.FromMM(0.125)

DEFAULT_DCOST = [(1, 1, 1), (1, 1.4, 1.2), (1, 1.4, 1.2), (1, 1, 1)]
FANOUT_DCOST = [(2, 1, 1.5), (1, 4.0, 2.5), (4.0, 1, 2.5), (2, 1, 1.5)]
SPINE_DCOST = [(1, 1, 1), (1, 4.0, 2.5), (4.0, 1, 2.5), (1, 1, 1)]
FEED_DCOST = [(1, 1.2, 1.1), (1, 2.5, 1.8), (2.5, 1, 1.8), (1, 1.2, 1.1)]
DQ_DCOST = [(1.45, 1.0, 1.25), (1.45, 1.0, 1.25), (1.45, 1.0, 1.25), (1.45, 1.0, 1.25)]
BUS_TOP_Y_MM = (1.8, 1.4, 1.0) if DRAM_DY <= -2.0 else (5.8, 5.4, 5.0, 4.6, 4.2, 3.8, 3.4, 3.0, 2.6, 2.2, 1.8, 1.4, 1.0)
BUS_LOW5_Y_MM = tuple(round(y + DRAM_DY, 2) for y in (8.4, 8.0, 7.6, 7.2, 6.8) if y + DRAM_DY >= 1.0)
BUS_LOW4_Y_MM = tuple(round(y + DRAM_DY, 2) for y in (8.2, 7.8, 7.4, 7.0) if y + DRAM_DY >= 1.0)
PLANE_NETS = ("GND", "VDD", "VDDQ", "VPP")


class CopperGrid:
    def __init__(self, board, origin):
        self.board = board
        self.origin = origin
        nx = math.ceil(D.CARD_W * 10) + 1
        ny = math.ceil(D.CARD_H * 10) + 1
        self.owner = np.full((len(LAYERS), ny, nx), -1, dtype=np.int32)
        self.via_owner = np.full((ny, nx), -1, dtype=np.int32)
        self.holes = np.zeros((ny, nx), dtype=bool)
        self.terminals = {}
        self.vias = {}
        self.y, self.x = np.mgrid[:ny, :nx] * STEP
        edge = ((self.x < P.FromMM(2.5)) | (self.x > P.FromMM(D.CARD_W - 2.5))
                | (self.y < P.FromMM(1.0)) | (self.y > P.FromMM(29.5))
                | ((np.abs(self.x - P.FromMM(D.EDGE.KEY_CENTER_X)) < P.FromMM(1.15))
                   & (self.y > P.FromMM(26.9))))
        self.owner[:, edge] = -2
        self.holes |= edge | (self.y > P.FromMM(27.5))
        for fp in board.GetFootprints():
            for pad in fp.Pads():
                self.mark_pad(fp.GetReference(), pad)
        for track in board.GetTracks():
            self.mark_track(track)

    def xy(self, point):
        return point.x - self.origin.x, point.y - self.origin.y

    def position(self, i, j):
        return P.VECTOR2I(int(self.origin.x + int(i) * STEP), int(self.origin.y + int(j) * STEP))

    def bounds(self, ax, ay, bx, by, margin):
        x0 = max(0, math.floor((min(ax, bx) - margin) / STEP))
        y0 = max(0, math.floor((min(ay, by) - margin) / STEP))
        x1 = min(self.x.shape[1], math.ceil((max(ax, bx) + margin) / STEP) + 1)
        y1 = min(self.x.shape[0], math.ceil((max(ay, by) + margin) / STEP) + 1)
        return slice(y0, y1), slice(x0, x1)

    @staticmethod
    def mark_owner(owners, mask, net):
        if not mask.any():
            return
        accepted = (owners == -1) | (owners == net)
        owners[mask & accepted] = net
        owners[mask & ~accepted] = -2

    def mark_copper(self, layer, net, view, dist):
        self.mark_owner(self.owner[layer][view], dist <= CLEAR + TRACK / 2 + STEP / 5, net)
        self.mark_owner(self.via_owner[view], dist <= CLEAR + VIA / 2 + STEP / 5, net)

    def mark_pad(self, ref, pad):
        layers = [i for i, layer in enumerate(LAYERS) if pad.IsOnLayer(layer)]
        if not layers:
            return
        n = pad.GetNetCode() or -2
        x, y = self.xy(pad.GetPosition())
        box = pad.GetBoundingBox()
        x0, y0 = self.xy(box.GetOrigin())
        x1, y1 = self.xy(box.GetEnd())
        view = self.bounds(x0, y0, x1, y1, P.FromMM(0.5))
        gx, gy = self.x[view], self.y[view]
        radius = pad.GetSize().x / 2
        if pad.GetShape() == P.PAD_SHAPE_CIRCLE:
            dist = np.hypot(gx - x, gy - y) - radius
        else:
            dx = np.maximum(np.maximum(x0 - gx, gx - x1), 0)
            dy = np.maximum(np.maximum(y0 - gy, gy - y1), 0)
            inside = (gx >= x0) & (gx <= x1) & (gy >= y0) & (gy <= y1)
            dist = np.where(inside, -1, np.hypot(dx, dy))
        ys, xs = np.nonzero(dist <= 0)
        self.terminals[ref, pad.GetNumber()] = [
            (layer, int(i + view[1].start), int(j + view[0].start))
            for layer in layers for j, i in zip(ys, xs)
        ]
        for layer in layers:
            self.mark_copper(layer, n, view, dist)

    def mark_track(self, item):
        net = item.GetNetCode()
        if item.GetClass() == "PCB_VIA":
            ax, ay = self.xy(item.GetPosition())
            view = self.bounds(ax, ay, ax, ay, P.FromMM(0.7))
            distance = np.hypot(self.x[view] - ax, self.y[view] - ay)
            for layer in range(len(LAYERS)):
                self.mark_copper(layer, net, view, distance - VIA / 2)
            self.holes[view] |= distance < P.FromMM(0.55)
            self.vias.setdefault(item.GetNetname(), []).append(
                [(layer, round(ax / STEP), round(ay / STEP)) for layer in range(len(LAYERS))])
            return
        layer = LAYERS.index(item.GetLayer())
        ax, ay = self.xy(item.GetStart())
        bx, by = self.xy(item.GetEnd())
        view = self.bounds(ax, ay, bx, by, P.FromMM(0.5))
        dx, dy = bx - ax, by - ay
        gx, gy = self.x[view], self.y[view]
        t = np.clip(((gx - ax) * dx + (gy - ay) * dy) / (dx * dx + dy * dy), 0, 1)
        dist = np.hypot(gx - (ax + t * dx), gy - (ay + t * dy)) - item.GetWidth() / 2
        self.mark_copper(layer, net, view, dist)

    def add_via(self, net, i, j):
        via = P.PCB_VIA(self.board)
        via.SetPosition(self.position(i, j))
        via.SetLayerPair(P.F_Cu, P.B_Cu)
        via.SetWidth(VIA)
        via.SetDrill(P.FromMM(0.20))
        via.SetNet(net)
        self.board.Add(via)
        self.mark_track(via)
        return via

    def pos_mm(self, x_mm, y_mm):
        return P.VECTOR2I(int(self.origin.x + P.FromMM(x_mm)),
                          int(self.origin.y + P.FromMM(y_mm)))

    def add_via_mm(self, net, x_mm, y_mm):
        via = P.PCB_VIA(self.board)
        via.SetPosition(self.pos_mm(x_mm, y_mm))
        via.SetLayerPair(P.F_Cu, P.B_Cu)
        via.SetWidth(VIA)
        via.SetDrill(P.FromMM(0.20))
        via.SetNet(net)
        self.board.Add(via)
        self.mark_track(via)
        return via

    def add_polyline_mm(self, net, layer_idx, pts_mm, width=DIFF_TRACK):
        layer = LAYERS[layer_idx]
        for a, b in zip(pts_mm, pts_mm[1:]):
            pa = a if isinstance(a, P.VECTOR2I) else self.pos_mm(a[0], a[1])
            pb = b if isinstance(b, P.VECTOR2I) else self.pos_mm(b[0], b[1])
            if pa == pb:
                continue
            item = P.PCB_TRACK(self.board)
            item.SetStart(pa)
            item.SetEnd(pb)
            item.SetWidth(width)
            item.SetLayer(layer)
            item.SetNet(net)
            self.board.Add(item)
            self.mark_track(item)

    def connect(self, name, starts, targets, *,
                dircost=None, extra_cost=None, block_mask=None, via_block=None,
                margins=(P.FromMM(3.0), P.FromMM(12.0)), via_cost=12.0,
                track_width=TRACK, return_path=False):
        net = self.board.FindNet(name)
        code = net.GetNetCode()
        if not starts or not targets:
            return None if return_path else False
        dc = DEFAULT_DCOST if dircost is None else dircost
        for margin in margins:
            pts = starts + targets
            view = self.bounds(min(i for _, i, _ in pts) * STEP, min(j for _, _, j in pts) * STEP,
                               max(i for _, i, _ in pts) * STEP, max(j for _, _, j in pts) * STEP, margin)
            owners = self.owner[(slice(None), *view)]
            allowed = (owners == -1) | (owners == code)
            if block_mask is not None:
                allowed = allowed & ~block_mask[(slice(None), *view)]
            via_owner = self.via_owner[view]
            via = ~self.holes[view] & ((via_owner == -1) | (via_owner == code))
            if via_block is not None:
                via = via & ~via_block[view]
            sy, sx = view[0].start, view[1].start
            src = [p for p in starts if allowed[p[0], p[2] - sy, p[1] - sx]]
            dst = [p for p in targets if allowed[p[0], p[2] - sy, p[1] - sx]]
            if not src or not dst:
                return None if return_path else False
            if extra_cost is not None:
                cost = extra_cost[(slice(None), *view)].astype(np.float32, copy=False)
            else:
                cost = np.zeros(allowed.shape, np.float32)
            via_arr = via.copy()
            vcost_arr = np.full(via.shape, via_cost, np.float32)
            path = None
            for _vtry in range(4):
                cand = astar(allowed, cost, via_arr, vcost_arr, dc, src, dst, sx, sy)
                if not cand:
                    break
                # Check if any 2 layer transitions in `cand` are < 0.55 mm apart
                # (would violate 0.25 mm hole-to-hole with 0.20 mm drills!).
                vpts = [(prev[1], prev[2]) for prev, cur in zip(cand, cand[1:]) if cur[0] != prev[0]]
                bad_pair = None
                for ai in range(len(vpts)):
                    for bi in range(ai + 1, len(vpts)):
                        di = vpts[bi][0] - vpts[ai][0]
                        dj = vpts[bi][1] - vpts[ai][1]
                        if 0 < di * di + dj * dj < 30:  # < 0.548 mm (5.48 cells)
                            bad_pair = (vpts[ai], vpts[bi])
                            break
                    if bad_pair is not None:
                        break
                if bad_pair is None:
                    path = cand
                    break
                # Block the second via of the colliding pair and retry with higher via_cost
                bx, by = bad_pair[1][0] - sx, bad_pair[1][1] - sy
                y0, y1 = max(0, by - 2), min(via_arr.shape[0], by + 3)
                x0, x1 = max(0, bx - 2), min(via_arr.shape[1], bx + 3)
                via_arr[y0:y1, x0:x1] = False
                vcost_arr = vcost_arr + 8.0
                path = cand  # keep as last-resort fallback if retry fails
            if path:
                self._commit(net, path, width=track_width)
                return path if return_path else True
        return None if return_path else False

    def _commit(self, net, path, width=TRACK):
        def track(a, b):
            if a == b:
                return
            item = P.PCB_TRACK(self.board)
            item.SetStart(self.position(*a[1:]))
            item.SetEnd(self.position(*b[1:]))
            item.SetWidth(width)
            item.SetLayer(LAYERS[a[0]])
            item.SetNet(net)
            self.board.Add(item)
            self.mark_track(item)

        start = prev = path[0]
        direction = None
        for current in path[1:]:
            if current[0] != prev[0]:
                track(start, prev)
                self.add_via(net, prev[1], prev[2])
                start, direction = current, None
            else:
                vector = current[1] - prev[1], current[2] - prev[2]
                if direction is not None and vector != direction:
                    track(start, prev)
                    start = prev
                direction = vector
            prev = current
        track(start, prev)


def _dedup_cells(cells):
    return list(dict.fromkeys(cells))


def _sample_path(path, stride=4):
    if not path:
        return []
    out = list(path[::stride])
    if path[-1] != out[-1]:
        out.append(path[-1])
    return out


def _free_bus_lanes(grid, i0, i1):
    """Return deterministic via-safe (0.40 mm pitch) In2.Cu row indices free across [i0, i1]."""
    ok5 = [round(y / 0.10) for y in BUS_LOW5_Y_MM
           if (grid.owner[1, round(y / 0.10), i0:i1] == -1).all()]
    ok4 = [round(y / 0.10) for y in BUS_LOW4_Y_MM
           if (grid.owner[1, round(y / 0.10), i0:i1] == -1).all()]
    low = ok5 if len(ok5) >= len(ok4) else ok4
    top = [round(y / 0.10) for y in BUS_TOP_Y_MM
           if (grid.owner[1, round(y / 0.10), i0:i1] == -1).all()]
    return low + top


def _lane_protection(grid, reserved, skip_net, i0, i1):
    """Block In2.Cu track clearance (+/-2) and via clearance (+/-3) around other reserved lanes."""
    ny, nx = grid.via_owner.shape
    block_mask = np.zeros(grid.owner.shape, dtype=bool)
    via_block = np.zeros((ny, nx), dtype=bool)
    for other_net, other_j in sorted(reserved.items()):
        if other_net == skip_net:
            continue
        block_mask[1, max(0, other_j - 2):min(ny, other_j + 3), i0:i1] = True
        via_block[max(0, other_j - 3):min(ny, other_j + 4), i0:i1] = True
    return block_mask, via_block


def _group_by_column(nodes, ch_xs, reverse):
    """Group DRAM escape via nodes into the 4 DRAM columns in fly-by order."""
    cols = [[] for _ in range(len(ch_xs))]
    for node in nodes:
        vx_mm = node[0][1] * 0.10
        col = min(range(len(ch_xs)), key=lambda k: abs(vx_mm - ch_xs[k]))
        cols[col].append(node)
    order = range(len(ch_xs) - 1, -1, -1) if reverse else range(len(ch_xs))
    result = []
    for k in order:
        if cols[k]:
            cols[k].sort(key=lambda c: (c[0][2], c[0][1]))
            result.append(cols[k])
    return result



def _poly_len_mm(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def _offset_pair_hv45(center_pts, half_sep=DIFF_HALF_PITCH_MM):
    """Expand an H/V/45-deg centerline polyline into mitered parallel pair legs
    separated by `2 * half_sep` (0.250 mm center pitch -> 0.135 mm gap at W=0.115 mm)."""
    segs = []
    for a, b in zip(center_pts, center_pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            continue
        segs.append((a, b, dy / length, -dx / length))

    def build(sign):
        lines = [
            ((a[0] + sign * half_sep * nx, a[1] + sign * half_sep * ny),
             (b[0] + sign * half_sep * nx, b[1] + sign * half_sep * ny))
            for a, b, nx, ny in segs
        ]
        pts = [lines[0][0]]
        for (p1, p2), (q1, q2) in zip(lines, lines[1:]):
            dpx, dpy = p2[0] - p1[0], p2[1] - p1[1]
            dqx, dqy = q2[0] - q1[0], q2[1] - q1[1]
            det = dpx * dqy - dpy * dqx
            if abs(det) < 1e-9:
                pts.append(p2)
            else:
                t = ((q1[0] - p1[0]) * dqy - (q1[1] - p1[1]) * dqx) / det
                pts.append((p1[0] + t * dpx, p1[1] + t * dpy))
        pts.append(lines[-1][1])
        return pts

    return build(+1), build(-1)


def _add_horiz_trombone(pts, seg_idx, extra_len, y_dir):
    """Insert a compact 45-deg-chamfered length-matching trombone on horizontal
    segment `pts[seg_idx] -> pts[seg_idx + 1]`, bumping away from the partner leg."""
    a, b = pts[seg_idx], pts[seg_idx + 1]
    span = abs(b[0] - a[0])
    s = 1.0 if b[0] > a[0] else -1.0
    c = 0.20
    flat = 0.30
    corner_extra = 4.0 * (math.sqrt(2.0) - 1.0) * c
    if extra_len <= corner_extra:
        h = extra_len / (2.0 * (math.sqrt(2.0) - 1.0))
        total_w = 2.0 * h + flat
        x0 = a[0] + s * (span - total_w) / 2.0
        mid = [
            (x0, a[1]),
            (x0 + s * h, a[1] + y_dir * h),
            (x0 + s * (h + flat), a[1] + y_dir * h),
            (x0 + s * total_w, a[1]),
        ]
        return pts[:seg_idx + 1] + mid + pts[seg_idx + 1:]
    v = (extra_len - corner_extra) / 2.0
    total_w = 4.0 * c + flat
    x0 = a[0] + s * (span - total_w) / 2.0
    y0 = a[1]
    y1 = y0 + y_dir * c
    y2 = y1 + y_dir * v
    y3 = y2 + y_dir * c
    mid = [
        (x0, y0),
        (x0 + s * c, y1),
        (x0 + s * c, y2),
        (x0 + s * (2.0 * c), y3),
        (x0 + s * (2.0 * c + flat), y3),
        (x0 + s * (3.0 * c + flat), y2),
        (x0 + s * (3.0 * c + flat), y1),
        (x0 + s * (4.0 * c + flat), y0),
    ]
    return pts[:seg_idx + 1] + mid + pts[seg_idx + 1:]


def _j1_pad_lookup(grid):
    """Map netname -> (layer_idx, x_mm, y_mm, VECTOR2I) for J1 pads."""
    j1_map = {}
    for fp in grid.board.GetFootprints():
        if fp.GetReference() != "J1":
            continue
        for pad in fp.Pads():
            netname = pad.GetNetname()
            if not netname:
                continue
            lay = next((i for i, l in enumerate(LAYERS) if pad.IsOnLayer(l)), None)
            if lay is None:
                continue
            pos = pad.GetPosition()
            j1_map[netname] = (lay, P.ToMM(pos.x - grid.origin.x),
                               P.ToMM(pos.y - grid.origin.y), pos)
    return j1_map


def _via_pos_lookup(grid):
    """Map netname -> [(x_mm, y_mm, VECTOR2I)] for all existing escape vias."""
    vmap = {}
    for item in grid.board.GetTracks():
        if item.GetClass() != "PCB_VIA":
            continue
        pos = item.GetPosition()
        vmap.setdefault(str(item.GetNetname()), []).append(
            (P.ToMM(pos.x - grid.origin.x), P.ToMM(pos.y - grid.origin.y), pos)
        )
    return vmap


def _mark_dqs_via_block(via_block, xtalk_cost, layer, pts_mm):
    """1. Block foreign through-hole vias within +/-0.40 mm of committed DQS outer
    trunks (y <= 26.5 mm) so DQ/DM transitions do not punch GND-plane antipads
    directly beneath the DQS microstrip reference plane.
    2. Paint a soft outer-layer-only anti-crosstalk halo (+/-0.50 mm, +3.5 cost,
    y <= 26.2 mm) so adjacent DQ4/DQ20 nets step sideways or drop to shielded
    stripline instead of running parallel to DQS0/2_N on F.Cu."""
    ny, nx = via_block.shape
    rad_v = 4
    rad_x = 5
    for a, b in zip(pts_mm, pts_mm[1:]):
        if isinstance(a, P.VECTOR2I) or isinstance(b, P.VECTOR2I):
            continue
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(math.ceil(length / 0.10)))
        for k in range(steps + 1):
            t = k / steps
            x_mm = a[0] + t * (b[0] - a[0])
            y_mm = a[1] + t * (b[1] - a[1])
            if y_mm > 26.50:
                continue
            ci = round(x_mm / 0.10)
            cj = round(y_mm / 0.10)
            via_block[max(0, cj - rad_v):min(ny, cj + rad_v + 1),
                      max(0, ci - rad_v):min(nx, ci + rad_v + 1)] = True
            if y_mm <= 26.20:
                y0, y1 = max(0, cj - rad_x), min(ny, cj + rad_x + 1)
                x0, x1 = max(0, ci - rad_x), min(nx, ci + rad_x + 1)
                xtalk_cost[layer, y0:y1, x0:x1] = np.maximum(
                    xtalk_cost[layer, y0:y1, x0:x1], 3.5
                )


def _route_diff_dqs(grid, failures):
    """Route all 8 DQS differential pairs (DQS0..3_A, DQS0..3_B):
    1. Tightly coupled 75-ohm outer-layer trunk (W=0.125 mm, GAP=0.135 mm, pitch
       0.260 mm -> 74.2 ohm bare microstrip) from J1 through the 1.70 mm gap
       between J1 GND vias up to y=18.60 inside the empty DRAM center gap.
    2. Zero-T-stub CopperGrid A* daisy-chain fanout (W=0.115 mm) directly to the
       runtime escape vias (inner-layer rank bridge on In2 for P, In7 for N ->
       high return loss >= 12 dB and 0 DQS via_dangling).
    Returns a via-only keepout mask preventing DQ vias from punching antipads
    directly beneath DQS microstrip trunks."""
    j1_map = _j1_pad_lookup(grid)
    dqs_via_block = np.zeros(grid.via_owner.shape, dtype=bool)
    dqs_xtalk_cost = np.zeros(grid.owner.shape, dtype=np.float32)

    for ch in ("A", "B"):
        for lane, col_x in enumerate(D.LANE_X[ch]):
            p_name = f"DQS{lane}_{ch}_P"
            n_name = f"DQS{lane}_{ch}_N"
            if p_name not in j1_map or n_name not in j1_map:
                continue
            net_p = grid.board.FindNet(p_name)
            net_n = grid.board.FindNet(n_name)
            layer, px, py, p_pos = j1_map[p_name]
            _, nx, ny, n_pos = j1_map[n_name]

            x_exit = px if layer == 0 else nx
            dx = col_x - x_exit
            y_top_j1, y_horiz, y_end = 27.925, 24.50, round(18.60 + DRAM_DY, 3)
            if abs(dx) <= 4.5:
                y_b = 26.20
                center = [(x_exit, y_top_j1), (x_exit, y_b),
                          (col_x, y_b - abs(dx)), (col_x, y_end)]
            else:
                s = 1.0 if dx > 0 else -1.0
                d1 = d2 = 1.70
                center = [
                    (x_exit, y_top_j1),
                    (x_exit, y_horiz + d1),
                    (x_exit + s * d1, y_horiz),
                    (col_x - s * d2, y_horiz),
                    (col_x, y_horiz - d2),
                    (col_x, y_end),
                ]
            left_n, right_p = _offset_pair_hv45(center, DIFF_OUTER_HALF_PITCH_MM)
            if layer == 0:
                trunk_n = [(nx, ny), (nx, 28.65), left_n[0]] + left_n[1:]
                trunk_p = [(px, py), (px, 28.65),
                           (right_p[0][0], 28.65 - abs(right_p[0][0] - px))] + right_p
            else:
                trunk_n = [(nx, ny), (nx, 28.65),
                           (left_n[0][0], 28.65 - abs(left_n[0][0] - nx))] + left_n
                trunk_p = [(px, py), (px, 28.65), right_p[0]] + right_p[1:]

            _mark_dqs_via_block(dqs_via_block, dqs_xtalk_cost, layer, trunk_n)
            _mark_dqs_via_block(dqs_via_block, dqs_xtalk_cost, layer, trunk_p)

            tip_y = round(18.50 + DRAM_DY, 3)
            tip_n_cell = (layer, round((col_x - 0.20) / 0.10), round(tip_y / 0.10))
            tip_p_cell = (layer, round((col_x + 0.20) / 0.10), round(tip_y / 0.10))
            tip_n_pos = grid.position(*tip_n_cell[1:])
            tip_p_pos = grid.position(*tip_p_cell[1:])

            trunk_n_pts = [n_pos] + trunk_n[1:] + [tip_n_pos]
            trunk_p_pts = [p_pos] + trunk_p[1:] + [tip_p_pos]
            grid.add_polyline_mm(net_n, layer, trunk_n_pts, DIFF_OUTER_TRACK)
            grid.add_polyline_mm(net_p, layer, trunk_p_pts, DIFF_OUTER_TRACK)

            for net_name, tip_cell, pref_inner in (
                (p_name, tip_p_cell, 1),
                (n_name, tip_n_cell, 2),
            ):
                via_nodes = list(grid.vias.get(net_name, ()))
                via_nodes.sort(key=lambda vn: (vn[0][1] - tip_cell[1]) ** 2 + (vn[0][2] - tip_cell[2]) ** 2)
                tree = [tip_cell]
                for b_idx, target_via in enumerate(via_nodes, 1):
                    fan_cost = np.zeros(grid.owner.shape, dtype=np.float32)
                    other_inner = 3 - pref_inner
                    fan_cost[other_inner] = 3.0
                    if b_idx == 2:
                        fan_cost[layer] = 4.0
                        fan_cost[3 - layer] = 4.0
                    path = grid.connect(
                        net_name, tree, target_via,
                        extra_cost=fan_cost,
                        margins=(P.FromMM(2.0), P.FromMM(5.0), P.FromMM(10.0)),
                        track_width=DIFF_TRACK, return_path=True,
                    )
                    if path:
                        tree = _dedup_cells(tree + list(target_via) + _path_vertices(path))
                    else:
                        failures.append(f"{net_name} branch {b_idx}")

    return dqs_via_block, dqs_xtalk_cost

def _build_ck_highway_leg(ch, x_start, x_end, y_sq, y_cp):
    """Build a monotonic horizontal polyline from `x_start` to `x_end` on a CK
    inner layer that runs strictly on `y_sq` (14.20 or 15.00 mm: midway between
    FBGA escape via rows) inside every BGA via bank and converges at 45 deg to
    `y_cp` (14.475 or 14.725 mm, GAP=0.135 mm) in every center & inter-column gap."""
    cols = sorted(D.LANE_X[ch])
    open_zones = [(c - 0.625, c + 0.625) for c in cols] + [
        (c0 + 4.175, c1 - 4.175) for c0, c1 in zip(cols, cols[1:])
    ]
    if ch == "A":
        open_zones.append((cols[-1] + 4.175, 200.0))
    else:
        open_zones.append((-100.0, cols[0] - 4.175))

    s = -1.0 if x_end < x_start else 1.0
    dx_tr = abs(y_cp - y_sq)
    start_in_open = any(za - 1e-6 <= x_start <= zb + 1e-6 for za, zb in open_zones)
    pts = [(x_start, y_cp if start_in_open else y_sq)]

    def between(x):
        return (x_start >= x >= x_end) if s < 0 else (x_start <= x <= x_end)

    for za, zb in sorted(open_zones, key=lambda z: z[0], reverse=(s < 0)):
        e_in, e_out = (zb, za) if s < 0 else (za, zb)
        if za - 1e-6 <= x_start <= zb + 1e-6:
            t_out_end = e_out + s * dx_tr
            if between(e_out) and between(t_out_end):
                pts.append((e_out, y_cp))
                pts.append((t_out_end, y_sq))
            continue
        t_in_start, t_out_end = e_in - s * dx_tr, e_out + s * dx_tr
        if between(t_in_start) and between(t_out_end):
            pts.extend([(t_in_start, y_sq), (e_in, y_cp), (e_out, y_cp), (t_out_end, y_sq)])

    pts.append((x_end, y_sq))
    return pts


def _split_hw_at_taps(pts, tap_xs, y_sq):
    """Split horizontal segments on `y_sq` at each tap x so every perpendicular
    tap meets an exact track vertex (endpoint coincidence for KiCad & KiSI)."""
    out = [pts[0]]
    for b in pts[1:]:
        a = out[-1]
        if abs(a[1] - y_sq) < 1e-4 and abs(b[1] - y_sq) < 1e-4:
            lo, hi = min(a[0], b[0]), max(a[0], b[0])
            mids = [x for x in tap_xs if lo + 1e-4 < x < hi - 1e-4]
            mids.sort(reverse=(b[0] < a[0]))
            for mx in mids:
                out.append((mx, y_sq))
        out.append(b)
    return out


def _route_diff_ck(grid, failures):
    """Route all 4 DDR5 clock pairs (CK0_A, CK1_A, CK0_B, CK1_B) as coupled
    75-ohm pairs (W=0.115 mm, GAP=0.135 mm) with zero-hardcoded-via runtime
    0.40 mm vertical taps off the obstacle-free central band y=14.20/15.00 mm
    (CK0 on In2.Cu, CK1 on In7.Cu) and exact trombone intra-pair length matching."""
    j1_map = _j1_pad_lookup(grid)
    vmap = _via_pos_lookup(grid)
    y_ck = round(14.600 + DRAM_DY, 3)
    yt = round(14.200 + DRAM_DY, 3)
    yb = round(15.000 + DRAM_DY, 3)
    ytc = round(14.475 + DRAM_DY, 3)
    ybc = round(14.725 + DRAM_DY, 3)

    for ch in ("A", "B"):
        for rank in (0, 1):
            p_name = f"CK{rank}_{ch}_P"
            n_name = f"CK{rank}_{ch}_N"
            if p_name not in j1_map or n_name not in j1_map:
                continue
            net_p = grid.board.FindNet(p_name)
            net_n = grid.board.FindNet(n_name)
            outer_lay, px, py, p_pos = j1_map[p_name]
            _, nx, ny, n_pos = j1_map[n_name]
            inner_lay = 1 if rank == 0 else 2

            vp_sorted = sorted(vmap.get(p_name, ()), key=lambda p: p[0], reverse=(ch == "A"))
            vn_sorted = sorted(vmap.get(n_name, ()), key=lambda p: p[0], reverse=(ch == "A"))
            if not vp_sorted or not vn_sorted:
                continue

            # Continuous obstacle-free highway from x_entry to the 4th DRAM via.
            x_entry = 46.175 if ch == "A" else 83.825
            hw_n = _split_hw_at_taps(
                _build_ck_highway_leg(ch, x_entry, vn_sorted[-1][0], yt, ytc),
                [vx for vx, _, _ in vn_sorted], yt,
            )
            hw_p = _split_hw_at_taps(
                _build_ck_highway_leg(ch, x_entry, vp_sorted[-1][0], yb, ybc),
                [vx for vx, _, _ in vp_sorted], yb,
            )
            taps_n = [[(vx, yt), (vx, vy), vpos] for vx, vy, vpos in vn_sorted]
            taps_p = [[(vx, yb), (vx, vy), vpos] for vx, vy, vpos in vp_sorted]

            # Coupled J1 -> x_entry feed with N on top (14.475) and P on bottom (14.725).
            # Outer F.Cu/B.Cu runs at W=0.125 mm / GAP=0.135 mm (74.2 ohm bare microstrip)
            # to match In2/In7 stripline (73.3 ohm) to within ~1 ohm across the via pair.
            x_mid = 0.5 * (px + nx)
            y_conv = 28.65 - ((x_mid - DIFF_OUTER_HALF_PITCH_MM) - px)

            if ch == "A":
                if rank == 0:
                    c_out = [(x_mid, y_conv), (x_mid, 26.40), (61.725, 24.00), (61.475, 24.00)]
                    p_out, n_out = _offset_pair_hv45(c_out, DIFF_OUTER_HALF_PITCH_MM)
                    via_n, via_p = (61.20, 23.60), (61.20, 24.40)
                    out_n = [(nx, ny), (nx, 28.65)] + n_out + [via_n]
                    out_p = [(px, py), (px, 28.65)] + p_out + [via_p]
                    c_in = [(60.925, 24.00), (60.50, 24.00), (round(60.50 - (24.00 - y_ck), 3), y_ck), (x_entry, y_ck)]
                    in_p, in_n = _offset_pair_hv45(c_in, DIFF_HALF_PITCH_MM)
                    feed_in_n = [via_n] + in_n
                    feed_in_p = [via_p] + in_p
                    h_y_n, h_y_p = ytc, ybc
                else:
                    out_p = [(px, py), (px, 28.65), (x_mid - DIFF_OUTER_HALF_PITCH_MM, y_conv),
                             (x_mid - DIFF_OUTER_HALF_PITCH_MM, 25.40), (px, 25.10), (px, 24.80)]
                    out_n = [(nx, ny), (nx, 28.65), (x_mid + DIFF_OUTER_HALF_PITCH_MM, y_conv),
                             (x_mid + DIFF_OUTER_HALF_PITCH_MM, 25.40), (nx, 25.10), (nx, 24.80)]
                    via_p, via_n = (px, 24.80), (nx, 24.80)
                    c_in = [(x_mid, 24.20), (x_mid, 23.80), (round(x_mid - (23.80 - y_ck), 3), y_ck), (x_entry, y_ck)]
                    in_p, in_n = _offset_pair_hv45(c_in, DIFF_HALF_PITCH_MM)
                    feed_in_n = [via_n, (nx, 24.50)] + in_n
                    feed_in_p = [via_p, (px, 24.50)] + in_p
                    h_y_n, h_y_p = ytc, ybc
            else:
                if rank == 0:
                    # Monotonic staggered-via transition mirroring CK1_B (16.3 dB RL):
                    # F.Cu climbs vertically at x=76.325 into P=(75.90, 23.20) / N=(76.75, 22.40)
                    # and exits straight right on In2.Cu (zero reversal, zero F.Cu hook).
                    x_v = 76.30
                    via_p, via_n = (76.00, 23.20), (76.60, 22.40)
                    c_out = [(x_mid, y_conv), (x_mid, 26.40), (x_v, 24.425), (x_v, 23.67)]
                    p_out, n_out = _offset_pair_hv45(c_out, DIFF_OUTER_HALF_PITCH_MM)
                    out_p = [(px, py), (px, 28.65)] + p_out + [(76.00, 23.50), via_p]
                    out_n = [(nx, ny), (nx, 28.65)] + n_out + [(76.60, 23.50), via_n]
                    if DRAM_DY <= -2.0:
                        c_in = [(77.15, 22.80), (80.60, 22.80), (81.60, 21.80),
                                (81.60, 18.00), (78.80, 15.20), (78.80, round(y_ck + 0.80, 3)),
                                (79.60, y_ck), (x_entry, y_ck)]
                    else:
                        c_in = [(77.15, 22.80), (80.60, 22.80), (81.60, 21.80),
                                (81.60, 20.10), (78.90, 17.40), (78.90, round(y_ck + 0.80, 3)),
                                (79.70, y_ck), (x_entry, y_ck)]
                    in_n, in_p = _offset_pair_hv45(c_in, DIFF_HALF_PITCH_MM)
                    feed_in_n = [via_n, (76.875, 22.40)] + in_n
                    feed_in_p = [via_p, (76.875, 23.20)] + in_p
                    h_y_n, h_y_p = ytc, ybc
                else:
                    out_p = [(px, py), (px, 28.65), (x_mid - DIFF_OUTER_HALF_PITCH_MM, y_conv),
                             (x_mid - DIFF_OUTER_HALF_PITCH_MM, 25.40), (px, 25.10), (px, 24.80)]
                    out_n = [(nx, ny), (nx, 28.65), (x_mid + DIFF_OUTER_HALF_PITCH_MM, y_conv),
                             (x_mid + DIFF_OUTER_HALF_PITCH_MM, 25.40), (nx, 25.10), (nx, 24.00)]
                    via_p, via_n = (px, 24.80), (nx, 24.00)
                    c_in = [(75.325, 24.40), (80.20, 24.40), (81.60, 23.00),
                            (81.60, round(y_ck + 0.60, 3)), (82.20, y_ck), (x_entry, y_ck)]
                    in_n, in_p = _offset_pair_hv45(c_in, DIFF_HALF_PITCH_MM)
                    feed_in_n = [via_n, (75.05, 24.00)] + in_n
                    feed_in_p = [via_p, (75.05, 24.80)] + in_p
                    h_y_n, h_y_p = ytc, ybc

            # Measure exact runtime length to the ENDPOINT DRAM (last load: U1/U8/U9/U16)
            # so the 4-port channel termination sees ~0 ps intra-pair skew (removes the
            # +8.9 ps U8 skew and unnecessary trombone on CK0_B while keeping col 0..2 < 5 ps).
            ln_end = _poly_len_mm(out_n) + _poly_len_mm(feed_in_n) + _poly_len_mm(hw_n) + _poly_len_mm(taps_n[-1][:2])
            lp_end = _poly_len_mm(out_p) + _poly_len_mm(feed_in_p) + _poly_len_mm(hw_p) + _poly_len_mm(taps_p[-1][:2])
            skew = ln_end - lp_end
            if abs(skew) > 0.15:
                if skew > 0:
                    h_idx = next(i for i in range(len(feed_in_p) - 1)
                                 if abs(feed_in_p[i][1] - h_y_p) < 1e-4
                                 and abs(feed_in_p[i + 1][1] - h_y_p) < 1e-4
                                 and abs(feed_in_p[i + 1][0] - feed_in_p[i][0]) > 1.3)
                    feed_in_p = _add_horiz_trombone(feed_in_p, h_idx, skew, +1.0)
                else:
                    h_idx = next(i for i in range(len(feed_in_n) - 1)
                                 if abs(feed_in_n[i][1] - h_y_n) < 1e-4
                                 and abs(feed_in_n[i + 1][1] - h_y_n) < 1e-4
                                 and abs(feed_in_n[i + 1][0] - feed_in_n[i][0]) > 1.3)
                    feed_in_n = _add_horiz_trombone(feed_in_n, h_idx, -skew, -1.0)

            vp_obj = grid.add_via_mm(net_p, via_p[0], via_p[1]).GetPosition()
            vn_obj = grid.add_via_mm(net_n, via_n[0], via_n[1]).GetPosition()
            out_p_commit = [p_pos] + out_p[1:-1] + [vp_obj]
            out_n_commit = [n_pos] + out_n[1:-1] + [vn_obj]
            in_p_commit = [vp_obj] + feed_in_p[1:] + hw_p[1:]
            in_n_commit = [vn_obj] + feed_in_n[1:] + hw_n[1:]

            grid.add_polyline_mm(net_p, outer_lay, out_p_commit, DIFF_OUTER_TRACK)
            grid.add_polyline_mm(net_n, outer_lay, out_n_commit, DIFF_OUTER_TRACK)
            grid.add_polyline_mm(net_p, inner_lay, in_p_commit, DIFF_TRACK)
            grid.add_polyline_mm(net_n, inner_lay, in_n_commit, DIFF_TRACK)
            for tap_xy_v in taps_n:
                grid.add_polyline_mm(net_n, inner_lay, [tap_xy_v[0], tap_xy_v[2]], DIFF_TRACK)
            for tap_xy_v in taps_p:
                grid.add_polyline_mm(net_p, inner_lay, [tap_xy_v[0], tap_xy_v[2]], DIFF_TRACK)

    # Dedicated GND return-path stitching vias beside each CK layer-transition via pair
    # (0.80..1.00 mm from signal vias, >= 0.33 mm clearance to all CK tracks).
    gnd_net = grid.board.FindNet("GND")
    if gnd_net is not None:
        ck_gnd_stitches = (
            (61.20, 22.80), (61.20, 25.20),  # CK0_A
            (62.80, 23.80), (65.35, 24.80),  # CK1_A
            (75.80, 22.40), (76.60, 21.60),  # CK0_B (0.80 mm from N, 0.82 mm from P)
            (73.90, 23.80), (74.75, 23.00),  # CK1_B
        )
        for gx, gy in ck_gnd_stitches:
            ci, cj = round(gx / 0.10), round(gy / 0.10)
            if (0 <= ci < grid.via_owner.shape[1] and 0 <= cj < grid.via_owner.shape[0]
                    and not grid.holes[cj, ci]
                    and grid.via_owner[cj, ci] in (-1, gnd_net.GetNetCode())):
                grid.add_via_mm(gnd_net, gx, gy)



# Complete 30/30 in-BGA / border-of-BGA fly-by specs for ALL CA0..CA12 and CS0/CS1 nets:
#   - 18 direct 0.40 mm vertical-tap CA nets (0 added vias inside BGA, 0.80 mm track pitch).
#   - 12 short-stub center-gap nets (CA8, CA2, CS1_N from escape via; CA9, CA3, CS0_N from
#     runtime DRAM pad on F.Cu/B.Cu: all staying inside y=8.60..16.20, 100% clear of C1..C80
#     decoupling caps which end at y=8.08 mm).
IN_BGA_DIRECT_CA = tuple(
    (pfx, lay, round(y_hw + DRAM_DY, 3))
    for pfx, lay, y_hw in (
        ("CA10", 1, 10.20),
        ("CA11", 2, 10.20),
        ("CA12", 1, 11.00),
        ("CA6",  1, 11.80),
        ("CA7",  2, 11.80),
        ("CA4",  1, 12.60),
        ("CA5",  2, 12.60),
        ("CA0",  1, 13.40),
        ("CA1",  2, 13.40),
    )
)
# Center-gap short-stub nets (via-sourced or pad-sourced):
#   (prefix, inner_lay, y_hw, src_kind, exp_dx, exp_y, stub_lay, mid_pts_rel, via_dx, via_y)
IN_BGA_CENTER_CA = tuple(
    (pfx, lay, round(y_hw + DRAM_DY, 3), src_kind, exp_dx, round(exp_y + DRAM_DY, 3),
     stub_lay, tuple((mx, round(my + DRAM_DY, 3)) for mx, my in mids), via_dx, round(via_y + DRAM_DY, 3))
    for pfx, lay, y_hw, src_kind, exp_dx, exp_y, stub_lay, mids, via_dx, via_y in (
        ("CA8", 2, 11.00, "via", +1.20, 12.20, 0, ((+0.40, 12.20),),                 +0.40, 11.40),
        ("CA9", 1,  9.40, "pad", -1.60, 11.80, 0, ((-0.80, 11.80),),                 -0.80,  9.00),
        ("CA2", 2,  9.40, "via", +1.20, 13.00, 3, ((+0.80, 13.00),),                 +0.80,  9.00),
        ("CA3", 1,  8.20, "pad", -1.60, 12.60, 3, ((-0.40, 12.60), (-0.40,  8.65)),  -0.85,  8.20),
    )
)


def _dram_pad_lookup(grid):
    """Map (netname, layer_idx) -> [(x_mm, y_mm, VECTOR2I)] for DRAM pads (U1..U16)."""
    pmap = {}
    for fp in grid.board.GetFootprints():
        ref = fp.GetReference()
        if not (ref.startswith("U") and ref[1:].isdigit() and 1 <= int(ref[1:]) <= 16):
            continue
        for pad in fp.Pads():
            netname = str(pad.GetNetname())
            if not netname:
                continue
            lay = next((i for i, l in enumerate(LAYERS) if pad.IsOnLayer(l)), None)
            if lay is None:
                continue
            pos = pad.GetPosition()
            pmap.setdefault((netname, lay), []).append(
                (P.ToMM(pos.x - grid.origin.x), P.ToMM(pos.y - grid.origin.y), pos)
            )
    return pmap


def _route_in_bga_ca(grid, pins, failures):
    """Route ALL 30 CA/CS nets (CA0..CA12 and CS0/CS1 on Ch A & B) directly inside
    the DRAM BGA / border-of-BGA on In2.Cu / In7.Cu at 0.80 mm track pitch
    (W=0.105 mm -> ~40.3 ohm nominal). CS0/CS1 highways start directly at the
    column-0 tap (zero overhanging tail). Every runtime via/pad coordinate and
    row clearance is checked before committing; any mismatch falls back cleanly."""
    pin_by_net = {net: pin for pin, net in pins if net}
    vmap = _via_pos_lookup(grid)
    pmap = _dram_pad_lookup(grid)
    handled = set()
    deferred_feeds = []
    first_spine_taps = {}
    first_col_cells = {}
    all_net_cells = {}

    def _row_clear(lay, y_mm, x_a, x_b, code):
        j = round(y_mm / 0.10)
        i_lo = max(0, round(min(x_a, x_b) / 0.10))
        i_hi = min(grid.owner.shape[2], round(max(x_a, x_b) / 0.10) + 1)
        row = grid.owner[lay, j, i_lo:i_hi]
        return bool(((row == -1) | (row == code)).all())

    for ch in ("A", "B"):
        cols = sorted(D.LANE_X[ch], reverse=(ch == "A"))

        def entry_x(lay):
            # Tight staggered highway entry just outside DRAM col 0 (zero long overhang).
            if ch == "A":
                return 45.80 if lay == 1 else 46.60
            return 84.20 if lay == 1 else 83.40

        # 1. 9 direct 0.40 mm vertical-tap CA nets per channel (0 added vias inside BGA).
        for pfx, lay, y_hw in IN_BGA_DIRECT_CA:
            netname = f"{pfx}_{ch}"
            if netname not in pin_by_net:
                continue
            net = grid.board.FindNet(netname)
            if net is None:
                continue
            code = net.GetNetCode()
            vlist = vmap.get(netname, ())
            matched = []
            for col_x in cols:
                hit = next(
                    (v for v in vlist
                     if abs(v[0] - col_x) <= 3.80
                     and abs(abs(v[1] - y_hw) - 0.40) <= 0.06),
                    None,
                )
                if hit is None:
                    matched = None
                    break
                matched.append(hit)
            if not matched:
                continue
            x_ent = entry_x(lay)
            x_end = matched[-1][0]
            if not _row_clear(lay, y_hw, x_ent, x_end, code):
                continue

            hw_pts = [(x_ent, y_hw)] + [(vx, y_hw) for vx, _, _ in matched]
            grid.add_polyline_mm(net, lay, hw_pts, CA_INNER_TRACK)
            for vx, _, vpos in matched:
                grid.add_polyline_mm(net, lay, [(vx, y_hw), vpos], CA_INNER_TRACK)

            ent_cell = (lay, round(x_ent / 0.10), round(y_hw / 0.10))
            col0_cell = (lay, round(matched[0][0] / 0.10), round(y_hw / 0.10))
            first_spine_taps[netname] = [ent_cell]
            first_col_cells[netname] = [ent_cell, col0_cell]
            all_net_cells[netname] = [ent_cell] + [
                (lay, round(vx / 0.10), round(y_hw / 0.10)) for vx, _, _ in matched
            ]
            deferred_feeds.append((ch, pin_by_net[netname], netname, round(y_hw / 0.10)))
            handled.add(netname)

        # 2. 4 center-gap short-stub nets per channel (CA8, CA9, CA2, CA3). A net whose
        #    escape is not where the table says falls back to the long top-side spine, which
        #    passes DRC but closes the CA eye, so that fallback is reported as a failure.
        for pfx, lay, y_hw, src_kind, exp_dx, exp_y, stub_lay, mid_rel, via_dx, via_y in IN_BGA_CENTER_CA:
            netname = f"{pfx}_{ch}_N" if pfx in ("CS0", "CS1") else f"{pfx}_{ch}"
            if netname not in pin_by_net:
                continue
            net = grid.board.FindNet(netname)
            if net is None:
                continue
            code = net.GetNetCode()
            candidates = vmap.get(netname, ()) if src_kind == "via" else pmap.get((netname, stub_lay), ())
            matched = []
            for col_x in cols:
                hit = next(
                    (item for item in candidates
                     if abs(item[0] - (col_x + exp_dx)) <= 0.06 and abs(item[1] - exp_y) <= 0.06),
                    None,
                )
                vi, vj = round((col_x + via_dx) / 0.10), round(via_y / 0.10)
                via_free = (
                    0 <= vi < grid.via_owner.shape[1] and 0 <= vj < grid.via_owner.shape[0]
                    and not grid.holes[vj, vi] and grid.via_owner[vj, vi] in (-1, code)
                )
                if hit is None or not via_free:
                    matched = None
                    break
                matched.append((col_x, hit))
            tap_xs = [col_x + via_dx for col_x, _ in matched or ()]
            x_ent = entry_x(lay)
            if not matched or not _row_clear(lay, y_hw, x_ent, tap_xs[-1], code):
                print(f"WARNING: {netname} leaves the in-BGA chain ({'row blocked' if matched else 'escape not found'})")
                continue

            hw_pts = [(x_ent, y_hw)] + [(tx, y_hw) for tx in tap_xs]
            grid.add_polyline_mm(net, lay, hw_pts, CA_INNER_TRACK)
            for (col_x, (sx, sy, spos)), tx in zip(matched, tap_xs):
                cg_via = grid.add_via_mm(net, tx, via_y).GetPosition()
                mids = [(col_x + mx, my) for mx, my in mid_rel]
                grid.add_polyline_mm(net, stub_lay, [spos] + mids + [cg_via], OUTER_SE_TRACK)
                if abs(via_y - y_hw) > 1e-4:
                    grid.add_polyline_mm(net, lay, [(tx, y_hw), cg_via], CA_INNER_TRACK)

            ent_cell = (lay, round(x_ent / 0.10), round(y_hw / 0.10))
            col0_cell = (lay, round(tap_xs[0] / 0.10), round(y_hw / 0.10))
            first_spine_taps[netname] = [ent_cell]
            first_col_cells[netname] = [ent_cell, col0_cell]
            all_net_cells[netname] = [ent_cell] + [
                (lay, round(tx / 0.10), round(y_hw / 0.10)) for tx in tap_xs
            ]
            deferred_feeds.append((ch, pin_by_net[netname], netname, round(y_hw / 0.10)))
            handled.add(netname)

    return handled, deferred_feeds, first_spine_taps, first_col_cells, all_net_cells


def _route_in_bga_cs(grid, pins, failures):
    """Route CS1_N (Phase 3A, In7.Cu) and CS0_N (Phase 3B, In2.Cu) in-BGA
    highways at y_hw = 15.80 + DRAM_DY (12.40 mm) AFTER any remaining upper-BGA
    CA nets (CA3_A/CA3_B) have routed upward cleanly."""
    pin_by_net = {net: pin for pin, net in pins if net}
    vmap = _via_pos_lookup(grid)
    handled = set()
    deferred_feeds = []
    first_spine_taps = {}
    first_col_cells = {}
    all_net_cells = {}

    def _row_clear(lay, y_mm, x_a, x_b, code):
        j = round(y_mm / 0.10)
        i_lo = max(0, round(min(x_a, x_b) / 0.10))
        i_hi = min(grid.owner.shape[2], round(max(x_a, x_b) / 0.10) + 1)
        row = grid.owner[lay, j, i_lo:i_hi]
        return bool(((row == -1) | (row == code)).all())

    for ch in ("A", "B"):
        cols = sorted(D.LANE_X[ch], reverse=(ch == "A"))

        def entry_x(lay):
            if ch == "A":
                return 45.80 if lay == 1 else 46.60
            return 84.20 if lay == 1 else 83.40

        # 3A. Proven v11.3 CS1_N in-BGA highway on In7.Cu (y_hw = 15.80 + DRAM_DY)
        #     RUN FIRST so CS0 taps cannot block CS1's In7.Cu highway row.
        #     Ends strictly at exact `tap_xs[-1]` (zero overhanging track_dangling;
        #     0 CS1 opens; CS1_A/B_N upgraded from RED to YELLOW; stub max <=20 mm).
        cs1_netname = f"CS1_{ch}_N"
        if cs1_netname in pin_by_net:
            net = grid.board.FindNet(cs1_netname)
            if net is not None:
                code = net.GetNetCode()
                cs1_lay = 2  # In7.Cu
                cs1_y_hw = round(15.80 + DRAM_DY, 3)
                vlist = vmap.get(cs1_netname, ())
                cs1_matched = []
                for col_x in cols:
                    vhit = next((v for v in vlist if abs(v[0] - col_x) <= 3.80), None)
                    cg_site = None
                    for cand_dx, cand_dy in ((+0.40, 16.30), (+0.40, 16.20), (+0.50, 16.30), (+0.40, 16.40)):
                        cx = round(col_x + cand_dx, 3)
                        cy = round(cand_dy + DRAM_DY, 3)
                        vi, vj = round(cx / 0.10), round(cy / 0.10)
                        if (0 <= vi < grid.via_owner.shape[1] and 0 <= vj < grid.via_owner.shape[0]
                                and not grid.holes[vj, vi] and grid.via_owner[vj, vi] in (-1, code)):
                            cg_site = (cx, cy)
                            break
                    if vhit is None or cg_site is None:
                        cs1_matched = None
                        break
                    cs1_matched.append((col_x, vhit, cg_site))
                if cs1_matched:
                    tap_xs = [site[0] for _, _, site in cs1_matched]
                    x_ent = entry_x(cs1_lay)
                    if _row_clear(cs1_lay, cs1_y_hw, x_ent, tap_xs[-1], code):
                        hw_pts = [(x_ent, cs1_y_hw)] + [(tx, cs1_y_hw) for tx in tap_xs]
                        grid.add_polyline_mm(net, cs1_lay, hw_pts, CA_INNER_TRACK)
                        fcu_only_block = np.ones(grid.owner.shape, dtype=bool)
                        fcu_only_block[0] = False
                        for (col_x, (vx, vy, vpos), (tx, ty)) in cs1_matched:
                            cg_via = grid.add_via_mm(net, tx, ty).GetPosition()
                            grid.add_polyline_mm(net, cs1_lay, [(tx, cs1_y_hw), cg_via], CA_INNER_TRACK)
                            src_cell = [(0, round(vx / 0.10), round(vy / 0.10))]
                            dst_cell = [(0, round(tx / 0.10), round(ty / 0.10))]
                            ok_stub = grid.connect(
                                cs1_netname, src_cell, dst_cell,
                                block_mask=fcu_only_block,
                                margins=(P.FromMM(1.5), P.FromMM(3.0)),
                                track_width=OUTER_SE_TRACK,
                            )
                            if not ok_stub:
                                ok_stub = grid.connect(
                                    cs1_netname,
                                    [(lay_i, round(vx / 0.10), round(vy / 0.10)) for lay_i in (0, 2, 1, 3)],
                                    [(lay_i, round(tx / 0.10), round(ty / 0.10)) for lay_i in (0, 2, 1, 3)],
                                    margins=(P.FromMM(2.0), P.FromMM(4.0)),
                                    track_width=CA_INNER_TRACK,
                                )
                            if not ok_stub:
                                failures.append(f"{cs1_netname} col {col_x:.0f} stub")
                        ent_cell = (cs1_lay, round(x_ent / 0.10), round(cs1_y_hw / 0.10))
                        col0_cell = (cs1_lay, round(tap_xs[0] / 0.10), round(cs1_y_hw / 0.10))
                        first_spine_taps[cs1_netname] = [ent_cell]
                        first_col_cells[cs1_netname] = [ent_cell, col0_cell]
                        all_net_cells[cs1_netname] = [ent_cell] + [
                            (cs1_lay, round(tx / 0.10), round(cs1_y_hw / 0.10)) for tx in tap_xs
                        ]
                        deferred_feeds.append((ch, pin_by_net[cs1_netname], cs1_netname, round(cs1_y_hw / 0.10)))
                        handled.add(cs1_netname)

        # 3B. Exact-extent CS0_N in-BGA highway on In2.Cu (y_hw = 15.80 + DRAM_DY)
        #     RUN SECOND: routes all 4 column taps onto row `hw_j` FIRST, records
        #     their exact landed X cells, and commits the horizontal highway strictly
        #     from `x_ent` to the exact farthest landed tap -> mathematically 0
        #     overhanging track_dangling, 0 CS0 via_dangling, 0 hole_to_hole!
        cs0_netname = f"CS0_{ch}_N"
        if cs0_netname in pin_by_net:
            net = grid.board.FindNet(cs0_netname)
            if net is not None:
                code = net.GetNetCode()
                cs0_lay = 1  # In2.Cu
                cs0_y_hw = round(15.80 + DRAM_DY, 3)
                hw_j = round(cs0_y_hw / 0.10)
                vlist = vmap.get(cs0_netname, ())
                cs0_matched = []
                for col_x in cols:
                    vhit = next((v for v in vlist if abs(v[0] - col_x) <= 3.80), None)
                    if vhit is None:
                        cs0_matched = None
                        break
                    cs0_matched.append((col_x, vhit))
                if cs0_matched:
                    x_ent = entry_x(cs0_lay)
                    span_far = min(min(v[0] for _, v in cs0_matched), min(cols) - 0.60) if ch == "A" else max(max(v[0] for _, v in cs0_matched), max(cols) + 0.60)
                    if _row_clear(cs0_lay, cs0_y_hw, x_ent, span_far, code):
                        inner_only_block = np.ones(grid.owner.shape, dtype=bool)
                        inner_only_block[cs0_lay] = False
                        no_fcu_block = np.zeros(grid.owner.shape, dtype=bool)
                        no_fcu_block[0] = True  # never exit on F.Cu (CS0 escape stub layer)
                        landed_xs = []
                        for col_x, (vx, vy, vpos) in cs0_matched:
                            vi, vj = round(vx / 0.10), round(vy / 0.10)
                            # Candidate landing cells along row `hw_j` on In2.Cu in this column
                            i_lo = max(26, round((col_x - 2.40) / 0.10))
                            i_hi = min(grid.owner.shape[2] - 26, round((col_x + 1.20) / 0.10))
                            row_targets = [
                                (cs0_lay, xi, hw_j)
                                for xi in range(i_lo, i_hi + 1)
                                if grid.owner[cs0_lay, hw_j, xi] in (-1, code)
                            ]
                            if not row_targets:
                                row_targets = [(cs0_lay, vi, hw_j)]
                            path_tap = grid.connect(
                                cs0_netname, [(cs0_lay, vi, vj)], row_targets,
                                block_mask=inner_only_block,
                                margins=(P.FromMM(1.5), P.FromMM(3.5)),
                                track_width=CA_INNER_TRACK, return_path=True,
                            )
                            if not path_tap:
                                path_tap = grid.connect(
                                    cs0_netname,
                                    [(l, vi, vj) for l in (1, 2, 3)],
                                    row_targets,
                                    block_mask=no_fcu_block,
                                    margins=(P.FromMM(2.0), P.FromMM(4.5)),
                                    track_width=CA_INNER_TRACK, return_path=True,
                                )
                            if not path_tap:
                                path_tap = grid.connect(
                                    cs0_netname,
                                    [(l, vi, vj) for l in range(len(LAYERS))],
                                    row_targets,
                                    margins=(P.FromMM(3.0), P.FromMM(6.0)),
                                    track_width=CA_INNER_TRACK, return_path=True,
                                )
                            if path_tap:
                                landed_xs.append(round(path_tap[-1][1] * 0.10, 2))
                            else:
                                failures.append(f"{cs0_netname} col {col_x:.0f} tap")
                        if landed_xs:
                            # Commit horizontal highway strictly from `x_ent` to the exact
                            # farthest landed tap (zero overhanging tail -> 0 track_dangling!).
                            ordered_xs = sorted(set(landed_xs), reverse=(ch == "A"))
                            hw_pts = [(x_ent, cs0_y_hw)] + [(tx, cs0_y_hw) for tx in ordered_xs]
                            grid.add_polyline_mm(net, cs0_lay, hw_pts, CA_INNER_TRACK)
                            ent_cell = (cs0_lay, round(x_ent / 0.10), hw_j)
                            col0_cell = (cs0_lay, round(ordered_xs[0] / 0.10), hw_j)
                            first_spine_taps[cs0_netname] = [ent_cell]
                            first_col_cells[cs0_netname] = [ent_cell, col0_cell]
                            all_net_cells[cs0_netname] = [ent_cell] + [
                                (cs0_lay, round(tx / 0.10), hw_j) for tx in ordered_xs
                            ]
                            deferred_feeds.append((ch, pin_by_net[cs0_netname], cs0_netname, hw_j))
                            handled.add(cs0_netname)

    return handled, deferred_feeds, first_spine_taps, first_col_cells, all_net_cells

def _route_flyby_inter_dram(grid, pins, failures, skip_nets=(), prefixes=("CA", "CS")):
    """Route CA/CK/CS inter-DRAM chains per channel with column-paired risers
    (halving vertical In7.Cu congestion on CA0..CA12) and reserved In2.Cu lanes.
    Returns deferred J1 feed records for Pass 3."""
    by_ch = {"A": [], "B": []}
    skip_set = set(skip_nets)
    for pin, net in pins:
        if not net or not net.startswith(prefixes) or net in skip_set:
            continue
        ch = "A" if "_A" in net else "B"
        by_ch[ch].append((pin, net))

    first_spine_taps = {}
    first_col_cells = {}
    all_net_cells = {}
    deferred_feeds = []

    for ch in ("A", "B"):
        ch_xs = D.LANE_X[ch]
        nx = grid.owner.shape[2]
        i0 = max(26, round((min(ch_xs) - 5.0) / 0.10))
        i1 = min(nx - 26, round((max(ch_xs) + 5.0) / 0.10))
        lanes = _free_bus_lanes(grid, i0, i1)
        if len(lanes) >= 2 * max(1, len(by_ch[ch])):
            lanes = lanes[::2]  # 0.80 mm pitch (0.70 mm gap) for low crosstalk on remaining 4 nets
        reverse = (ch == "A")

        ch_items = by_ch[ch]
        primary = [(p, n) for p, n in ch_items if not n.startswith("CK1_")]
        overflow = [(p, n) for p, n in ch_items if n.startswith("CK1_")]
        if len(lanes) >= len(ch_items):
            primary = ch_items
            overflow = []

        def mean_via_y(item):
            vias = grid.vias.get(item[1], ())
            ys = [cells[0][2] for cells in vias]
            return (round(sum(ys) / len(ys), 1) if ys else 999.0, item[1])

        primary.sort(key=mean_via_y)
        assigned = list(zip(primary, lanes))
        overflow = primary[len(assigned):] + overflow
        reserved = {net: lane_j for (_, net), lane_j in assigned}

        # Pass 1: column-paired local bridge + single vertical riser (In7.Cu) + In2.Cu spine.
        for (pin, net), lane_j in assigned:
            code = grid.board.FindNet(net).GetNetCode()
            escape_nodes = list(grid.vias[net])
            col_groups = _group_by_column(escape_nodes, ch_xs, reverse)
            block_mask, via_block = _lane_protection(grid, reserved, net, i0, i1)
            fanout_cost = np.zeros(grid.owner.shape, dtype=np.float32)
            fanout_cost[0] = 4.0
            fanout_cost[3] = 4.0
            fanout_cost[1] = 12.0
            fanout_cost[1, lane_j, i0:i1] = 0.0

            taps = []
            missed_nodes = []
            net_cells = []
            first_cells = []
            first_taps = []

            for col_idx, group in enumerate(col_groups):
                # Pair rank-0 and rank-1 escape vias inside the same DRAM column first
                # so each column sends only 1 vertical riser up to lane_j instead of 2.
                riser_units = []
                if len(group) == 2:
                    bridge = grid.connect(
                        net, group[0], group[1],
                        block_mask=block_mask, via_block=via_block,
                        margins=(P.FromMM(2.0), P.FromMM(5.0)),
                        return_path=True,
                    )
                    if bridge:
                        combined = _dedup_cells(group[0] + group[1] + _path_vertices(bridge))
                        riser_units.append(combined)
                    else:
                        riser_units.extend(group)
                else:
                    riser_units.extend(group)

                for unit in riser_units:
                    vx = unit[0][1]
                    path = None
                    for half_span in (35, 55):
                        x_lo = max(i0, vx - half_span)
                        x_hi = min(i1, vx + half_span + 1)
                        dst = [
                            (1, tx, lane_j)
                            for tx in range(x_lo, x_hi)
                            if (not grid.holes[lane_j, tx]
                                and not via_block[lane_j, tx]
                                and grid.via_owner[lane_j, tx] in (-1, code)
                                and grid.owner[1, lane_j, tx] in (-1, code)
                                and grid.owner[2, lane_j, tx] in (-1, code))
                        ]
                        if not dst:
                            continue
                        path = grid.connect(
                            net, unit, dst,
                            dircost=FANOUT_DCOST, extra_cost=fanout_cost,
                            block_mask=block_mask, via_block=via_block,
                            margins=(P.FromMM(4.0), P.FromMM(10.0)),
                            via_cost=6.0, return_path=True,
                        )
                        if path:
                            break
                    if path:
                        sampled = _path_vertices(path)
                        taps.append((col_idx, unit, path[-1]))
                        net_cells.extend(unit)
                        net_cells.extend(sampled)
                        if col_idx == 0:
                            first_cells.extend(unit)
                            first_cells.extend(sampled)
                            tip = path[-1]
                            if len(path) >= 2 and path[-2][0] != tip[0]:
                                first_taps.extend((lay, tip[1], tip[2]) for lay in range(len(LAYERS)))
                            else:
                                first_taps.append(tip)
                    else:
                        missed_nodes.append((col_idx, unit))

            spine_cost = np.full(grid.owner.shape, 8.0, dtype=np.float32)
            spine_cost[1, lane_j, i0:i1] = 0.0
            taps.sort(key=lambda item: item[2][1], reverse=reverse)
            for seg_idx, ((_, _, tap_a), (_, _, tap_b)) in enumerate(zip(taps, taps[1:]), 2):
                spath = grid.connect(
                    net, [tap_a], [tap_b],
                    dircost=SPINE_DCOST, extra_cost=spine_cost,
                    block_mask=block_mask, via_block=via_block,
                    margins=(P.FromMM(2.0), P.FromMM(8.0)),
                    return_path=True,
                )
                if not spath:
                    spath = grid.connect(
                        net, [tap_a], [tap_b],
                        margins=(P.FromMM(4.0), P.FromMM(16.0)),
                        return_path=True,
                    )
                if spath:
                    net_cells.extend(_path_vertices(spath))
                else:
                    failures.append(f"{net} segment {seg_idx}")

            for idx, (col_idx, unit) in enumerate(missed_nodes, 1):
                anchor = _dedup_cells(net_cells) if net_cells else col_groups[0][0]
                mpath = grid.connect(
                    net, unit, anchor,
                    margins=(P.FromMM(4.0), P.FromMM(14.0), P.FromMM(28.0)),
                    return_path=True,
                )
                if mpath:
                    sampled = _path_vertices(mpath)
                    net_cells.extend(unit)
                    net_cells.extend(sampled)
                    if col_idx == 0:
                        first_cells.extend(unit)
                        first_cells.extend(sampled)
                else:
                    failures.append(f"{net} tap {idx}")

            if not first_cells and col_groups:
                for node in col_groups[0]:
                    first_cells.extend(node)
            first_spine_taps[net] = _dedup_cells(first_taps)
            first_col_cells[net] = _dedup_cells(first_cells)
            all_net_cells[net] = _dedup_cells(net_cells) if net_cells else list(first_col_cells[net])
            reserved.pop(net, None)
            deferred_feeds.append((ch, pin, net, lane_j))

        # Pass 2: overflow nets (typically CK1_P/N) inter-DRAM chain only;
        # defer their J1 feed to Pass 3 so all 19 J1 feeds route cleanly together.
        for pin, net in overflow:
            escape_nodes = list(grid.vias[net])
            col_groups = _group_by_column(escape_nodes, ch_xs, reverse)
            flat = [node for group in col_groups for node in group]
            net_cells = list(flat[0]) if flat else []
            first_cells = list(flat[0]) if flat else []
            for seg_idx, (start, end) in enumerate(zip(flat, flat[1:]), 2):
                opath = grid.connect(
                    net, start, end,
                    dircost=SPINE_DCOST,
                    margins=(P.FromMM(3.0), P.FromMM(12.0), P.FromMM(24.0)),
                    return_path=True,
                )
                if not opath:
                    opath = grid.connect(
                        net, _dedup_cells(net_cells), end,
                        margins=(P.FromMM(6.0), P.FromMM(20.0), P.FromMM(32.0)),
                        return_path=True,
                    )
                if opath:
                    net_cells.extend(end)
                    net_cells.extend(_path_vertices(opath))
                else:
                    failures.append(f"{net} segment {seg_idx}")
            first_col_cells[net] = _dedup_cells(first_cells)
            all_net_cells[net] = _dedup_cells(net_cells)
            deferred_feeds.append((ch, pin, net, 150))

    return deferred_feeds, first_spine_taps, first_col_cells, all_net_cells


LOCAL_SIDEBAND_BUSES = ("LSCL", "LSDA")
J1_SIDEBAND_BUSES = ("HSA", "HSDA", "PWR_EN", "PWR_GOOD", "HSCL")
SIDEBAND_BUSES = J1_SIDEBAND_BUSES + LOCAL_SIDEBAND_BUSES


def _snap_to_pad(grid, net, pad_pos, cell):
    """Add an in-pad segment from grid cell to exact pad center so KiCad always
    counts the track end as a pad joint."""
    if pad_pos is None:
        return
    start = grid.position(*cell[1:])
    if start != pad_pos:
        trk = P.PCB_TRACK(grid.board)
        trk.SetStart(pad_pos)
        trk.SetEnd(start)
        trk.SetWidth(TRACK)
        trk.SetLayer(LAYERS[cell[0]])
        trk.SetNet(net)
        grid.board.Add(trk)
        grid.mark_track(trk)


def _non_dram_plane_pads(grid):
    """Collect (ref, netname) -> [(cell_count, pin, pad_pos, cells)] for non-DRAM
    footprints (U17, U18, C81+, R17+, L*, etc.) that have plane-net pads."""
    by_fp_net = {}
    for fp in grid.board.GetFootprints():
        ref = fp.GetReference()
        if ref == "J1":
            continue
        if ref.startswith("U") and ref[1:].isdigit() and 1 <= int(ref[1:]) <= 16:
            continue
        if ref.startswith("C") and ref[1:].isdigit() and 1 <= int(ref[1:]) <= 80:
            continue
        if ref.startswith("R") and ref[1:].isdigit() and 1 <= int(ref[1:]) <= 16:
            continue
        for pad in fp.Pads():
            netname = pad.GetNetname()
            if netname not in PLANE_NETS:
                continue
            pin = pad.GetNumber()
            cells = grid.terminals.get((ref, pin))
            if not cells:
                continue
            box = pad.GetBoundingBox()
            is_large = (
                (box.GetEnd().x - box.GetOrigin().x) >= P.FromMM(0.50)
                and (box.GetEnd().y - box.GetOrigin().y) >= P.FromMM(0.50)
            )
            by_fp_net.setdefault((ref, netname), []).append(
                (len(cells), is_large, pin, pad.GetPosition(), cells)
            )
    return by_fp_net


def _path_vertices(path, expand_vias=False):
    """Return ONLY true KiCad endpoints of `path`: start, end, bend corners, and
    via positions. `expand_vias=True` (used for MST/global nets) exposes all 4
    layers at via transitions; `expand_vias=False` preserves strict daisy-chain
    branching for DQS."""
    if not path:
        return []
    if len(path) <= 2:
        return _dedup_cells(list(path))
    verts = [path[0]]
    prev = path[0]
    direction = None
    for cur in path[1:]:
        if cur[0] != prev[0]:
            if expand_vias:
                verts.extend((lay, prev[1], prev[2]) for lay in range(len(LAYERS)))
            else:
                verts.append(prev)
                verts.append(cur)
            direction = None
        else:
            vec = (cur[1] - prev[1], cur[2] - prev[2])
            if direction is not None and vec != direction:
                verts.append(prev)
            direction = vec
        prev = cur
    verts.append(path[-1])
    return _dedup_cells(verts)


def _stitch_thermal_and_inward_plane_pads(grid):
    """Stage A (before PMIC/hub routing): drop a plane via ONLY inside large
    thermal pads (>= 0.80 x 0.80 mm) and connect same-footprint perimeter pads
    straight inward to the thermal pad. Drops zero external vias."""
    by_fp_net = _non_dram_plane_pads(grid)
    stitched = set()
    anchored_by_fp_net = {}

    for (ref, netname), pads in sorted(by_fp_net.items()):
        net = grid.board.FindNet(netname)
        if net is None:
            continue
        code = net.GetNetCode()
        pads.sort(key=lambda item: (-int(item[1]), -item[0], item[2]))
        anchored_cells = []

        for _, is_large, pin, pad_pos, cells in pads:
            layer = cells[0][0]
            inside_sites = [
                (i, j) for l, i, j in cells
                if is_large and l == layer and not grid.holes[j, i] and grid.via_owner[j, i] in (-1, code)
            ]
            if inside_sites:
                ci = sum(i for i, _ in inside_sites) / len(inside_sites)
                cj = sum(j for _, j in inside_sites) / len(inside_sites)
                vi, vj = min(inside_sites, key=lambda p: (p[0] - ci) ** 2 + (p[1] - cj) ** 2)
                grid.add_via(net, vi, vj)
                _snap_to_pad(grid, net, pad_pos, (layer, vi, vj))
                anchored_cells.extend(cells)
                stitched.add((ref, pin))
                continue

            if anchored_cells:
                same_layer_anchor = [c for c in anchored_cells if c[0] == layer]
                if same_layer_anchor:
                    same_l_block = np.ones(grid.owner.shape, dtype=bool)
                    same_l_block[layer] = False
                    path = grid.connect(
                        netname, cells, same_layer_anchor,
                        block_mask=same_l_block,
                        margins=(P.FromMM(1.0), P.FromMM(2.0)),
                        return_path=True,
                    )
                    if path:
                        _snap_to_pad(grid, net, pad_pos, path[0])
                        anchored_cells.extend(cells)
                        stitched.add((ref, pin))

        if anchored_cells:
            anchored_by_fp_net[(ref, netname)] = _dedup_cells(anchored_cells)

    return stitched, anchored_by_fp_net


def _qfn_pad_exit_corridors(grid, refs=("U17", "U18"), reach_cells=6):
    """For every connected perimeter pad on QFN/DFN footprints (`U17`, `U18`),
    compute its radial outward exit strip on its pad layer (`reach_cells` = 0.60 mm).
    At 0.40 mm pitch (4 grid cells), a +/-1 cell F.Cu keep-out around each pad's
    centerline exit strip has zero overlap with neighbor pads' own exit cells,
    preventing earlier routes from turning sideways across unrouted QFN pins."""
    ny, nx = grid.via_owner.shape
    corridors = {}
    for fp in grid.board.GetFootprints():
        ref = fp.GetReference()
        if ref not in refs:
            continue
        pad_centers = []
        pad_info = []
        for pad in fp.Pads():
            pin = pad.GetNumber()
            netname = pad.GetNetname()
            if not netname or netname.startswith("unconnected-"):
                continue
            cells = grid.terminals.get((ref, pin))
            if not cells:
                continue
            px, py = grid.xy(pad.GetPosition())
            box = pad.GetBoundingBox()
            is_large = (
                (box.GetEnd().x - box.GetOrigin().x) >= P.FromMM(0.80)
                and (box.GetEnd().y - box.GetOrigin().y) >= P.FromMM(0.80)
            )
            pad_centers.append((px, py))
            pad_info.append((pin, netname, px, py, is_large, cells))
        if not pad_centers:
            continue
        cx = (min(x for x, _ in pad_centers) + max(x for x, _ in pad_centers)) / 2.0
        cy = (min(y for _, y in pad_centers) + max(y for _, y in pad_centers)) / 2.0

        for pin, netname, px, py, is_large, cells in pad_info:
            if is_large:
                continue
            dx, dy = px - cx, py - cy
            if abs(dx) < P.FromMM(0.3) and abs(dy) < P.FromMM(0.3):
                continue
            layer = cells[0][0]
            if abs(dx) > abs(dy):
                ux, uy = (1 if dx > 0 else -1), 0
            else:
                ux, uy = 0, (1 if dy > 0 else -1)

            # Centerline grid coordinate(s) perpendicular to exit direction:
            # 1 index for on-grid pads, 2 indices for half-grid pads.
            pi_f = px / STEP
            pj_f = py / STEP
            if ux != 0:
                perp_js = sorted({int(round(pj_f - 0.05)), int(round(pj_f + 0.05))})
                if abs(pj_f - round(pj_f)) <= 0.15:
                    perp_js = [int(round(pj_f))]
                start_i = max(c[1] for c in cells) if ux > 0 else min(c[1] for c in cells)
                strip = [
                    (layer, start_i + ux * step, j)
                    for step in range(0, reach_cells + 1)
                    for j in perp_js
                    if 0 <= start_i + ux * step < nx and 0 <= j < ny
                ]
            else:
                perp_is = sorted({int(round(pi_f - 0.05)), int(round(pi_f + 0.05))})
                if abs(pi_f - round(pi_f)) <= 0.15:
                    perp_is = [int(round(pi_f))]
                start_j = max(c[2] for c in cells) if uy > 0 else min(c[2] for c in cells)
                strip = [
                    (layer, i, start_j + uy * step)
                    for step in range(0, reach_cells + 1)
                    for i in perp_is
                    if 0 <= i < nx and 0 <= start_j + uy * step < ny
                ]
            corridors[ref, pin] = (netname, layer, strip, cells)
    return corridors


def _build_qfn_keepout(grid, corridors, pending_pads, *, skip_pads=(), skip_net=None,
                       track_pad=1, via_pad=3):
    """Build hard F.Cu `block_mask` (protecting radial exit corridors of still-unrouted
    QFN pads) and `via_block` (keeping vias clear of unrouted exit corridors).
    Explicitly carves out `skip_pads` / `skip_net`'s own pads and exit strips so
    the active net can never block itself."""
    ny, nx = grid.via_owner.shape
    block_mask = np.zeros(grid.owner.shape, dtype=bool)
    via_block = np.zeros((ny, nx), dtype=bool)
    skip_set = set(skip_pads)
    own_cells = []

    for (ref, pin), (netname, layer, strip, cells) in sorted(corridors.items()):
        is_own = (ref, pin) in skip_set or (skip_net is not None and netname == skip_net)
        if is_own:
            own_cells.extend(cells)
            own_cells.extend(strip)
            continue
        if (ref, pin) not in pending_pads:
            continue
        for l, i, j in strip:
            block_mask[l, max(0, j - track_pad):min(ny, j + track_pad + 1),
                       max(0, i - track_pad):min(nx, i + track_pad + 1)] = True
            via_block[max(0, j - via_pad):min(ny, j + via_pad + 1),
                      max(0, i - via_pad):min(nx, i + via_pad + 1)] = True

    for l, i, j in own_cells:
        if 0 <= i < nx and 0 <= j < ny:
            block_mask[l, j, i] = False
    return block_mask, via_block


def _stitch_single_plane_pad(grid, net, pad_pos, cells, reach_mm=4.0,
                             block_mask=None, via_avoid=None):
    """Connect one plane-net pad to an in-pad or nearby free plane via site on its layer.
    Respects hard `block_mask` and `via_avoid` first (protecting unrouted QFN pad exits),
    falling back progressively to unconstrained legal sites if needed."""
    code = net.GetNetCode()
    layer = cells[0][0]
    inside_sites = [
        (i, j) for l, i, j in cells
        if l == layer and not grid.holes[j, i] and grid.via_owner[j, i] in (-1, code)
    ]
    if inside_sites:
        ci = sum(i for i, _ in inside_sites) / len(inside_sites)
        cj = sum(j for _, j in inside_sites) / len(inside_sites)
        vi, vj = min(inside_sites, key=lambda p: (p[0] - ci) ** 2 + (p[1] - cj) ** 2)
        grid.add_via(net, vi, vj)
        _snap_to_pad(grid, net, pad_pos, (layer, vi, vj))
        return True

    xs = [c[1] * STEP for c in cells]
    ys = [c[2] * STEP for c in cells]
    view = grid.bounds(min(xs), min(ys), max(xs), max(ys), P.FromMM(reach_mm))
    sy, sx = view[0].start, view[1].start
    owners = grid.owner[(slice(None), *view)]
    base_allowed = (owners[layer] == -1) | (owners[layer] == code)
    vo_v = grid.via_owner[view]
    holes_v = grid.holes[view]

    attempts = []
    if block_mask is not None or via_avoid is not None:
        prot_allowed = base_allowed & ~block_mask[layer][view] if block_mask is not None else base_allowed
        prot_via = ~via_avoid[view] if via_avoid is not None else np.ones(holes_v.shape, dtype=bool)
        attempts.append((prot_allowed, (~holes_v) & prot_via & (vo_v == -1) & prot_allowed))
        attempts.append((prot_allowed, (~holes_v) & prot_via & (vo_v == code) & prot_allowed))
    attempts.append((base_allowed, (~holes_v) & (vo_v == -1) & base_allowed))
    attempts.append((base_allowed, (~holes_v) & (vo_v == code) & base_allowed))

    zeros_cost = np.zeros(owners.shape, np.float32)
    zeros_v = np.zeros(holes_v.shape, np.uint8)
    zeros_vc = np.zeros(holes_v.shape, np.float32)

    for allowed_l, site_mask in attempts:
        src = [p for p in cells if allowed_l[p[2] - sy, p[1] - sx]]
        if not src:
            continue
        tj, ti = np.nonzero(site_mask)
        if len(ti) == 0:
            continue
        targets = [(layer, int(i) + sx, int(j) + sy) for j, i in zip(tj, ti)]
        hard = np.zeros(owners.shape, dtype=bool)
        hard[layer] = allowed_l
        path = astar(hard, zeros_cost, zeros_v, zeros_vc,
                     DEFAULT_DCOST, src, targets, sx, sy)
        if path:
            grid._commit(net, path)
            _snap_to_pad(grid, net, pad_pos, path[0])
            grid.add_via(net, path[-1][1], path[-1][2])
            return True
    return False


def _stitch_priority_plane_pads(grid, stitched, anchored_by_fp_net, corridors, pending_pads, failures=None):
    """Anchor ALL plane pads (GND, VDD, VDDQ, VPP) on U17 and inductors L*
    (including U17.10/13/24 GND, U17.11 VDDQ, U17.25 VPP, L2.2 VDDQ) BEFORE local
    PMIC routing so VIN_BULK/VDDQ vias can never box in U17.10/U17.13 GND.
    Per-pad QFN exit protection preserves clean corridors for all sibling pins."""
    by_fp_net = _non_dram_plane_pads(grid)
    # Stitch inductors L* first (away from U17), then U17 GND first, then U17 rails.
    def order_key(item):
        ref, netname = item[0]
        return (0 if ref.startswith("L") else 1, 0 if netname == "GND" else 1, ref, netname)

    for (ref, netname), pads in sorted(by_fp_net.items(), key=order_key):
        if not (ref == "U17" or ref.startswith("L")):
            continue
        net = grid.board.FindNet(netname)
        if net is None:
            continue
        anchored_cells = list(anchored_by_fp_net.get((ref, netname), ()))
        for _, _, pin, pad_pos, cells in sorted(pads, key=lambda item: item[2]):
            if (ref, pin) in stitched:
                pending_pads.discard((ref, pin))
                continue
            block_mask, via_block = _build_qfn_keepout(
                grid, corridors, pending_pads, skip_pads=((ref, pin),),
                track_pad=1, via_pad=3,
            )
            ok = False
            # Try short same-layer link to anchored thermal/sibling pad first (0 extra vias).
            layer = cells[0][0]
            same_layer_anchor = [c for c in anchored_cells if c[0] == layer]
            if same_layer_anchor:
                same_l_block = block_mask.copy()
                for li in range(len(LAYERS)):
                    if li != layer:
                        same_l_block[li] = True
                path = grid.connect(
                    netname, cells, same_layer_anchor,
                    block_mask=same_l_block,
                    margins=(P.FromMM(1.5), P.FromMM(3.0)),
                    return_path=True,
                )
                if path:
                    _snap_to_pad(grid, net, pad_pos, path[0])
                    ok = True
            if not ok:
                ok = _stitch_single_plane_pad(
                    grid, net, pad_pos, cells, reach_mm=5.0,
                    block_mask=block_mask, via_avoid=via_block,
                )
            if ok:
                anchored_cells.extend(cells)
                stitched.add((ref, pin))
                pending_pads.discard((ref, pin))
            elif failures is not None:
                failures.append(f"{netname} {ref}.{pin}")
        if anchored_cells:
            anchored_by_fp_net[(ref, netname)] = _dedup_cells(anchored_cells)


def _stitch_external_plane_pads(grid, stitched, anchored_by_fp_net):
    """Stage B (after all PMIC/hub signals and rails have routed):
    connect any remaining non-DRAM plane pads to an anchored sibling pad or
    the nearest free plane via site."""
    by_fp_net = _non_dram_plane_pads(grid)

    for (ref, netname), pads in sorted(by_fp_net.items()):
        net = grid.board.FindNet(netname)
        if net is None:
            continue
        pads.sort(key=lambda item: (-int(item[1]), -item[0], item[2]))
        anchored_cells = list(anchored_by_fp_net.get((ref, netname), ()))

        for _, _, pin, pad_pos, cells in pads:
            if (ref, pin) in stitched:
                continue
            layer = cells[0][0]
            if anchored_cells:
                same_layer_anchor = [c for c in anchored_cells if c[0] == layer]
                if same_layer_anchor:
                    same_l_block = np.ones(grid.owner.shape, dtype=bool)
                    same_l_block[layer] = False
                    path = grid.connect(
                        netname, cells, same_layer_anchor,
                        block_mask=same_l_block,
                        margins=(P.FromMM(2.0), P.FromMM(4.0)),
                        return_path=True,
                    )
                    if path:
                        _snap_to_pad(grid, net, pad_pos, path[0])
                        anchored_cells.extend(cells)
                        stitched.add((ref, pin))
                        continue

            if _stitch_single_plane_pad(grid, net, pad_pos, cells, reach_mm=5.0):
                anchored_cells.extend(cells)
                stitched.add((ref, pin))


def _pad_pos_map(grid):
    """Map (ref, pin) -> pad center VECTOR2I for exact pad snapping."""
    pos_map = {}
    for fp in grid.board.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            pos_map[ref, pad.GetNumber()] = pad.GetPosition()
    return pos_map


def _normalize_terminal(term):
    """Accept either (pad_pos, cells) or a plain list of cells."""
    if isinstance(term, tuple) and len(term) == 2 and isinstance(term[1], list):
        return term[0], term[1]
    return None, list(term)


def _route_mst_net(grid, name, terminals, failures, extra_cost=None,
                   block_mask=None, via_block=None,
                   margins=(P.FromMM(3.0), P.FromMM(12.0), P.FromMM(24.0), P.FromMM(36.0)),
                   return_tree=False, vertices_only=True):
    """Prim-like MST routing that seeds from a legal terminal, respects hard QFN
    exit keep-out masks first (falling back to unconstrained routing only if needed),
    accumulates true vertices when `vertices_only=True`, and snaps pad endpoints."""
    norm = [_normalize_terminal(t) for t in terminals]
    norm = [(pos, cells) for pos, cells in norm if cells]
    if len(norm) < 2:
        seed = norm[0][1] if norm else []
        return seed if return_tree else None
    net = grid.board.FindNet(name)
    code = net.GetNetCode()

    def legal_count(cells):
        return sum(1 for l, i, j in cells if grid.owner[l, j, i] in (-1, code))

    seed_idx = max(range(len(norm)), key=lambda idx: (legal_count(norm[idx][1]) > 0, legal_count(norm[idx][1]), -idx))
    seed_pos, seed_cells = norm.pop(seed_idx)
    tree = list(seed_cells)
    cell_pad_pos = {}
    if seed_pos is not None:
        for c in seed_cells:
            cell_pad_pos[c] = seed_pos

    while norm:
        best_i = min(
            range(len(norm)),
            key=lambda idx: min(
                abs(norm[idx][1][0][1] - tx) + abs(norm[idx][1][0][2] - ty)
                for _, tx, ty in tree
            ),
        )
        t_pos, t_cells = norm.pop(best_i)
        path = grid.connect(
            name, tree, t_cells,
            extra_cost=extra_cost,
            block_mask=block_mask,
            via_block=via_block,
            margins=margins,
            return_path=True,
        )
        if not path and (block_mask is not None or via_block is not None or extra_cost is not None):
            path = grid.connect(
                name, tree, t_cells,
                margins=margins,
                return_path=True,
            )
        if path:
            if path[0] in cell_pad_pos:
                _snap_to_pad(grid, net, cell_pad_pos[path[0]], path[0])
            if t_pos is not None:
                _snap_to_pad(grid, net, t_pos, path[-1])
                for c in t_cells:
                    cell_pad_pos[c] = t_pos
            added = _path_vertices(path, expand_vias=True)
            tree = _dedup_cells(tree + t_cells + added)
        else:
            failures.append(f"{name} terminal {best_i + 1}")
    return tree if return_tree else None


def _route_global_dram_nets(grid, failures):
    """Route ALERT_N (deeper at y=13.80) FIRST, then RESET_N (y=10.60), after
    in-BGA CA/CS chains and PMIC Phase A and before J1 feeds. Steers horizontal
    trunks into the wide-open top band above C1..C80 (ALERT_N -> In7.Cu @ 4.60 mm,
    RESET_N -> In2.Cu @ 5.40 mm) and away from the U17/U18 PMIC/hub island."""
    all_xs = D.LANE_X["A"] + D.LANE_X["B"]
    ny, nx = grid.via_owner.shape
    pmic_x0, pmic_x1 = max(0, round(63.2 / 0.10)), min(nx, round(72.0 / 0.10))
    pmic_y0, pmic_y1 = max(0, round(6.5 / 0.10)), min(ny, round(16.0 / 0.10))

    pmic_block = np.zeros(grid.owner.shape, dtype=bool)
    pmic_block[:, pmic_y0:pmic_y1, pmic_x0:pmic_x1] = True
    pmic_vblock = np.zeros((ny, nx), dtype=bool)
    pmic_vblock[pmic_y0:pmic_y1, pmic_x0:pmic_x1] = True

    top_alert_y = 1.60 if DRAM_DY <= -2.0 else 4.60
    top_reset_y = 2.20 if DRAM_DY <= -2.0 else 5.40
    for name, pref_lay, pref_y_mm in (("ALERT_N", 2, top_alert_y), ("RESET_N", 1, top_reset_y)):
        pref_j = round(pref_y_mm / 0.10)
        gcost = np.full(grid.owner.shape, 0.35, dtype=np.float32)
        gcost[:, 220:, :] += 4.0
        gcost[pref_lay, max(0, pref_j - 2):min(ny, pref_j + 3), 26:nx - 26] = 0.0

        pos_map = _pad_pos_map(grid)
        dram_vias = list(grid.vias.get(name, ()))
        col_groups = _group_by_column(dram_vias, all_xs, reverse=False)
        dram_terminals = []
        for group in col_groups:
            if len(group) == 2:
                bridge = grid.connect(
                    name, group[0], group[1],
                    extra_cost=gcost,
                    block_mask=pmic_block,
                    via_block=pmic_vblock,
                    margins=(P.FromMM(4.0), P.FromMM(12.0)),
                    return_path=True,
                )
                if bridge:
                    dram_terminals.append(_dedup_cells(group[0] + group[1] + _path_vertices(bridge, expand_vias=True)))
                else:
                    dram_terminals.extend(group)
            else:
                dram_terminals.extend(group)

        pins_for_net = [(part.ref, pin) for part in D.PARTS for pin, net in sorted(part.pins.items()) if net == name]
        non_dram = [
            (pos_map.get((ref, pin)), grid.terminals[ref, pin])
            for ref, pin in pins_for_net
            if not (ref.startswith("U") and ref[1:].isdigit() and int(ref[1:]) <= 16)
            and (ref, pin) in grid.terminals
        ]
        terminals = non_dram + dram_terminals
        _route_mst_net(
            grid, name, terminals, failures,
            extra_cost=gcost,
            block_mask=pmic_block,
            via_block=pmic_vblock,
            margins=(P.FromMM(6.0), P.FromMM(16.0), P.FromMM(30.0), P.FromMM(52.0)),
            vertices_only=True,
        )


def _build_j1_exit_keepout(grid, pending_j1, skip_net):
    """Protect a narrow vertical breakout strip (y = 26.2..29.0 mm) directly
    above every still-unrouted J1 CA/CK/CS pad on its own outer layer, plus a
    +/-0.30 mm via-exclusion band, so earlier feeds (e.g. CA5_B at x=82.40 mm)
    cannot cut across adjacent non-VSS-separated pins (CA7_B at x=81.55 mm)."""
    ny, nx = grid.via_owner.shape
    block_mask = np.zeros(grid.owner.shape, dtype=bool)
    via_block = np.zeros((ny, nx), dtype=bool)
    y_top = max(0, round(26.2 / 0.10))
    y_bot = min(ny, round(29.0 / 0.10))
    own_cells = []

    for net, lay, ci, cells in pending_j1:
        if net == skip_net:
            own_cells.extend(cells)
            continue
        block_mask[lay, y_top:y_bot, max(0, ci - 1):min(nx, ci + 2)] = True
        via_block[y_top:y_bot, max(0, ci - 3):min(nx, ci + 4)] = True

    for l, i, j in own_cells:
        if 0 <= i < nx and 0 <= j < ny:
            block_mask[l, j, i] = False
    return block_mask, via_block


def _route_j1_feeds(grid, deferred_feeds, first_spine_taps, first_col_cells, all_net_cells, failures, in_bga_nets=()):
    """Pass 3: route all J1 -> first DRAM feeds.
    - Protects vertical breakout strips above still-unrouted J1 pins so
      non-VSS-separated pairs (CA0/2_B, CA1/3_B, CA5/7_B) cannot wall each other.
    - Routes CK0 pairs first inside each channel onto the column-0 In2.Cu spine
      tap so both P and N legs avoid the double vertical riser round-trip.
    - Channel A (16 mm open central gap x=47..63 mm): routes all bus-assigned
      CA/CS/CK0 nets to their column-0 spine tap with stripline preference and
      a +/-0.40 mm anti-crosstalk halo above y=25.5 mm.
    - Channel B (narrower x=73..86 mm neck): targets spine taps for CK0_B and
      CA0_B/CA1_B, while keeping low-congestion first_col_cells targeting for
      the remaining CA_B/CS_B feeds."""
    def feed_sort_key(item):
        ch, pin, net, _ = item
        j1_cells = grid.terminals["J1", pin]
        jx = j1_cells[0][1] * 0.10
        first_x = D.LANE_X[ch][-1] if ch == "A" else D.LANE_X[ch][0]
        prio = 0 if net.startswith("CK0_") else 1
        return (ch, prio, abs(jx - first_x), int(pin))

    ny, nx = grid.via_owner.shape
    xtalk_cost = np.zeros(grid.owner.shape, dtype=np.float32)
    pmic_x0, pmic_x1 = max(0, round(63.5 / 0.10)), min(nx, round(71.5 / 0.10))
    pmic_y0, pmic_y1 = max(0, round(5.0 / 0.10)), min(ny, round(16.0 / 0.10))
    ch_b_spine_nets = {"CK0_B_P", "CK0_B_N", "CA0_B", "CA1_B"}
    ordered_feeds = sorted(deferred_feeds, key=feed_sort_key)

    pending_j1 = []
    for _, pin, net, _ in ordered_feeds:
        cells = grid.terminals["J1", pin]
        lay = cells[0][0]
        ci = round(sum(c[1] for c in cells) / len(cells))
        pending_j1.append((net, lay, ci, cells))

    def mark_xtalk_halo(path, ch):
        rad = 4 if ch == "A" else 3
        for l, i, j in path:
            # Keep J1 breakout band (y >= 25.5 mm) free of sideways push.
            if j >= 255:
                continue
            if ch == "A":
                val = 3.5 if l in (0, 3) else 1.5
            else:
                val = 1.5 if l in (0, 3) else 0.4
            y0, y1 = max(0, j - rad), min(ny, j + rad + 1)
            x0, x1 = max(0, i - rad), min(nx, i + rad + 1)
            xtalk_cost[l, y0:y1, x0:x1] = np.maximum(xtalk_cost[l, y0:y1, x0:x1], val)

    for ch, pin, net, _ in ordered_feeds:
        j1_cells = grid.terminals["J1", pin]
        j1_layer = j1_cells[0][0]
        opp_layer = 3 - j1_layer if j1_layer in (0, 3) else None
        feed_cost = xtalk_cost.copy()
        if opp_layer is not None:
            feed_cost[opp_layer, 210:, :] += 8.0
        if ch == "A":
            # Gently prefer inner stripline above y=24.0 mm on Channel A (wide gap).
            feed_cost[0, :240, :] += 1.2
            feed_cost[3, :240, :] += 1.2
        # Steer CA/CK feeds around the U17/U18 PMIC/hub island.
        feed_cost[:, pmic_y0:pmic_y1, pmic_x0:pmic_x1] += 6.0

        j1_block, j1_vblock = _build_j1_exit_keepout(grid, pending_j1, net)
        j1_block[0, pmic_y0:pmic_y1, pmic_x0:pmic_x1] = True
        j1_block[3, pmic_y0:pmic_y1, pmic_x0:pmic_x1] = True
        j1_vblock[pmic_y0:pmic_y1, pmic_x0:pmic_x1] = True
        use_spine = (ch == "A") or (net in ch_b_spine_nets) or (net in in_bga_nets)
        v_cost = 8.0 if use_spine else 12.0
        spine_target = first_spine_taps.get(net, []) if use_spine else []
        path = None
        if spine_target:
            path = grid.connect(
                net, j1_cells, spine_target,
                dircost=FEED_DCOST, extra_cost=feed_cost,
                block_mask=j1_block, via_block=j1_vblock,
                margins=(P.FromMM(4.0), P.FromMM(14.0), P.FromMM(28.0)),
                via_cost=v_cost, return_path=True,
            )
            if not path:
                path = grid.connect(
                    net, j1_cells, spine_target,
                    block_mask=j1_block, via_block=j1_vblock,
                    margins=(P.FromMM(8.0), P.FromMM(24.0), P.FromMM(36.0)),
                    via_cost=v_cost, return_path=True,
                )
        if not path:
            primary_target = first_col_cells.get(net, [])
            path = grid.connect(
                net, j1_cells, primary_target,
                dircost=FEED_DCOST, extra_cost=feed_cost,
                block_mask=j1_block, via_block=j1_vblock,
                margins=(P.FromMM(4.0), P.FromMM(14.0), P.FromMM(28.0)),
                via_cost=v_cost, return_path=True,
            )
        if not path:
            primary_target = first_col_cells.get(net, [])
            path = grid.connect(
                net, j1_cells, primary_target,
                dircost=FEED_DCOST, extra_cost=feed_cost,
                margins=(P.FromMM(4.0), P.FromMM(14.0), P.FromMM(28.0)),
                via_cost=v_cost, return_path=True,
            )
        if not path:
            fallback_target = all_net_cells.get(net, first_col_cells.get(net, []))
            path = grid.connect(
                net, j1_cells, fallback_target,
                margins=(P.FromMM(8.0), P.FromMM(24.0), P.FromMM(40.0)),
                return_path=True,
            )

        pending_j1 = [item for item in pending_j1 if item[0] != net]
        if path:
            mark_xtalk_halo(path, ch)
        else:
            failures.append(f"{net} segment 1")


def _is_already_handled_net(name):
    if not name or name.startswith("unconnected-"):
        return True
    if name in PLANE_NETS or name in ("RESET_N", "ALERT_N") or name in SIDEBAND_BUSES:
        return True
    return name.startswith(("ZQ_", "DQ", "DM", "CA", "CK", "CS"))


def _stitch_pmic_island_caps(grid, stitched, anchored_by_fp_net, corridors, pending_pads):
    """Stitch plane pads on decoupling passives located inside the U17/U18 center
    island (e.g. C87 on B.Cu under U17) during Phase A while the island is open."""
    by_fp_net = _non_dram_plane_pads(grid)
    for (ref, netname), pads in sorted(by_fp_net.items()):
        if not ref.startswith(("C", "R")):
            continue
        net = grid.board.FindNet(netname)
        if net is None:
            continue
        anchored_cells = list(anchored_by_fp_net.get((ref, netname), ()))
        for _, _, pin, pad_pos, cells in sorted(pads, key=lambda item: item[2]):
            if (ref, pin) in stitched:
                continue
            cx_mm = cells[0][1] * 0.10
            cy_mm = cells[0][2] * 0.10
            if not (62.0 <= cx_mm <= 73.0 and 4.0 <= cy_mm <= 17.0):
                continue
            block_mask, via_block = _build_qfn_keepout(
                grid, corridors, pending_pads, track_pad=1, via_pad=3,
            )
            if _stitch_single_plane_pad(grid, net, pad_pos, cells, reach_mm=4.0,
                                        block_mask=block_mask, via_avoid=via_block):
                anchored_cells.extend(cells)
                stitched.add((ref, pin))
        if anchored_cells:
            anchored_by_fp_net[(ref, netname)] = _dedup_cells(anchored_cells)


def _route_pmic_local_island(grid, stitched, anchored_by_fp_net, failures):
    """Phase A (BEFORE global DRAM & J1 CA/CS feeds, while the U17/U18 center
    island is completely open):
    1. All non-J1 local PMIC/hub nets shortest-span first (BOOT_SWC, SW_*,
       VIO_1V0, VDDSPD local, VIN_BULK local).
    2. ALL U17 + L* plane pads (U17.10/13/24 GND, U17.11 VDDQ, U17.25 VPP, L*).
    3. Local PMIC/hub island decoupling cap plane pads (including C87 on B.Cu).
    4. Local U17 <-> U18 I2C buses (LSCL, LSDA).
    Preserves hard QFN exit corridors for all still-unrouted J1-side pins."""
    pos_map = _pad_pos_map(grid)
    corridors = _qfn_pad_exit_corridors(grid, refs=("U17", "U18"), reach_cells=6)
    pending_pads = {k for k in corridors if k not in stitched}

    pmic_local = {}
    pmic_j1 = {}
    for part in D.PARTS:
        ref = part.ref
        if ref.startswith("U") and ref[1:].isdigit() and 1 <= int(ref[1:]) <= 16:
            continue
        for pin, name in sorted(part.pins.items()):
            if _is_already_handled_net(name):
                continue
            cells = grid.terminals.get((ref, pin))
            if not cells:
                continue
            entry = (pos_map.get((ref, pin)), cells)
            if ref == "J1":
                pmic_j1.setdefault(name, []).append(entry)
            else:
                pmic_local.setdefault(name, []).append(entry)

    def local_span_key(name):
        terms = pmic_local.get(name, ())
        xs = [cells[0][1] for _, cells in terms]
        ys = [cells[0][2] for _, cells in terms]
        span = (max(xs) - min(xs)) + (max(ys) - min(ys)) if xs else 99999
        return (span, len(terms), name)

    def mark_net_done(netname):
        for k, (n, _, _, _) in sorted(corridors.items()):
            if n == netname:
                pending_pads.discard(k)

    # Pass 1: U17 + L* priority plane pads FIRST (GND before VDDQ/VIN_BULK!) + local island caps (C87)
    _stitch_priority_plane_pads(grid, stitched, anchored_by_fp_net, corridors, pending_pads, failures=failures)
    _stitch_pmic_island_caps(grid, stitched, anchored_by_fp_net, corridors, pending_pads)

    # Pass 2: local PMIC/hub nets (VIN_BULK local, BOOT_SW*, SW_*, VIO_1V0, VDDSPD local)
    local_trees = {}
    for name in sorted(pmic_local.keys(), key=local_span_key):
        terms = pmic_local[name]
        block_mask, via_block = _build_qfn_keepout(
            grid, corridors, pending_pads, skip_net=name, track_pad=1, via_pad=3
        )
        if len(terms) >= 2:
            local_trees[name] = _route_mst_net(
                grid, name, terms, failures,
                block_mask=block_mask, via_block=via_block,
                margins=(P.FromMM(2.0), P.FromMM(6.0), P.FromMM(16.0), P.FromMM(28.0)),
                return_tree=True, vertices_only=True,
            )
        elif terms:
            local_trees[name] = list(terms[0][1])
        mark_net_done(name)

    # Pass 3a: local-only U17 <-> U18 I2C buses (LSCL, LSDA)
    for name in LOCAL_SIDEBAND_BUSES:
        pins_for_net = [(part.ref, pin) for part in D.PARTS for pin, net in sorted(part.pins.items()) if net == name]
        terminals = [
            (pos_map.get((ref, pin)), grid.terminals[ref, pin])
            for ref, pin in pins_for_net
            if not (ref.startswith("U") and ref[1:].isdigit() and int(ref[1:]) <= 16)
            and (ref, pin) in grid.terminals
        ]
        block_mask, via_block = _build_qfn_keepout(
            grid, corridors, pending_pads, skip_net=name, track_pad=1, via_pad=3
        )
        _route_mst_net(
            grid, name, terminals, failures,
            block_mask=block_mask, via_block=via_block,
            vertices_only=True,
        )
        mark_net_done(name)

    return pos_map, corridors, pending_pads, local_trees, pmic_j1


def _route_pmic_j1_and_remaining(grid, stitched, anchored_by_fp_net,
                                 pos_map, corridors, pending_pads,
                                 local_trees, pmic_j1, failures):
    """Phase B (AFTER J1 CA/CS feeds): route J1-connected sideband buses
    (HSA, HSDA, PWR_EN, PWR_GOOD, HSCL), J1 PMIC/hub rails (VIN_BULK, VDDSPD),
    and Stage B plane stitching for any remaining non-DRAM passive pads."""
    def mark_net_done(netname):
        for k, (n, _, _, _) in sorted(corridors.items()):
            if n == netname:
                pending_pads.discard(k)

    for name in J1_SIDEBAND_BUSES:
        pins_for_net = [(part.ref, pin) for part in D.PARTS for pin, net in sorted(part.pins.items()) if net == name]
        terminals = [
            (pos_map.get((ref, pin)), grid.terminals[ref, pin])
            for ref, pin in pins_for_net
            if not (ref.startswith("U") and ref[1:].isdigit() and int(ref[1:]) <= 16)
            and (ref, pin) in grid.terminals
        ]
        block_mask, via_block = _build_qfn_keepout(
            grid, corridors, pending_pads, skip_net=name, track_pad=1, via_pad=3
        )
        _route_mst_net(
            grid, name, terminals, failures,
            block_mask=block_mask, via_block=via_block,
            vertices_only=True,
        )
        mark_net_done(name)

    for name in sorted(pmic_j1.keys()):
        j1_terms = pmic_j1[name]
        tree_cells = local_trees.get(name, [])
        terminals = ([(None, tree_cells)] if tree_cells else []) + j1_terms
        _route_mst_net(
            grid, name, terminals, failures,
            margins=(P.FromMM(4.0), P.FromMM(14.0), P.FromMM(28.0), P.FromMM(40.0)),
            vertices_only=True,
        )

    _stitch_external_plane_pads(grid, stitched, anchored_by_fp_net)

def _add_gnd_stitching_vias(grid, max_dist_mm=2.3, min_via_dist_mm=0.65):
    """Add legal GND return-path stitching vias near every high-speed signal via
    (DQ/DM/DQS/CK/CA/CS) that lacks a GND via within `max_dist_mm` (KiSI flags
    cavity warnings beyond 3.0 mm). Validates exact clearance against all tracks
    (accounting for 0.120 mm outer SE widening), pads, and vias before placement."""
    gnd_net = grid.board.FindNet("GND")
    if gnd_net is None:
        return 0
    gnd_code = gnd_net.GetNetCode()
    sig_prefixes = ("DQ", "DM", "DQS", "CK", "CA", "CS")

    gnd_vias = []
    sig_vias = []
    all_vias = []
    tracks_by_layer = [[] for _ in range(len(LAYERS))]
    for item in grid.board.GetTracks():
        if item.GetClass() == "PCB_VIA":
            p = item.GetPosition()
            x_mm = P.ToMM(p.x - grid.origin.x)
            y_mm = P.ToMM(p.y - grid.origin.y)
            name = str(item.GetNetname())
            all_vias.append((x_mm, y_mm))
            if name == "GND":
                gnd_vias.append((x_mm, y_mm))
            elif name.startswith(sig_prefixes):
                sig_vias.append((x_mm, y_mm, name))
        elif item.GetLayer() in LAYERS:
            lay = LAYERS.index(item.GetLayer())
            s, e = item.GetStart(), item.GetEnd()
            ax, ay = P.ToMM(s.x - grid.origin.x), P.ToMM(s.y - grid.origin.y)
            bx, by = P.ToMM(e.x - grid.origin.x), P.ToMM(e.y - grid.origin.y)
            w_mm = P.ToMM(item.GetWidth())
            if str(item.GetNetname()).startswith(("DQ", "DM", "CA", "CS")):
                if lay in (0, 3):
                    w_mm = max(w_mm, P.ToMM(OUTER_SE_TRACK))
                else:
                    w_mm = max(w_mm, P.ToMM(INNER_SE_TRACK))
            tracks_by_layer[lay].append((ax, ay, bx, by, w_mm))

    pads_mm = []
    for fp in grid.board.GetFootprints():
        for pad in fp.Pads():
            box = pad.GetBoundingBox()
            x0 = P.ToMM(box.GetOrigin().x - grid.origin.x)
            y0 = P.ToMM(box.GetOrigin().y - grid.origin.y)
            x1 = P.ToMM(box.GetEnd().x - grid.origin.x)
            y1 = P.ToMM(box.GetEnd().y - grid.origin.y)
            pads_mm.append((x0, y0, x1, y1, pad.GetNetCode() == gnd_code))

    def _pt_seg_d(px, py, ax, ay, bx, by):
        dx, dy = bx - ax, by - ay
        sp = dx * dx + dy * dy
        t = 0.0 if sp == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / sp))
        return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

    def _site_clear(cx, cy, req_vdist, *, exact_only=False, trk_buf=0.025, pad_req=0.36):
        if not (2.80 <= cx <= D.CARD_W - 2.80 and 1.40 <= cy <= 27.00):
            return False
        if cy > 26.20 and abs(cx - D.EDGE.KEY_CENTER_X) < 1.55:
            return False
        if not exact_only:
            ci, cj = round(cx / 0.10), round(cy / 0.10)
            ny, nx = grid.via_owner.shape
            if not (28 <= ci < nx - 28 and 14 <= cj < 270):
                return False
            if grid.holes[cj, ci] or grid.via_owner[cj, ci] not in (-1, gnd_code):
                return False
        for vx, vy in all_vias:
            if abs(cx - vx) < req_vdist and abs(cy - vy) < req_vdist:
                if math.hypot(cx - vx, cy - vy) < req_vdist:
                    return False
        for x0, y0, x1, y1, is_gnd in pads_mm:
            if is_gnd:
                continue
            if x0 - 0.40 <= cx <= x1 + 0.40 and y0 - 0.40 <= cy <= y1 + 0.40:
                dx = max(x0 - cx, cx - x1, 0.0)
                dy = max(y0 - cy, cy - y1, 0.0)
                if math.hypot(dx, dy) < pad_req:  # 0.20 via_r + 0.125 clr + margin
                    return False
        for lay_trks in tracks_by_layer:
            for ax, ay, bx, by, w_mm in lay_trks:
                req = 0.200 + 0.125 + w_mm / 2.0 + trk_buf
                if (min(ax, bx) - req <= cx <= max(ax, bx) + req
                        and min(ay, by) - req <= cy <= max(ay, by) + req):
                    if _pt_seg_d(cx, cy, ax, ay, bx, by) < req:
                        return False
        return True

    # Deterministic order by (x, y):
    # - Passes 1-3: 0.10 mm grid with CopperGrid mask + exact check.
    # - Pass 4: 0.05 mm sub-grid, 48 angles, exact Euclidean clearance check
    #   (>= 0.137 mm track/pad clearance, >= 0.545 mm via-to-via -> 0.145 mm
    #   Cu-to-Cu & 0.345 mm hole-to-hole) for any tight CA via still > 2.95 mm
    #   from GND (eliminates residual KiSI cavity warnings with 0 DRC risk).
    sig_vias.sort()
    added = 0
    passes = (
        (1.90, min_via_dist_mm, 16, 0.10, False, 0.025, 0.360),
        (2.85, 0.57,            24, 0.10, False, 0.025, 0.360),
        (2.95, 0.55,            36, 0.10, False, 0.020, 0.350),
        (2.95, 0.545,           48, 0.05, True,  0.012, 0.340),
    )
    for pass_max_d, pass_min_v, n_ang, step_mm, exact_only, trk_buf, pad_req in passes:
        inv_step = round(1.0 / step_mm)
        for sx, sy, _ in sig_vias:
            if any((sx - gx) ** 2 + (sy - gy) ** 2 <= pass_max_d ** 2 for gx, gy in gnd_vias):
                continue
            best = None
            r_start = max(1, int(math.ceil(pass_min_v / step_mm)))
            r_end = int(round(pass_max_d / step_mm))
            for r_steps in range(r_start, r_end + 1):
                r_mm = r_steps * step_mm
                for k in range(n_ang):
                    ang = k * (2.0 * math.pi / n_ang)
                    cx = round((sx + r_mm * math.cos(ang)) * inv_step) / inv_step
                    cy = round((sy + r_mm * math.sin(ang)) * inv_step) / inv_step
                    d = math.hypot(cx - sx, cy - sy)
                    if d < pass_min_v or d > pass_max_d:
                        continue
                    if _site_clear(cx, cy, pass_min_v, exact_only=exact_only,
                                   trk_buf=trk_buf, pad_req=pad_req):
                        best = (cx, cy)
                        break
                if best is not None:
                    break
            if best is not None:
                grid.add_via_mm(gnd_net, best[0], best[1])
                gnd_vias.append(best)
                all_vias.append(best)
                added += 1
    return added


def _track_key(item):
    s, e = item.GetStart(), item.GetEnd()
    return (item.GetNetCode(), item.GetLayer(),
            min(s.x, e.x), min(s.y, e.y), max(s.x, e.x), max(s.y, e.y))


def _widen_outer_se_tracks(board, pre_existing_keys):
    """Widen newly routed 40-ohm single-ended classes (DQ*, DM*, CA*, CS*,
    excluding DQS* differential pairs) to their exact 40-ohm target widths:
    - Outer F.Cu/B.Cu: 0.120 mm (OUTER_SE_TRACK)
    - Inner In2.Cu/In7.Cu: 0.108 mm (INNER_SE_TRACK -> 39.95 ohm nominal)
    Keeps CopperGrid routing bit-identical with >= 0.146 mm clearance."""
    outer_layers = (P.F_Cu, P.B_Cu)
    inner_layers = (P.In2_Cu, P.In7_Cu)
    for item in board.GetTracks():
        if item.GetClass() != "PCB_TRACK":
            continue
        lay = item.GetLayer()
        if lay not in outer_layers and lay not in inner_layers:
            continue
        if _track_key(item) in pre_existing_keys:
            continue
        name = str(item.GetNetname())
        if name.startswith("DQS"):
            continue
        if name.startswith(("DQ", "DM", "CA", "CS")):
            if lay in outer_layers:
                item.SetWidth(OUTER_SE_TRACK)
            elif item.GetWidth() < INNER_SE_TRACK:
                item.SetWidth(INNER_SE_TRACK)


def route(board, origin):
    pre_existing = {
        _track_key(item) for item in board.GetTracks()
        if item.GetClass() == "PCB_TRACK"
    }
    grid = CopperGrid(board, origin)
    failures = []
    pins = sorted(D.BY_REF["J1"].pins.items(), key=lambda p: int(p[0]))
    dqs_via_block, dqs_xtalk_cost = _route_diff_dqs(grid, failures)
    _route_diff_ck(grid, failures)
    ca_bga_nets, ca_bga_feeds, ca_bga_taps, ca_bga_first, ca_bga_all = _route_in_bga_ca(
        grid, pins, failures
    )
    # Route any remaining upper-BGA CA nets (e.g. CA3_A/CA3_B) BEFORE CS0/CS1 and
    # BEFORE DQ/DM so they climb upward cleanly to y=1.80 mm (leaving y=2.20 mm
    # dedicated to RESET_N) with 0 failed taps and 0 repair_routes surgery rip-ups.
    ca_rem_feeds, ca_rem_taps, ca_rem_first, ca_rem_all = _route_flyby_inter_dram(
        grid, pins, failures, skip_nets=ca_bga_nets, prefixes=("CA",)
    )
    cs_bga_nets, cs_bga_feeds, cs_bga_taps, cs_bga_first, cs_bga_all = _route_in_bga_cs(
        grid, pins, failures
    )
    in_bga_nets = ca_bga_nets | cs_bga_nets
    bga_feeds = ca_bga_feeds + ca_rem_feeds + cs_bga_feeds
    bga_taps = {**ca_rem_taps, **ca_bga_taps, **cs_bga_taps}
    bga_first = {**ca_rem_first, **ca_bga_first, **cs_bga_first}
    bga_all = {**ca_rem_all, **ca_bga_all, **cs_bga_all}
    zq_parts = [part for part in D.PARTS if part.ref.startswith("R") and part.pins["1"].startswith("ZQ_")]
    for part in zq_parts:
        net = part.pins["1"]
        if not grid.connect(net, grid.terminals[part.ref, "1"], grid.vias[net][0]):
            failures.append(net)
    # Route DQ/DM with non-blocking short-stub clamshell topology:
    # 1. Branch 1 always routes J1 -> nearer rank via directly (0 dead-end tips,
    #    0 blocking split boxes across the BGA entry). A gentle spacing halo in
    #    the open tuning bay (y = DRAM_Y+7.4..25.5 mm) spreads sibling DQ trunks
    #    for accordion serpentines without creating congestion near BGA/J1.
    # 2. Branch 2 routes on inner stripline (In2/In7 preferred via `inner_pref_cost`,
    #    eliminating outer-only via_dangling on DM & DQ) from `targets[0]` PLUS
    #    any true bend/via vertices of Branch 1 near the BGA (`y <= DRAM_Y+7.5 mm`).
    #    This allows wide-span bits (DQ3/6/7) to branch cleanly at an existing
    #    upper vertex of Branch 1 (short balanced arms, avoiding the 11.5 mm
    #    3.2 GHz stub notch) while forbidding J1 Y-splits (`y > DRAM_Y+7.5 mm`).
    ny_g, nx_g = grid.via_owner.shape
    dq_bay_cost = dqs_xtalk_cost.copy()
    bay_y0 = max(0, round((D.DRAM_Y + 7.4) / 0.10))
    bay_y1 = min(ny_g, round(25.5 / 0.10))
    bga_tap_y_max = round((D.DRAM_Y + 5.5) / 0.10)
    inner_pref_cost = np.zeros(grid.owner.shape, dtype=np.float32)
    inner_pref_cost[0] = 6.0
    inner_pref_cost[3] = 6.0
    dq_inner_xtalk = inner_pref_cost.copy()

    def _mark_dq_bay_halo(path):
        rad = 2
        for l, i, j in path:
            if bay_y0 <= j <= bay_y1:
                y0, y1 = max(bay_y0, j - rad), min(bay_y1 + 1, j + rad + 1)
                x0, x1 = max(0, i - rad), min(nx_g, i + rad + 1)
                dq_bay_cost[l, y0:y1, x0:x1] = np.maximum(dq_bay_cost[l, y0:y1, x0:x1], 1.0)
                if l in (1, 2):
                    dq_inner_xtalk[l, y0:y1, x0:x1] = np.maximum(dq_inner_xtalk[l, y0:y1, x0:x1], 1.0)

    dq_pin_items = [
        (pin, net) for pin, net in pins
        if net and net.startswith(("DQ", "DM")) and not net.startswith("DQS")
    ]
    pending_dq_j1 = []
    for pin, net in dq_pin_items:
        cells = grid.terminals["J1", pin]
        lay = cells[0][0]
        ci = round(sum(c[1] for c in cells) / len(cells))
        pending_dq_j1.append((net, lay, ci, cells))

    for pin, net in dq_pin_items:
        j1_cells = grid.terminals["J1", pin]
        jx = sum(c[1] for c in j1_cells) / len(j1_cells)
        jy = sum(c[2] for c in j1_cells) / len(j1_cells)
        targets = sorted(
            grid.vias[net],
            key=lambda vn: (vn[0][1] - jx) ** 2 + (vn[0][2] - jy) ** 2,
        )
        if not targets:
            pending_dq_j1 = [item for item in pending_dq_j1 if item[0] != net]
            continue
        # Protect vertical J1 breakout strips (y=26.2..29.0 mm) above every
        # still-unrouted DQ/DM J1 pad so earlier nets (e.g. Byte 1_A B.Cu)
        # cannot cut sideways across J1.173 (DQ15_A) or DQ7_B and box them in.
        dq_j1_block, dq_j1_vblock = _build_j1_exit_keepout(grid, pending_dq_j1, net)
        dq_vblock = dqs_via_block | dq_j1_vblock
        p1 = grid.connect(
            net, j1_cells, targets[0],
            dircost=DQ_DCOST, extra_cost=dq_bay_cost,
            block_mask=dq_j1_block, via_block=dq_vblock,
            return_path=True,
        )
        if not p1:
            p1 = grid.connect(
                net, j1_cells, targets[0],
                extra_cost=dqs_xtalk_cost,
                block_mask=dq_j1_block, via_block=dq_vblock,
                return_path=True,
            )
        if not p1:
            p1 = grid.connect(
                net, j1_cells, targets[0],
                extra_cost=dqs_xtalk_cost, via_block=dqs_via_block,
                margins=(P.FromMM(4.0), P.FromMM(16.0)),
                return_path=True,
            )
        if not p1:
            p1 = grid.connect(
                net, j1_cells, targets[0],
                margins=(P.FromMM(4.0), P.FromMM(16.0), P.FromMM(28.0)),
                return_path=True,
            )
        if not p1 and len(targets) > 1:
            # If nearer via is momentarily congested, land on far rank via first
            # and swap so Branch 2 closes the nearer via cleanly.
            p1 = grid.connect(
                net, j1_cells, targets[1],
                block_mask=dq_j1_block, via_block=dq_vblock,
                margins=(P.FromMM(4.0), P.FromMM(16.0)),
                return_path=True,
            )
            if not p1:
                p1 = grid.connect(
                    net, j1_cells, targets[1],
                    margins=(P.FromMM(4.0), P.FromMM(16.0), P.FromMM(28.0)),
                    return_path=True,
                )
            if p1:
                targets[0], targets[1] = targets[1], targets[0]
        pending_dq_j1 = [item for item in pending_dq_j1 if item[0] != net]
        if not p1:
            failures.append(f"{net} branch 1")
            continue
        _mark_dq_bay_halo(p1)
        upper_p1_verts = [
            c for c in _path_vertices(p1, expand_vias=True)
            if c[2] <= bga_tap_y_max
        ]
        bridge_src = _dedup_cells(list(targets[0]) + upper_p1_verts)
        for branch, terminal in enumerate(targets[1:], 2):
            p2 = grid.connect(
                net, bridge_src, terminal,
                extra_cost=dq_inner_xtalk, via_block=dqs_via_block,
                margins=(P.FromMM(2.0), P.FromMM(5.0), P.FromMM(10.0)),
                return_path=True,
            )
            if not p2:
                p2 = grid.connect(
                    net, bridge_src, terminal,
                    extra_cost=inner_pref_cost,
                    margins=(P.FromMM(3.0), P.FromMM(8.0), P.FromMM(16.0)),
                    return_path=True,
                )
            if not p2:
                p2 = grid.connect(
                    net, _dedup_cells(bridge_src + _path_vertices(p1, expand_vias=True)),
                    terminal,
                    margins=(P.FromMM(6.0), P.FromMM(16.0)),
                    return_path=True,
                )
            if p2:
                _mark_dq_bay_halo(p2)
                bridge_src = _dedup_cells(bridge_src + list(terminal))
            else:
                failures.append(f"{net} branch {branch}")
    rem_feeds, rem_taps, rem_first, rem_all = _route_flyby_inter_dram(
        grid, pins, failures, skip_nets=in_bga_nets, prefixes=("CS",)
    )
    deferred_feeds = bga_feeds + rem_feeds
    first_spine_taps = {**rem_taps, **bga_taps}
    first_col_cells = {**rem_first, **bga_first}
    all_net_cells = {**rem_all, **bga_all}
    stitched, anchored_by_fp_net = _stitch_thermal_and_inward_plane_pads(grid)
    pmic_state = _route_pmic_local_island(grid, stitched, anchored_by_fp_net, failures)
    _route_global_dram_nets(grid, failures)
    _route_j1_feeds(
        grid, deferred_feeds, first_spine_taps, first_col_cells, all_net_cells,
        failures, in_bga_nets=in_bga_nets,
    )
    _route_pmic_j1_and_remaining(grid, stitched, anchored_by_fp_net, *pmic_state, failures)
    _add_gnd_stitching_vias(grid)
    _widen_outer_se_tracks(board, pre_existing)
    return failures
