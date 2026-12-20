"""Close the remaining opens of the DDR5 UDIMM 64 GB board (board in -> board out).

Passes:
1. Reconnect the disconnected copper components of every signal and power net
   with a fine 0.05 mm grid A* over the four routing layers (F, In2, In7, B).
2. Trim vias that still carry copper on at most one layer after the repair
   (leftover escape sites), same policy as the 16 GB cleanup.

Own-net copper is an allowed corridor, so existing routes are never ripped up;
foreign copper blocks. Fly-by order is preserved because each CA/CK segment is
connected between its own two endpoint groups.
"""

import argparse
import atexit
import math
import os
import shutil
import subprocess
import tempfile
from collections import defaultdict

_TEMP_DIRS = []


def _cleanup_temp_dirs():
    while _TEMP_DIRS:
        path = _TEMP_DIRS.pop()
        shutil.rmtree(path, ignore_errors=True)


atexit.register(_cleanup_temp_dirs)

import numpy as np
import pcbnew as P

import design as D
from ddrgen.astar_grid import astar

STEP_MM = 0.05
STEP = P.FromMM(STEP_MM)
TRACK = P.FromMM(0.10)
VIA = P.FromMM(0.40)
VIA_DRILL = P.FromMM(0.20)
CLEAR = P.FromMM(0.125)
VIA_COST = 24
LAYERS = (P.F_Cu, P.In2_Cu, P.In7_Cu, P.B_Cu)

_PROJECT_PRO_BYTES = None
_PROJECT_DRU_BYTES = None


def _init_project_rules(project_dir, stem):
    """Snapshot the authoritative .kicad_pro and .kicad_dru bytes so KiCad 10.0.9
    P.SaveBoard / P.LoadBoard on temporary checkpoints can never clobber rules."""
    global _PROJECT_PRO_BYTES, _PROJECT_DRU_BYTES
    import os
    pro_path = os.path.join(project_dir, f"{stem}.kicad_pro")
    dru_path = os.path.join(project_dir, f"{stem}.kicad_dru")
    _PROJECT_PRO_BYTES = open(pro_path, "rb").read() if os.path.exists(pro_path) else None
    _PROJECT_DRU_BYTES = open(dru_path, "rb").read() if os.path.exists(dru_path) else None


def _sync_project_sidecars(pcb_path):
    """Write the snapshotted .kicad_pro/.kicad_dru next to `pcb_path`."""
    if not pcb_path.endswith(".kicad_pcb"):
        return
    stem_path = pcb_path[:-len(".kicad_pcb")]
    if _PROJECT_PRO_BYTES is not None:
        with open(stem_path + ".kicad_pro", "wb") as f:
            f.write(_PROJECT_PRO_BYTES)
    if _PROJECT_DRU_BYTES is not None:
        with open(stem_path + ".kicad_dru", "wb") as f:
            f.write(_PROJECT_DRU_BYTES)


def _save_board(path, board):
    """Save `board` without letting KiCad 10.0.9 clobber the sibling .kicad_pro."""
    import os
    pro_path = path[:-len(".kicad_pcb")] + ".kicad_pro" if path.endswith(".kicad_pcb") else None
    existing_pro = None
    if _PROJECT_PRO_BYTES is None and pro_path and os.path.exists(pro_path):
        existing_pro = open(pro_path, "rb").read()
    try:
        P.SaveBoard(path, board, True)
    except TypeError:
        P.SaveBoard(path, board)
    if _PROJECT_PRO_BYTES is not None:
        _sync_project_sidecars(path)
    elif existing_pro is not None and pro_path:
        with open(pro_path, "wb") as f:
            f.write(existing_pro)


def _load_board(path):
    """Ensure `path` has the authoritative .kicad_pro/.kicad_dru sidecars before
    loading so KiCad 10.0.9 never synthesizes factory default rules."""
    _sync_project_sidecars(path)
    return P.LoadBoard(path)


class FineGrid:
    """CopperGrid clone with a parameterised pitch (route_signals.py stays as is)."""

    def __init__(self, board, origin):
        self.board = board
        self.origin = origin
        self.nx = math.ceil(D.CARD_W / STEP_MM) + 1
        self.ny = math.ceil(30.0 / STEP_MM) + 1
        self.owner = np.full((len(LAYERS), self.ny, self.nx), -1, dtype=np.int32)
        self.via_owner = np.full((self.ny, self.nx), -1, dtype=np.int32)
        self.holes = np.zeros((self.ny, self.nx), dtype=bool)
        self.terminals = {}
        self.vias = {}
        self.ends = defaultdict(list)
        self.copper = np.zeros((len(LAYERS), self.ny, self.nx), dtype=bool)
        self.via_site = np.zeros((self.ny, self.nx), dtype=np.int32)
        # dedup keys: rounds must not redraw copper that already exists
        self.track_keys = set()
        self.via_keys = set()
        for item in board.GetTracks():
            net = item.GetNetCode()
            if item.GetClass() == "PCB_VIA":
                p = item.GetPosition()
                self.via_keys.add((net, round((p.x - origin.x) / STEP),
                                  round((p.y - origin.y) / STEP)))
            elif item.GetLayer() in LAYERS:
                s, e = item.GetStart(), item.GetEnd()
                self.track_keys.add((net, LAYERS.index(item.GetLayer()),
                                    min(s.x, e.x), min(s.y, e.y),
                                    max(s.x, e.x), max(s.y, e.y)))
        self.y, self.x = np.mgrid[:self.ny, :self.nx] * STEP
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
        x1 = min(self.nx, math.ceil((max(ax, bx) + margin) / STEP) + 1)
        y1 = min(self.ny, math.ceil((max(ay, by) + margin) / STEP) + 1)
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
            # strict interior: a track drawn from a boundary cell would only
            # touch the pad at one point, which KiCad does not count as a joint
            inside = (gx > x0) & (gx < x1) & (gy > y0) & (gy < y1)
            dist = np.where(inside, -1, np.hypot(dx, dy))
        ys, xs = np.nonzero(dist < 0)
        self.terminals[ref, pad.GetNumber()] = [
            (layer, int(i + view[1].start), int(j + view[0].start))
            for layer in layers for j, i in zip(ys, xs)
        ]
        for layer in layers:
            self.copper[layer][view] |= dist <= 0
        for layer in layers:
            self.mark_copper(layer, n, view, dist)
            if n > 0:
                # pad copper stays legal even inside the card-edge exclusion
                self.owner[layer][view][dist <= 0] = n

    def mark_track(self, item):
        net = item.GetNetCode()
        if item.GetClass() == "PCB_VIA":
            ax, ay = self.xy(item.GetPosition())
            view = self.bounds(ax, ay, ax, ay, P.FromMM(0.7))
            distance = np.hypot(self.x[view] - ax, self.y[view] - ay)
            for layer in range(len(LAYERS)):
                self.mark_copper(layer, net, view, distance - VIA / 2)
                self.copper[layer][view] |= distance <= VIA / 2
            self.holes[view] |= distance < P.FromMM(0.55)
            self.via_site[round(ay / STEP), round(ax / STEP)] = net
            self.vias.setdefault(item.GetNetname(), []).append(
                [(layer, round(ax / STEP), round(ay / STEP)) for layer in range(len(LAYERS))])
            return
        if item.GetLayer() not in LAYERS:
            return
        layer = LAYERS.index(item.GetLayer())
        name = item.GetNetname()
        for ax, ay in (self.xy(item.GetStart()), self.xy(item.GetEnd())):
            self.ends[name].append((layer, round(ax / STEP), round(ay / STEP)))
        ax, ay = self.xy(item.GetStart())
        bx, by = self.xy(item.GetEnd())
        view = self.bounds(ax, ay, bx, by, P.FromMM(0.5))
        dx, dy = bx - ax, by - ay
        gx, gy = self.x[view], self.y[view]
        t = np.clip(((gx - ax) * dx + (gy - ay) * dy) / (dx * dx + dy * dy), 0, 1)
        dist = np.hypot(gx - (ax + t * dx), gy - (ay + t * dy)) - item.GetWidth() / 2
        self.mark_copper(layer, net, view, dist)
        self.copper[layer][view] |= dist <= 0

    def connect(self, name, tree, targets, lead_end=None,
                margins=(P.FromMM(2.0), P.FromMM(8.0), P.FromMM(20.0))):
        """Route the copper tree -> targets. `tree` is a list of (pos, cells)
        where pos = (x_nm, y_nm) is the exact DRC-flagged item position.
        `lead_end` = (x_nm, y_nm, layer) of the target item. Snap segments are
        drawn at both ends so every new track end coincides exactly with the
        existing copper endpoint: KiCad does not count collinear overlaps as
        a joint, only endpoint coincidence (and pads/vias)."""
        net = self.board.FindNet(name)
        code = net.GetNetCode()
        # sorted(): anchor cells come from sets, so plain iteration order
        # would vary with PYTHONHASHSEED and break rebuild determinism.
        starts = sorted(cell for _, cells in tree for cell in cells)
        if not starts or not targets:
            return False
        for margin in margins:
            pts = starts + targets
            view = self.bounds(min(i for _, i, _ in pts) * STEP, min(j for _, _, j in pts) * STEP,
                               max(i for _, i, _ in pts) * STEP, max(j for _, _, j in pts) * STEP, margin)
            owners = self.owner[(slice(None), *view)]
            allowed = (owners == -1) | (owners == code)
            via_owner = self.via_owner[view]
            # fresh sites outside the hole mask, or existing same-net via sites
            # (those vias are reused, not duplicated)
            same_net_via = self.via_site[view] == code
            via = ((~self.holes[view]) & (via_owner == -1)) | same_net_via
            sy, sx = view[0].start, view[1].start
            src = [p for p in starts if allowed[p[0], p[2] - sy, p[1] - sx]]
            dst = [p for p in targets if allowed[p[0], p[2] - sy, p[1] - sx]]
            if not src or not dst:
                continue
            path = astar(allowed, np.zeros(allowed.shape, np.float32), via,
                         np.full(via.shape, VIA_COST, np.float32),
                         [(1, 1, 1), (1, 1.4, 1.2), (1, 1.4, 1.2), (1, 1, 1)],
                         src, dst, sx, sy)
            if path:
                self._commit(net, path)
                for pos, cells in tree:
                    if pos and path[0] in cells:
                        self._snap(net, pos, path[0])
                        break
                if lead_end and (lead_end[2] is None or lead_end[2] == path[-1][0]):
                    self._snap(net, lead_end, path[-1])
                return True
        return False

    def connect_anchors(self, name, tree, target_anchors,
                        margins=(P.FromMM(2.0), P.FromMM(8.0), P.FromMM(20.0), P.FromMM(40.0))):
        """Connect any anchor in `tree` to any anchor in `target_anchors`.
        Both arguments are lists of `(pos, cells)` where `pos` is `(x_nm, y_nm, layer_or_None)`.
        Snaps cleanly to exact endpoints at both path ends."""
        net = self.board.FindNet(name)
        code = net.GetNetCode()
        start_map = {}
        for pos, cells in tree:
            for c in cells:
                if c not in start_map:
                    start_map[c] = pos
        target_map = {}
        for pos, cells in target_anchors:
            for c in cells:
                if c not in target_map:
                    target_map[c] = pos
        starts = sorted(start_map.keys())
        targets = sorted(target_map.keys())
        if not starts or not targets:
            return False
        for margin in margins:
            pts = starts + targets
            view = self.bounds(min(i for _, i, _ in pts) * STEP, min(j for _, _, j in pts) * STEP,
                               max(i for _, i, _ in pts) * STEP, max(j for _, _, j in pts) * STEP, margin)
            owners = self.owner[(slice(None), *view)]
            allowed = (owners == -1) | (owners == code)
            via_owner = self.via_owner[view]
            same_net_via = self.via_site[view] == code
            via = ((~self.holes[view]) & (via_owner == -1)) | same_net_via
            sy, sx = view[0].start, view[1].start
            src = [p for p in starts if allowed[p[0], p[2] - sy, p[1] - sx]]
            dst = [p for p in targets if allowed[p[0], p[2] - sy, p[1] - sx]]
            if not src or not dst:
                continue
            path = astar(allowed, np.zeros(allowed.shape, np.float32), via,
                         np.full(via.shape, VIA_COST, np.float32),
                         [(1, 1, 1), (1, 1.4, 1.2), (1, 1.4, 1.2), (1, 1, 1)],
                         src, dst, sx, sy)
            if path:
                self._commit(net, path)
                spos = start_map.get(path[0])
                if spos and (spos[2] is None or spos[2] == path[0][0]):
                    self._snap(net, spos, path[0])
                epos = target_map.get(path[-1])
                if epos and (epos[2] is None or epos[2] == path[-1][0]):
                    self._snap(net, epos, path[-1])
                return True
        return False

    def _snap(self, net, pos, cell):
        end = P.VECTOR2I(int(pos[0]), int(pos[1]))
        start = self.position(*cell[1:])
        if end != start:
            self._add_track(net, start, end, LAYERS[cell[0]])

    def _add_track(self, net, start, end, layer):
        key = (net.GetNetCode(), layer,
               min(start.x, end.x), min(start.y, end.y),
               max(start.x, end.x), max(start.y, end.y))
        if key in self.track_keys:
            return
        item = P.PCB_TRACK(self.board)
        item.SetStart(start)
        item.SetEnd(end)
        item.SetWidth(TRACK)
        item.SetLayer(layer)
        item.SetNet(net)
        self.board.Add(item)
        self.track_keys.add(key)
        self.mark_track(item)

    def _commit(self, net, path):
        def track(a, b):
            if a == b:
                return
            self._add_track(net, self.position(*a[1:]), self.position(*b[1:]),
                            LAYERS[a[0]])

        start = prev = path[0]
        direction = None
        for current in path[1:]:
            if current[0] != prev[0]:
                track(start, prev)
                vkey = (net.GetNetCode(), prev[1], prev[2])
                if self.via_site[prev[2], prev[1]] != net.GetNetCode() and vkey not in self.via_keys:
                    via = P.PCB_VIA(self.board)
                    via.SetPosition(self.position(*prev[1:]))
                    via.SetLayerPair(P.F_Cu, P.B_Cu)
                    via.SetWidth(VIA)
                    via.SetDrill(VIA_DRILL)
                    via.SetNet(net)
                    self.board.Add(via)
                    self.via_keys.add(vkey)
                    self.mark_track(via)
                start, direction = current, None
            else:
                vector = current[1] - prev[1], current[2] - prev[2]
                if direction is not None and vector != direction:
                    track(start, prev)
                    start = prev
                direction = vector
            prev = current
        track(start, prev)

import re

ITEM = re.compile(r"@\(([\d.]+) mm, ([\d.]+) mm\): "
                  r"(?:Track \[(\w+)\] on (\w+\.Cu)"
                  r"|Pad (\S+) \[(\w+)\] of (\S+) on (\w+\.Cu)"
                  r"|Via \[(\w+)\] on (\w+\.Cu))")
LAYER_NAME = {"F.Cu": 0, "In2.Cu": 1, "In7.Cu": 2, "B.Cu": 3}


def parse_unconnected(report, include_vias=True, order="sorted"):
    """Return {net: [(kind, x_mm, y_mm, ref, pin, layer)]} from a DRC report.
    `include_vias=False` keeps the plain repair pass on track/pad endpoints
    only: via endpoints shift the copper allocation enough to regress the
    power-rail chains, while the surgery pass wants them. `order` picks the
    endpoint ordering ("sorted", "reversed", or the raw report order): KiCad
    emits items in a run-dependent order, and the endpoint order decides
    which corridors the repair pass claims first."""
    text = open(report).read()
    blocks = re.findall(r"\[unconnected_items\].*?(?=\n\[|\Z)", text, re.S)
    nets = defaultdict(list)
    seen = set()
    for block in blocks:
        net = None
        points = []
        for m in ITEM.finditer(block):
            x, y = float(m.group(1)), float(m.group(2))
            if m.group(3):
                net = m.group(3)
                points.append(("track", x, y, None, None,
                               LAYER_NAME.get(m.group(4))))
            elif m.group(6):
                net = m.group(6)
                points.append(("pad", x, y, m.group(7), m.group(5),
                               LAYER_NAME.get(m.group(8))))
            else:
                if not include_vias:
                    net = m.group(9)
                    continue
                net = m.group(9)
                points.append(("via", x, y, None, None,
                               LAYER_NAME.get(m.group(10))))
        if order == "sorted":
            points.sort(key=lambda p: (p[0], p[1], p[2], p[3] or "", p[4] or "",
                                       p[5] if p[5] is not None else -1))
        elif order == "reversed":
            points.sort(key=lambda p: (p[0], p[1], p[2], p[3] or "", p[4] or "",
                                       p[5] if p[5] is not None else -1), reverse=True)
        for point in points:
            item = (net,) + point
            if item not in seen:
                seen.add(item)
                nets[net].append(point)
    # Sort globally per net so KiCad's run-dependent block emission order
    # never changes endpoint order across runs.
    if order in ("sorted", "reversed"):
        rev = (order == "reversed")
        for net, pts in nets.items():
            pts.sort(key=lambda p: (p[0], p[1], p[2], p[3] or "", p[4] or "",
                                    p[5] if p[5] is not None else -1), reverse=rev)
    return nets


def flagged_unconnected_nets(report):
    """Return the deterministic sorted list of net names that have [unconnected_items]."""
    pending = parse_unconnected(report, include_vias=True, order="sorted")
    return sorted(net for net in pending if net is not None)


def _point_seg_dist2(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    span = dx * dx + dy * dy
    if span == 0:
        return (px - ax) ** 2 + (py - ay) ** 2
    t = min(1.0, max(0.0, ((px - ax) * dx + (py - ay) * dy) / span))
    qx, qy = ax + t * dx, ay + t * dy
    return (px - qx) ** 2 + (py - qy) ** 2


def _segs_touch(ax, ay, bx, by, cx, cy, dx, dy, tol):
    """True when two 2D segments intersect or come within `tol` (exact KiCad joint/overlap)."""
    if (max(ax, bx) + tol < min(cx, dx) or max(cx, dx) + tol < min(ax, bx)
            or max(ay, by) + tol < min(cy, dy) or max(cy, dy) + tol < min(ay, by)):
        return False
    t2 = tol * tol
    if (_point_seg_dist2(ax, ay, cx, cy, dx, dy) <= t2
            or _point_seg_dist2(bx, by, cx, cy, dx, dy) <= t2
            or _point_seg_dist2(cx, cy, ax, ay, bx, by) <= t2
            or _point_seg_dist2(dx, dy, ax, ay, bx, by) <= t2):
        return True
    # Proper segment intersection check
    def orient(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)
    o1 = orient(ax, ay, bx, by, cx, cy)
    o2 = orient(ax, ay, bx, by, dx, dy)
    o3 = orient(cx, cy, dx, dy, ax, ay)
    o4 = orient(cx, cy, dx, dy, bx, by)
    return ((o1 > 0) != (o2 > 0)) and ((o3 > 0) != (o4 > 0))


def board_components(board, grid, netname, unify_plane_vias=False):
    """Deterministically partition all copper of `netname` (pads, vias, tracks on
    LAYERS) into connected components directly from board geometry, completely
    independent of KiCad's run-dependent DRC representative picks.

    Returns a sorted list of dicts:
        {"key": (min_x, min_y, min_layer), "has_via": bool, "anchors": [(pos, cells), ...]}
    """
    net = board.FindNet(netname)
    if net is None:
        return []
    code = net.GetNetCode()

    # Collect items in deterministic canonical order.
    pads = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            if pad.GetNetCode() != code:
                continue
            layers = tuple(i for i, lay in enumerate(LAYERS) if pad.IsOnLayer(lay))
            if not layers:
                continue
            p = pad.GetPosition()
            box = pad.GetBoundingBox()
            pads.append((ref, pad.GetNumber(), p.x, p.y,
                         box.GetOrigin().x, box.GetOrigin().y,
                         box.GetEnd().x, box.GetEnd().y, layers))
    pads.sort(key=lambda r: (r[0], r[1]))

    vias = []
    tracks = []
    for item in board.GetTracks():
        if item.GetNetCode() != code:
            continue
        if item.GetClass() == "PCB_VIA":
            p = item.GetPosition()
            vias.append((p.x, p.y, item.GetWidth()))
        elif item.GetLayer() in LAYERS:
            s, e = item.GetStart(), item.GetEnd()
            lay = LAYERS.index(item.GetLayer())
            a, b = ((s.x, s.y), (e.x, e.y)) if (s.x, s.y) <= (e.x, e.y) else ((e.x, e.y), (s.x, s.y))
            tracks.append((lay, a[0], a[1], b[0], b[1], item.GetWidth()))
    vias.sort()
    tracks.sort()

    n_pads = len(pads)
    n_vias = len(vias)
    n_tracks = len(tracks)
    total = n_pads + n_vias + n_tracks
    if total == 0:
        return []

    parent = list(range(total))

    def find(u):
        while parent[u] != u:
            parent[u] = parent[parent[u]]
            u = parent[u]
        return u

    def union(u, v):
        ru, rv = find(u), find(v)
        if ru != rv:
            if ru < rv:
                parent[rv] = ru
            else:
                parent[ru] = rv

    # 1. Track-to-track connectivity on the same layer (strict endpoint/crossing touch).
    #    Note: KiCad requires endpoint coincidence or crossing, not merely near-parallelism,
    #    so use tight endpoint tolerance (0.01 mm).
    end_tol = P.FromMM(0.01)
    by_layer_tracks = [[] for _ in range(len(LAYERS))]
    for ti, tr in enumerate(tracks):
        by_layer_tracks[tr[0]].append((n_pads + n_vias + ti, tr))

    for lay_list in by_layer_tracks:
        # Fast spatial bucketing on 0.5 mm grid for endpoints + full check within bucket
        m = len(lay_list)
        for a_idx in range(m):
            uid_a, (_, ax, ay, bx, by, _) = lay_list[a_idx]
            for b_idx in range(a_idx + 1, m):
                uid_b, (_, cx, cy, dx, dy, _) = lay_list[b_idx]
                if _segs_touch(ax, ay, bx, by, cx, cy, dx, dy, end_tol):
                    union(uid_a, uid_b)

    # 2. Via-to-track and via-to-via connectivity (all 4 layers).
    for vi, (vx, vy, vw) in enumerate(vias):
        uid_v = n_pads + vi
        vr = vw / 2 + P.FromMM(0.02)
        for ti, (lay, ax, ay, bx, by, tw) in enumerate(tracks):
            tol = vr + tw / 2
            if (min(ax, bx) - tol <= vx <= max(ax, bx) + tol
                    and min(ay, by) - tol <= vy <= max(ay, by) + tol):
                if _point_seg_dist2(vx, vy, ax, ay, bx, by) <= tol * tol:
                    union(uid_v, n_pads + n_vias + ti)
        for vj in range(vi + 1, n_vias):
            ux, uy, uw = vias[vj]
            tol = (vw + uw) / 2 + P.FromMM(0.02)
            if (vx - ux) ** 2 + (vy - uy) ** 2 <= tol * tol:
                union(uid_v, n_pads + vj)

    # 3. Pad-to-via, pad-to-track, and pad-to-pad connectivity.
    pad_tol = P.FromMM(0.02)
    for pi, (ref, pin, px, py, x0, y0, x1, y1, layers) in enumerate(pads):
        for vi, (vx, vy, vw) in enumerate(vias):
            tol = vw / 2 + pad_tol
            if x0 - tol <= vx <= x1 + tol and y0 - tol <= vy <= y1 + tol:
                dx = max(x0 - vx, vx - x1, 0)
                dy = max(y0 - vy, vy - y1, 0)
                if dx * dx + dy * dy <= tol * tol:
                    union(pi, n_pads + vi)
        for lay in layers:
            for uid_t, (_, ax, ay, bx, by, tw) in by_layer_tracks[lay]:
                tol = tw / 2 + pad_tol
                if (max(ax, bx) + tol < x0 or min(ax, bx) - tol > x1
                        or max(ay, by) + tol < y0 or min(ay, by) - tol > y1):
                    continue
                # Check if either track endpoint lies inside/touching the pad box
                # or segment crosses pad box.
                for ex, ey in ((ax, ay), (bx, by)):
                    dx = max(x0 - ex, ex - x1, 0)
                    dy = max(y0 - ey, ey - y1, 0)
                    if dx * dx + dy * dy <= tol * tol:
                        union(pi, uid_t)
                        break
                else:
                    if _point_seg_dist2(px, py, ax, ay, bx, by) <= ((x1 - x0 + y1 - y0) / 4 + tol) ** 2:
                        # Exact box-segment check against 4 pad edges
                        if (_segs_touch(ax, ay, bx, by, x0, y0, x1, y0, tol)
                                or _segs_touch(ax, ay, bx, by, x1, y0, x1, y1, tol)
                                or _segs_touch(ax, ay, bx, by, x1, y1, x0, y1, tol)
                                or _segs_touch(ax, ay, bx, by, x0, y1, x0, y0, tol)):
                            union(pi, uid_t)
        for pj in range(pi + 1, n_pads):
            _, _, _, _, ox0, oy0, ox1, oy1, olayers = pads[pj]
            if not (set(layers) & set(olayers)):
                continue
            if not (x1 + pad_tol < ox0 or ox1 + pad_tol < x0
                    or y1 + pad_tol < oy0 or oy1 + pad_tol < y0):
                union(pi, pj)

    # 4. Optionally unify plane-net vias that land inside the internal plane zone (y <= 27.8 mm).
    if unify_plane_vias and n_vias > 1:
        y_plane_max = grid.origin.y + P.FromMM(27.8)
        plane_vias = [n_pads + vi for vi, (_, vy, _) in enumerate(vias) if vy <= y_plane_max]
        for uid_v in plane_vias[1:]:
            union(plane_vias[0], uid_v)

    # Group anchors by connected component.
    groups = defaultdict(lambda: {"has_via": False, "anchors": [], "keys": []})

    for pi, (ref, pin, px, py, x0, y0, x1, y1, layers) in enumerate(pads):
        r = find(pi)
        cells = list(grid.terminals.get((ref, pin), ()))
        if not cells:
            ci = int(round((px - grid.origin.x) / STEP))
            cj = int(round((py - grid.origin.y) / STEP))
            if 0 <= ci < grid.nx and 0 <= cj < grid.ny:
                cells = [(lay, ci, cj) for lay in layers]
        if cells:
            lay0 = layers[0]
            groups[r]["anchors"].append(((px, py, lay0 if len(layers) == 1 else None), cells))
            groups[r]["keys"].append((px, py, lay0))

    for vi, (vx, vy, _) in enumerate(vias):
        r = find(n_pads + vi)
        groups[r]["has_via"] = True
        ci = int(round((vx - grid.origin.x) / STEP))
        cj = int(round((vy - grid.origin.y) / STEP))
        if 0 <= ci < grid.nx and 0 <= cj < grid.ny:
            cells = [(lay, ci, cj) for lay in range(len(LAYERS))]
            groups[r]["anchors"].append(((vx, vy, None), cells))
            groups[r]["keys"].append((vx, vy, 0))

    seen_tends = defaultdict(set)
    for ti, (lay, ax, ay, bx, by, _) in enumerate(tracks):
        r = find(n_pads + n_vias + ti)
        for ex, ey in ((ax, ay), (bx, by)):
            tkey = (lay, ex, ey)
            if tkey in seen_tends[r]:
                continue
            seen_tends[r].add(tkey)
            ci = int(round((ex - grid.origin.x) / STEP))
            cj = int(round((ey - grid.origin.y) / STEP))
            if 0 <= ci < grid.nx and 0 <= cj < grid.ny:
                groups[r]["anchors"].append(((ex, ey, lay), [(lay, ci, cj)]))
                groups[r]["keys"].append((ex, ey, lay))

    components = []
    for data in groups.values():
        if not data["anchors"]:
            continue
        data["anchors"].sort(key=lambda a: (a[0][0], a[0][1], -1 if a[0][2] is None else a[0][2]))
        components.append({
            "key": min(data["keys"]),
            "has_via": data["has_via"],
            "anchors": data["anchors"],
        })
    components.sort(key=lambda c: c["key"])
    return components


def endpoint_cells(grid, point, net):
    """Grid cells of one DRC-flagged endpoint, on the item's own layer."""
    kind, x, y, ref, pin, layer = point
    if layer is None:
        return []
    px, py = P.FromMM(x) - grid.origin.x, P.FromMM(y) - grid.origin.y
    code = grid.board.FindNet(net).GetNetCode()
    if kind == "pad":
        cells = [c for c in grid.terminals.get((ref, pin), ()) if c[0] == layer]
        if cells:
            return cells
    # track or padless terminal: copper cells within reach on this layer
    reach = P.FromMM(0.2)
    i0 = max(0, int((px - reach) / STEP))
    i1 = min(grid.nx, int((px + reach) / STEP) + 1)
    j0 = max(0, int((py - reach) / STEP))
    j1 = min(grid.ny, int((py + reach) / STEP) + 1)
    cells = []
    view = (grid.copper[layer][j0:j1, i0:i1]
            & (grid.owner[layer][j0:j1, i0:i1] == code))
    for j, i in zip(*np.nonzero(view)):
        cells.append((layer, int(i + i0), int(j + j0)))
    if cells:
        return cells
    # fallback: recorded track ends within reach on this layer
    return [(layer, i, j) for end_layer, i, j in grid.ends.get(net, ())
            if end_layer == layer and abs(i * STEP - px) <= reach
            and abs(j * STEP - py) <= reach]


def _repair_once(board, origin, report, project_dir, stem, rounds, order, rank=None):
    """One deterministic repair strategy: extract exact geometric copper
    components for every flagged non-plane net (completely independent of
    KiCad's run-dependent DRC representative item choice) and chain them."""
    failures = []
    for round_index in range(rounds):
        grid = FineGrid(board, origin)
        flagged = [n for n in flagged_unconnected_nets(report) if n not in PLANE_NETS]
        if not flagged:
            failures = []
            break
        comp_map = {n: board_components(board, grid, n, unify_plane_vias=False) for n in flagged}
        still = []
        if rank is None:
            ordered_nets = sorted(flagged)
        else:
            ordered_nets = sorted(flagged, key=lambda n: (rank(n, len(comp_map[n])), n))
        for net in ordered_nets:
            comps = list(comp_map[net])
            if order == "reversed":
                comps.reverse()
            if len(comps) < 2:
                # Rare edge case: KiCad saw a non-joint overlap our union-find merged;
                # fall back to globally-sorted DRC endpoints for this net.
                pts = parse_unconnected(report, include_vias=False, order=order).get(net, [])
                tree = []
                for point in pts:
                    cells = endpoint_cells(grid, point, net)
                    if not cells:
                        still.append((net, point))
                        continue
                    pos = (P.FromMM(point[1]), P.FromMM(point[2]), point[5])
                    if not tree:
                        tree.append((pos, cells))
                    elif grid.connect(net, tree, cells, lead_end=pos):
                        tree.append((pos, cells))
                    else:
                        still.append((net, point))
                continue
            tree = list(comps[0]["anchors"])
            for comp in comps[1:]:
                if grid.connect_anchors(net, tree, comp["anchors"]):
                    tree.extend(comp["anchors"])
                else:
                    still.append((net, comp["key"]))
        failures = still
        if not still:
            break
        report = rerun_drc(board, project_dir, stem)
    return failures


def repair(board, origin, report, project_dir, stem, rounds=3):
    """Connect every unconnected pair until the DRC report is clean.

    The endpoint order decides which corridors each net claims, and KiCad
    emits DRC items in a run-dependent order, so the repair pass tries four
    deterministic strategies (endpoint sort direction x net order) and keeps
    the board with the best DRC score. Returns (board, failures)."""
    tmpdir = tempfile.mkdtemp(prefix="ddr5-repair-")
    try:
        base_path = f"{tmpdir}/base.kicad_pcb"
        _save_board(base_path, board)
        fewest_first = lambda name, count: (count, name)
        strategies = [("sorted", None), ("reversed", None),
                      ("sorted", fewest_first), ("reversed", fewest_first)]
        best = None
        for order, rank in strategies:
            cand = _load_board(base_path)
            fails = _repair_once(cand, origin, report, project_dir, stem, rounds, order, rank)
            path = f"{tmpdir}/cand-{order}-{rank is not None}.kicad_pcb"
            _save_board(path, cand)
            rep = rerun_drc(cand, project_dir, stem)
            try:
                text = open(rep).read()
            finally:
                shutil.rmtree(os.path.dirname(rep), ignore_errors=True)
            clear = sum(1 for line in text.splitlines()
                        if line.startswith("[") and ("clearance" in line.lower()
                                                     or "short" in line.lower()))
            score = (text.count("[unconnected_items]"), text.count("[track_dangling]"), clear)
            if best is None or score < best[0]:
                if best is not None and os.path.exists(best[1]):
                    os.remove(best[1])
                best = (score, path, fails)
            elif os.path.exists(path):
                os.remove(path)
        return _load_board(best[1]), best[2]
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)


# ------------------------------------------------------------- surgery pass --
# The remaining opens are walled in by foreign escape/power copper: no legal
# path exists between the endpoint nodes under the clearance model. The
# surgery pass soft-routes through foreign copper at a price, rips up the few
# items it crosses, hard-routes the blocked net through the gap, then rewires
# every ripped item around the new copper. A candidate is only kept when a
# fresh KiCad DRC run shows no regression (opens, dangling tracks, clearance);
# otherwise the board is restored from the checkpoint. The soft-route cost
# ladder prefers zero-rip corridors first and pays for rip-up only when no
# clean corridor exists.

DCOST = [(1, 1, 1), (1, 1.4, 1.2), (1, 1.4, 1.2), (1, 1, 1)]
FOREIGN_COST = 250.0
HALO_COST = 25.0
MAX_RIPUP = 16
MAX_PATH = 3000
COST_LADDER = (1e6, FOREIGN_COST)
DEBUG = False


def edge_mask(grid):
    return ((grid.x < P.FromMM(2.5)) | (grid.x > P.FromMM(D.CARD_W - 2.5))
            | (grid.y < P.FromMM(1.0)) | (grid.y > P.FromMM(29.5))
            | ((np.abs(grid.x - P.FromMM(D.EDGE.KEY_CENTER_X)) < P.FromMM(1.15))
               & (grid.y > P.FromMM(26.9))))


POWER_NETS = ("GND", "VDD", "VDDQ", "VPP")


def soft_route(grid, code, starts, targets, edge, cost=None, blocked=(), extra=None):
    """Cheapest-disruption route: foreign copper and its clearance band are
    passable at a price, so the result names the items worth ripping up.
    Via fields carry an extra price: vias are hard to re-place. `blocked`
    net codes are hard obstacles: power distribution copper and its halos
    are never ripped, because re-placing them in the dense central band
    has no free via sites. `extra` is a per-cell hard-block mask (cells that
    no rip can ever clear, e.g. DNU pad copper)."""
    if cost is None:
        cost = FOREIGN_COST
    hard = np.broadcast_to(~edge, grid.owner.shape)
    if blocked:
        # hard-block power copper cells only: the path may still cross a power
        # item's clearance halo (owner -2) at the halo price, and the rip
        # filter decides whether the touched item is removable. Power track
        # copper stays blocked (rewiring long power tracks is unreliable);
        # power stub vias become rip candidates when they are relocatable.
        # first astar argument is the passable mask.
        hard = hard & ~np.isin(grid.owner, list(blocked))
    if extra is not None:
        hard = hard & ~extra
    soft = np.zeros(grid.owner.shape, np.float32)
    o = grid.owner
    soft[(o != -1) & (o != code) & ~edge & (o > 0)] = cost
    soft[(o == -2) & ~edge] = HALO_COST
    soft[:, grid.holes & ~edge] += 40.0
    via_ok = ((~grid.holes) & (grid.via_owner == -1)) | (grid.via_site == code)
    return astar(hard, soft, via_ok, np.full(via_ok.shape, VIA_COST, np.float32),
                 DCOST, starts, targets, 0, 0, max_expand=200_000_000)


def path_foreign_cells(grid, path, code, edge, corners=True):
    """Foreign cells a soft path depends on. Diagonal moves need both corner
    cells passable in the final hard route (astar_grid.c line 106), so corner
    cells count as path cells: a diagonal through a foreign corner is illegal
    once the hard mask blocks that corner."""
    copper, halo = set(), set()

    def note(l, i, j):
        if edge[j, i]:
            return
        o = int(grid.owner[l][j, i])
        if o == code or o == -1:
            return
        (copper if o > 0 else halo).add((l, i, j))

    for l, i, j in path:
        note(l, i, j)
    if corners:
        for k in range(1, len(path)):
            (l0, i0, j0), (l1, i1, j1) = path[k - 1], path[k]
            if l0 == l1 and abs(i1 - i0) == 1 and abs(j1 - j0) == 1:
                note(l0, i1, j0)
                note(l0, i0, j1)
    return copper, halo


def covering_items(board, cells, code, origin):
    """Foreign tracks/vias whose copper or clearance band touches any cell.
    Ripping these clears the crossed halos so the hard route fits."""
    if not cells:
        return []
    by_layer = [set() for _ in range(4)]
    xy = set()
    for l, i, j in cells:
        by_layer[l].add((i, j))
        xy.add((i, j))
    xs = [c[1] for c in cells]
    ys = [c[2] for c in cells]
    box = (min(xs) - 14, max(xs) + 14, min(ys) - 14, max(ys) + 14)
    out = []
    for item in board.GetTracks():
        nc = item.GetNetCode()
        if nc <= 0 or nc == code:
            continue
        if item.GetClass() == "PCB_VIA":
            p = item.GetPosition()
            vi = round((p.x - origin.x) / STEP)
            vj = round((p.y - origin.y) / STEP)
            if not (box[0] <= vi <= box[1] and box[2] <= vj <= box[3]):
                continue
            hit = False
            for dj in range(-13, 14):
                for di in range(-13, 14):
                    if di * di + dj * dj <= 169 and (vi + di, vj + dj) in xy:
                        hit = True
                        break
                if hit:
                    break
            if hit:
                out.append(item)
            continue
        if item.GetLayer() not in LAYERS:
            continue
        layer = LAYERS.index(item.GetLayer())
        cells_l = by_layer[layer]
        if not cells_l:
            continue
        s, e = item.GetStart(), item.GetEnd()
        si = round((s.x - origin.x) / STEP)
        sj = round((s.y - origin.y) / STEP)
        ei = round((e.x - origin.x) / STEP)
        ej = round((e.y - origin.y) / STEP)
        if (min(si, ei) - 4 > box[1] or max(si, ei) + 4 < box[0]
                or min(sj, ej) - 4 > box[3] or max(sj, ej) + 4 < box[2]):
            continue
        dx, dy = ei - si, ej - sj
        span = dx * dx + dy * dy
        reach = item.GetWidth() / 2 + P.FromMM(0.19)
        hit = False
        for j in range(min(sj, ej) - 4, max(sj, ej) + 5):
            for i in range(min(si, ei) - 4, max(si, ei) + 5):
                if (i, j) not in cells_l:
                    continue
                t = 0.0 if span == 0 else min(1.0, max(
                    0.0, ((i - si) * dx + (j - sj) * dy) / span))
                if math.hypot(i - (si + t * dx), j - (sj + t * dy)) * STEP <= reach:
                    hit = True
                    break
            if hit:
                break
        if hit:
            out.append(item)
    return out


def via_site_free(grid, i, j, code):
    """A via fits: no hole within 0.45 mm (hole-to-hole 0.25 + two 0.2 drills)
    and no foreign copper within 0.35 mm of the centre."""
    if not (0 <= i < grid.nx and 0 <= j < grid.ny):
        return False
    owner = int(grid.via_owner[j, i])
    if owner != -1 and owner != code:
        return False
    for dj in range(-9, 10):
        for di in range(-9, 10):
            if di * di + dj * dj > 81:
                continue
            jj, ii = j + dj, i + di
            if not (0 <= ii < grid.nx and 0 <= jj < grid.ny):
                continue
            if grid.holes[jj, ii]:
                return False
    for l in range(4):
        for dj in range(-7, 8):
            for di in range(-7, 8):
                if di * di + dj * dj > 49:
                    continue
                jj, ii = j + dj, i + di
                if not (0 <= ii < grid.nx and 0 <= jj < grid.ny):
                    continue
                o = int(grid.owner[l][jj, ii])
                if o > 0 and o != code:
                    return False
    return True


def find_free_site(grid, i, j, code, reach=40):
    best = None
    for dj in range(-reach, reach + 1):
        for di in range(-reach, reach + 1):
            d = di * di + dj * dj
            if d > reach * reach or d == 0:
                continue
            if best is not None and d >= best[0]:
                continue
            if via_site_free(grid, i + di, j + dj, code):
                best = (d, i + di, j + dj)
    return None if best is None else (best[1], best[2])


def place_via(board, grid, net, x_nm, y_nm):
    via = P.PCB_VIA(board)
    via.SetPosition(P.VECTOR2I(int(x_nm), int(y_nm)))
    via.SetLayerPair(P.F_Cu, P.B_Cu)
    via.SetWidth(VIA)
    via.SetDrill(VIA_DRILL)
    via.SetNet(net)
    board.Add(via)
    grid.via_keys.add((net.GetNetCode(), round((x_nm - grid.origin.x) / STEP),
                       round((y_nm - grid.origin.y) / STEP)))
    grid.mark_track(via)
    return via


def track_ends_at(board, code, x_nm, y_nm, reach_nm=1):
    """Count same-net track ends coinciding with a point."""
    n = 0
    for item in board.GetTracks():
        if item.GetClass() != "PCB_TRACK" or item.GetNetCode() != code:
            continue
        for end in (item.GetStart(), item.GetEnd()):
            if (end.x - x_nm) ** 2 + (end.y - y_nm) ** 2 <= reach_nm * reach_nm:
                n += 1
    return n


def nearest_free_site(grid, i, j, code, reach=100):
    """Nearest legal via landing site around (i, j), vectorized: no drill
    hole within 0.45 mm, no foreign via site, no foreign copper within
    0.35 mm. Returns (i, j) or None."""
    y0, y1 = max(0, j - reach), min(grid.ny, j + reach + 1)
    x0, x1 = max(0, i - reach), min(grid.nx, i + reach + 1)
    if y1 <= y0 or x1 <= x0:
        return None

    def dilate(mask, rad):
        """Dilate a slice, padding with True so the wrap of np.roll cannot
        import cells from the far side of the slice."""
        pad = np.ones((mask.shape[0] + 2 * rad, mask.shape[1] + 2 * rad), bool)
        pad[rad:-rad, rad:-rad] = mask
        out = np.zeros_like(pad)
        for sh in range(1, rad + 1):
            out |= np.roll(pad, sh, axis=0) | np.roll(pad, -sh, axis=0)
            out |= np.roll(pad, sh, axis=1) | np.roll(pad, -sh, axis=1)
        return out[rad:-rad, rad:-rad]

    holes = grid.holes[y0:y1, x0:x1]
    blocked = dilate(holes, 9)
    vo = grid.via_owner[y0:y1, x0:x1]
    blocked |= (vo != -1) & (vo != code)
    oview = grid.owner[:, y0:y1, x0:x1]
    foreign = ((oview > 0) & (oview != code)).any(axis=0)
    blocked |= dilate(foreign, 7)
    free = ~blocked
    cj, ci = j - y0, i - x0
    if not (0 <= cj < free.shape[0] and 0 <= ci < free.shape[1]) or not free.any():
        return None
    free[cj, ci] = False
    dj, di = np.nonzero(free)
    d = (di - ci) ** 2 + (dj - cj) ** 2
    k = int(np.argmin(d))
    return (int(di[k]) + x0, int(dj[k]) + y0)


def stub_relocatable(board, grid, item, origin):
    """True when a via is a single-stub via that can be moved: exactly one
    track end sits on it and a legal landing site exists within 5 mm."""
    if item.GetClass() != "PCB_VIA":
        return False
    p = item.GetPosition()
    if track_ends_at(board, item.GetNetCode(), p.x, p.y) != 1:
        return False
    i = int(round((p.x - origin.x) / STEP))
    j = int(round((p.y - origin.y) / STEP))
    return nearest_free_site(grid, i, j, item.GetNetCode()) is not None


PLANE_NETS = ("GND", "VDD", "VDDQ", "VPP")


def _stitch_component_to_via(board, grid, net, comp_anchors, multi_layer=False, reach_mm=6.0):
    """Find the shortest A* path from an isolated plane-net component to any
    legal fresh via site within `reach_mm`, commit the stub, snap, and drop a via."""
    code = net.GetNetCode()
    start_map = {}
    for pos, cells in comp_anchors:
        for c in cells:
            if c not in start_map:
                start_map[c] = pos
    starts = sorted(start_map.keys())
    if not starts:
        return False
    xs = [c[1] * STEP for c in starts]
    ys = [c[2] * STEP for c in starts]
    view = grid.bounds(min(xs), min(ys), max(xs), max(ys), P.FromMM(reach_mm))
    sy, sx = view[0].start, view[1].start
    owners = grid.owner[(slice(None), *view)]
    allowed = (owners == -1) | (owners == code)
    src = [p for p in starts if allowed[p[0], p[2] - sy, p[1] - sx]]
    if not src:
        return False
    holes_v = grid.holes[view]
    vo_v = grid.via_owner[view]
    same_net_via = grid.via_site[view] == code
    via_ok = ((~holes_v) & (vo_v == -1)) | same_net_via
    src_layers = sorted({p[0] for p in src})
    cand_layers = list(range(len(LAYERS))) if multi_layer else src_layers

    for site_mask in (
        (~holes_v) & (vo_v == -1),
        (~holes_v) & (vo_v == code),
    ):
        targets = []
        for lay in cand_layers:
            m = site_mask & allowed[lay]
            if not multi_layer:
                m = m & (~grid.copper[lay][view] | (vo_v == -1))
            tj, ti = np.nonzero(m)
            for j, i in zip(tj, ti):
                targets.append((lay, int(i) + sx, int(j) + sy))
        if not targets:
            continue
        if multi_layer:
            hard = allowed
            v_arr = via_ok
        else:
            hard = np.zeros(owners.shape, dtype=bool)
            for lay in src_layers:
                hard[lay] = allowed[lay]
            v_arr = np.zeros(holes_v.shape, dtype=np.uint8)
        path = astar(hard, np.zeros(hard.shape, np.float32),
                     v_arr, np.full(holes_v.shape, VIA_COST, np.float32),
                     DCOST, src, targets, sx, sy)
        if not path:
            continue
        grid._commit(net, path)
        spos = start_map.get(path[0])
        if spos and (spos[2] is None or spos[2] == path[0][0]):
            grid._snap(net, spos, path[0])
        vx, vy = grid.origin.x + path[-1][1] * STEP, grid.origin.y + path[-1][2] * STEP
        if grid.via_site[path[-1][2], path[-1][1]] != code:
            place_via(board, grid, net, vx, vy)
        return True
    return False


def stitch_plane_opens(board, origin, report, project_dir, stem, tmpdir):
    """Deterministically connect isolated plane-net components (e.g. U17 GND pads)
    to their internal copper plane via (1) direct link to nearby plane-connected
    same-net copper, (2) same-layer fresh via, or (3) multi-layer fresh via.
    Every edit is DRC-gated against regressions."""
    flagged = [n for n in PLANE_NETS if n in flagged_unconnected_nets(report)]
    if not flagged:
        return board
    base = drc_counts(board, project_dir, stem)
    for netname in flagged:
        grid = FineGrid(board, origin)
        net = board.FindNet(netname)
        if net is None:
            continue
        comps = board_components(board, grid, netname, unify_plane_vias=True)
        isolated = [c for c in comps if not c["has_via"]]
        anchored = [a for c in comps if c["has_via"] for a in c["anchors"]]
        for idx, comp in enumerate(isolated):
            comp_key = comp["key"]
            # Try three tiers in increasing disruption order, each DRC-gated.
            for tier in ("direct", "same_layer_via", "multi_layer_via"):
                grid = FineGrid(board, origin)
                net = board.FindNet(netname)
                # Refresh current component anchors matching comp_key
                cur_comps = board_components(board, grid, netname, unify_plane_vias=True)
                cur = next((c for c in cur_comps if c["key"] == comp_key and not c["has_via"]), None)
                if cur is None:
                    break
                cur_anchored = [a for c in cur_comps if c["has_via"] for a in c["anchors"]]
                checkpoint = f"{tmpdir}/plane-cp.kicad_pcb"
                _save_board(checkpoint, board)
                ok = False
                if tier == "direct" and cur_anchored:
                    # Only search nearby anchored copper (within 5 mm of this component)
                    cx, cy, _ = comp_key
                    near_anchored = [
                        a for a in cur_anchored
                        if abs(a[0][0] - cx) <= P.FromMM(5.0)
                        and abs(a[0][1] - cy) <= P.FromMM(5.0)
                    ]
                    if near_anchored:
                        ok = grid.connect_anchors(
                            netname, cur["anchors"], near_anchored,
                            margins=(P.FromMM(2.0), P.FromMM(5.0)),
                        )
                elif tier == "same_layer_via":
                    ok = _stitch_component_to_via(board, grid, net, cur["anchors"],
                                                  multi_layer=False, reach_mm=6.0)
                elif tier == "multi_layer_via":
                    ok = _stitch_component_to_via(board, grid, net, cur["anchors"],
                                                  multi_layer=True, reach_mm=8.0)
                if ok:
                    counts = drc_counts(board, project_dir, stem)
                    if counts[0] < base[0] and counts[1] <= base[1] and counts[2] == 0:
                        base = counts
                        break
                board = _load_board(checkpoint)
    return board


def local_link(board, grid, net, x_nm, y_nm, end):
    """Place a via at (x_nm, y_nm) and reach a dangling track end with a
    same-layer track found by local A*. Returns True on success."""
    ex, ey, layer = end
    code = net.GetNetCode()
    allowed = (grid.owner == -1) | (grid.owner == code)
    hard = np.zeros(grid.owner.shape, bool)
    hard[layer] = allowed[layer]
    si = int(round((x_nm - grid.origin.x) / STEP))
    sj = int(round((y_nm - grid.origin.y) / STEP))
    ei = int(round((ex - grid.origin.x) / STEP))
    ej = int(round((ey - grid.origin.y) / STEP))
    if not (0 <= si < grid.nx and 0 <= sj < grid.ny
            and 0 <= ei < grid.nx and 0 <= ej < grid.ny):
        return False
    hard[layer, sj, si] = True
    path = astar(hard, np.zeros(hard.shape, np.float32),
                 np.zeros(grid.holes.shape, np.uint8),
                 np.zeros(grid.holes.shape, np.float32),
                 DCOST, [(layer, si, sj)], [(layer, ei, ej)], 0, 0)
    if not path:
        return False
    place_via(board, grid, net, x_nm, y_nm)
    pts = [(x_nm, y_nm)]
    for _, i, j in path:
        p = (grid.origin.x + i * STEP, grid.origin.y + j * STEP)
        if abs(p[0] - pts[-1][0]) + abs(p[1] - pts[-1][1]) > 1:
            pts.append(p)
    pts.append((ex, ey))
    for a, b in zip(pts, pts[1:]):
        track = P.PCB_TRACK(board)
        track.SetStart(P.VECTOR2I(*a))
        track.SetEnd(P.VECTOR2I(*b))
        track.SetWidth(TRACK)
        track.SetLayer(LAYERS[layer])
        track.SetNet(net)
        board.Add(track)
        grid.mark_track(track)
    return True


def relocate_stub_via(board, grid, net, x_nm, y_nm, origin):
    """Move a ripped stub via to the nearest free landing site and re-link
    its dangling stub end with a short same-layer track. The via keeps its
    single-track (dangling) character, so connectivity is unchanged."""
    end = dangling_end_near(board, net, x_nm, y_nm, P.FromMM(0.4))
    if end is None:
        return False
    i = int(round((x_nm - origin.x) / STEP))
    j = int(round((y_nm - origin.y) / STEP))
    site = nearest_free_site(grid, i, j, net.GetNetCode())
    if site is None:
        return False
    sx, sy = origin.x + site[0] * STEP, origin.y + site[1] * STEP
    return local_link(board, grid, net, sx, sy, end)


def dangling_end_near(board, net, x_nm, y_nm, reach_nm):
    """Exact end coordinate and layer of the nearest same-net track end."""
    best = None
    bestd = None
    for item in board.GetTracks():
        if item.GetClass() != "PCB_TRACK" or item.GetNetCode() != net.GetNetCode():
            continue
        if item.GetLayer() not in LAYERS:
            continue
        layer = LAYERS.index(item.GetLayer())
        for end in (item.GetStart(), item.GetEnd()):
            d = (end.x - x_nm) ** 2 + (end.y - y_nm) ** 2
            if d <= reach_nm * reach_nm and (bestd is None or d < bestd):
                best, bestd = (end.x, end.y, layer), d
    return best


def reconnect(board, grid, item, origin):
    """Rewire one ripped-up item after the blocked net was routed."""
    net = item.GetNet()
    if item.GetClass() == "PCB_TRACK":
        s, e = item.GetStart(), item.GetEnd()
        layer = LAYERS.index(item.GetLayer())
        cs = endpoint_cells(grid, ("track", s.x / 1e6, s.y / 1e6, None, None, layer),
                            net.GetNetname())
        ce = endpoint_cells(grid, ("track", e.x / 1e6, e.y / 1e6, None, None, layer),
                            net.GetNetname())
        if not cs or not ce:
            if DEBUG:
                print(f"    reconnect trk {net.GetNetname()}: no endpoint cells")
            return False
        ok = grid.connect(net.GetNetname(), [((s.x, s.y, layer), cs)], ce,
                          lead_end=(e.x, e.y, layer))
        if DEBUG and not ok:
            print(f"    reconnect trk {net.GetNetname()} no path "
                  f"({round(P.ToMM(s.x), 2)},{round(P.ToMM(s.y), 2)})->"
                  f"({round(P.ToMM(e.x), 2)},{round(P.ToMM(e.y), 2)}) {LAYERS[layer]}")
        return ok
    p = item.GetPosition()
    i = round((p.x - origin.x) / STEP)
    j = round((p.y - origin.y) / STEP)
    code = net.GetNetCode()
    if via_site_free(grid, i, j, code):
        place_via(board, grid, net, p.x, p.y)
        return True
    site = find_free_site(grid, i, j, code)
    if site is None:
        if DEBUG:
            print(f"    reconnect via {net.GetNetname()}: no free site near "
                  f"({round(P.ToMM(p.x), 2)},{round(P.ToMM(p.y), 2)})")
        return False
    end = dangling_end_near(board, net, p.x, p.y, P.FromMM(1.2))
    if end is None:
        if DEBUG:
            print(f"    reconnect via {net.GetNetname()}: no dangling end near site")
        return False
    # the stub must run through legal cells only
    allowed = (grid.owner == -1) | (grid.owner == code)
    sx, sy = origin.x + site[0] * STEP, origin.y + site[1] * STEP
    n = max(2, int(math.hypot(end[0] - sx, end[1] - sy) / STEP) + 1)
    legal = True
    for k in range(n + 1):
        x = sx + (end[0] - sx) * k / n
        y = sy + (end[1] - sy) * k / n
        i = round((x - origin.x) / STEP)
        j = round((y - origin.y) / STEP)
        if not allowed[end[2], j, i]:
            legal = False
            break
    if not legal:
        if DEBUG:
            print(f"    reconnect via {net.GetNetname()}: stub would be illegal")
        return False
    place_via(board, grid, net, sx, sy)
    track = P.PCB_TRACK(board)
    track.SetStart(P.VECTOR2I(origin.x + site[0] * STEP, origin.y + site[1] * STEP))
    track.SetEnd(P.VECTOR2I(end[0], end[1]))
    track.SetWidth(TRACK)
    track.SetLayer(LAYERS[end[2]])
    track.SetNet(net)
    board.Add(track)
    grid.mark_track(track)
    return True


def item_key(item):
    if item.GetClass() == "PCB_VIA":
        p = item.GetPosition()
        return ("via", item.GetNetCode(), p.x, p.y)
    s, e = item.GetStart(), item.GetEnd()
    return ("trk", item.GetNetCode(), item.GetLayer(), s.x, s.y, e.x, e.y)


def exact_end_near(board, net, cell, origin, reach=0.15):
    """Exact coordinates of a same-net track/via end near a grid cell."""
    x = origin.x + cell[1] * STEP
    y = origin.y + cell[2] * STEP
    code = board.FindNet(net).GetNetCode()
    best = bestd = None
    for item in board.GetTracks():
        if item.GetNetCode() != code:
            continue
        ends = ((item.GetPosition(),) if item.GetClass() == "PCB_VIA"
                else (item.GetStart(), item.GetEnd()))
        for e in ends:
            d = (e.x - x) ** 2 + (e.y - y) ** 2
            if d <= P.FromMM(reach) ** 2 and (bestd is None or d < bestd):
                best, bestd = e, d
    return best


def rewire_net(board, grid, netname, info, origin):
    """Reconnect everything the rip-up severed. `info` is a list of
    (key, class, netname, ends, is_stub) captured before removal. Relocatable
    stub vias are moved to a free landing site and re-linked with a short
    same-layer track (connectivity unchanged); the remaining ripped copper
    ends and nearby pads around the rip sites are star-chained from the hub
    closest to the rip centroid. New links snap to exact copper ends so
    KiCad counts them as joints."""
    net = board.FindNet(netname)
    code = net.GetNetCode()
    pts = []
    for key, cls, nname, ends, is_stub in info:
        if is_stub:
            continue  # relocation below keeps the stub fragment whole
        pts.extend(ends)
    for key, cls, nname, ends, is_stub in info:
        if not is_stub:
            continue
        x, y = ends[0]
        if not relocate_stub_via(board, grid, net, x, y, origin):
            if DEBUG:
                print(f"    rewire {netname}: stub via relocation failed")
            return False
        grid = FineGrid(board, origin)
    if not pts:
        return True
    anchors = []
    seen_ends = set()
    for el, i, j in grid.ends.get(netname, ()):
        x = origin.x + i * STEP
        y = origin.y + j * STEP
        if any((x - px) ** 2 + (y - py) ** 2 <= P.FromMM(3.0) ** 2 for px, py in pts):
            key = (el, round(x, 3), round(y, 3))
            if key in seen_ends:
                continue
            seen_ends.add(key)
            e = exact_end_near(board, netname, (el, i, j), origin)
            if e is None:
                continue
            anchors.append(((e.x, e.y, el), [(el, i, j)]))
    seen_pads = set()
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNetCode() != code:
                continue
            key = (fp.GetReference(), pad.GetNumber())
            if key in seen_pads:
                continue
            p = pad.GetPosition()
            if not any(abs(p.x - x) <= P.FromMM(2.5) and abs(p.y - y) <= P.FromMM(2.5)
                       for x, y in pts):
                continue
            cells = grid.terminals.get(key, ())
            if not cells:
                continue
            seen_pads.add(key)
            anchors.append(((p.x, p.y, cells[0][0]), cells))
    if len(anchors) < 2:
        return True  # isolated fragment: removal is connectivity-neutral
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    anchors.sort(key=lambda a: (a[0][0] - cx) ** 2 + (a[0][1] - cy) ** 2)
    tree = [anchors[0]]
    for pos, cells in anchors[1:]:
        # the blocked net's new copper may wall the fragment in at the usual
        # margins: escalate to a near-full-card search before giving up
        if not grid.connect(netname, tree, cells, lead_end=pos,
                            margins=(P.FromMM(2.0), P.FromMM(8.0),
                                     P.FromMM(20.0), P.FromMM(45.0))):
            if DEBUG:
                own = [int(grid.owner[l][j, i]) for l, i, j in cells]
                print(f"    rewire {netname}: link to ({P.ToMM(pos[0]):.2f},"
                      f"{P.ToMM(pos[1]):.2f}) failed; target cells owners "
                      f"{own[:12]} (code {code})")
            return False
        tree.append((pos, cells))
    return True


def drc_counts(board, project_dir, stem):
    """(unconnected, dangling tracks, clearance/short lines) from a fresh DRC."""
    report = rerun_drc(board, project_dir, stem)
    try:
        text = open(report).read()
    finally:
        shutil.rmtree(os.path.dirname(report), ignore_errors=True)
    clear = sum(1 for line in text.splitlines()
                if line.startswith("[") and ("clearance" in line.lower()
                                             or "short" in line.lower()))
    return text.count("[unconnected_items]"), text.count("[track_dangling]"), clear


def surgery_pair(board, origin, net, tree, target_pos, target_cells, checkpoint,
                 project_dir, stem, base):
    """Iterative rip-up with DRC-gated acceptance: soft-route through the
    cheapest disruption (zero-rip corridors first), remove the foreign items
    it crosses, hard-route the blocked net through the gap, rewire everything
    ripped around the new copper. A candidate is kept only when a fresh DRC
    run shows no regression; otherwise the checkpoint board is restored."""
    grid = FineGrid(board, origin)
    code = board.FindNet(net).GetNetCode()
    edge = edge_mask(grid)
    net_codes = {str(n.GetNetname()): n.GetNetCode()
                 for n in board.GetNetsByName().values()}
    power_codes = [net_codes[k] for k in POWER_NETS if k in net_codes]
    # the net being repaired keeps its own copper passable: a power net's
    # gap must be able to start and end on its existing rail
    other_power = [c for c in power_codes if c != code]
    starts = sorted(c for _, cells in tree for c in cells)
    ripped = []
    ripped_keys = set()
    ripped_info = []  # (key, class, netname, ends, is_stub) captured pre-removal
    extra = np.zeros(grid.owner.shape, bool)  # cells no rip can ever clear
    for attempt in range(12):
        path = None
        for cost in COST_LADDER:
            path = soft_route(grid, code, starts, target_cells, edge, cost=cost,
                              blocked=other_power, extra=extra)
            if path and len(path) <= MAX_PATH:
                break
            path = None
        if not path:
            if DEBUG:
                print(f"    surgery {net}: no soft path (attempt {attempt})")
            break
        copper, halo = path_foreign_cells(grid, path, code, edge)
        track_items = covering_items(board, copper | halo, code, origin)
        # vias count as rip candidates when the path touches their copper or
        # their clearance halo: halo-only contact still blocks the hard route.
        # item_key, not id(): each covering_items call re-wraps the C++ objects
        # in fresh Python proxies, so id() differs between calls.
        via_items = {item_key(it) for it in covering_items(board, copper | halo, code, origin)
                     if it.GetClass() == "PCB_VIA"}
        items = []
        stub_keys = set()
        cover_codes = set()
        for it in track_items:
            k = item_key(it)
            if k in ripped_keys:
                continue
            is_via = it.GetClass() == "PCB_VIA"
            if is_via and k not in via_items:
                continue
            if it.GetNetCode() in power_codes:
                # power tracks stay (rewiring long power rails is unreliable
                # in the dense bands); power vias only when stub-relocatable
                if not is_via or not stub_relocatable(board, grid, it, origin):
                    continue
                stub_keys.add(k)
            elif is_via and not stub_relocatable(board, grid, it, origin):
                # signal chain vias carry net topology: re-placing one after
                # the blocked net took the corridor usually seals the fragment
                continue
            cover_codes.add(it.GetNetCode())
            items.append(it)
        # Foreign cells whose owner has no rip candidate (DNU pad copper, a
        # non-relocatable power via band, ...) can never become free: block
        # them and ask the soft router for a path that avoids them.
        stuck = [(l, i, j) for l, i, j in copper | halo
                 if int(grid.owner[l][j, i]) > 0
                 and int(grid.owner[l][j, i]) not in cover_codes]
        if not items and (copper | halo):
            # no rip candidate touches the path: every touched cell is
            # unrippable (filtered power items, DNU pads, bare halos)
            stuck = list(copper | halo)
        if stuck:
            for l, i, j in stuck:
                extra[l][j, i] = True
            if DEBUG:
                print(f"    surgery {net}: {len(stuck)} unrippable cells, "
                      f"reroute (attempt {attempt})")
            continue
        if not items:
            if DEBUG:
                print(f"    surgery {net}: nothing new to rip (attempt {attempt})")
            break
        if len(ripped) + len(items) > MAX_RIPUP:
            if DEBUG:
                print(f"    surgery {net}: rip-up budget exceeded ({len(items)})")
            break
        for item in items:
            # capture positions before removal: the Python proxy dangles once
            # the C++ item is gone, and re-reading it corrupts the binding.
            k = item_key(item)
            cls = item.GetClass()
            nname = str(item.GetNetname())
            if cls == "PCB_VIA":
                p = item.GetPosition()
                ends = [(p.x, p.y)]
            else:
                s, e = item.GetStart(), item.GetEnd()
                ends = [(s.x, s.y), (e.x, e.y)]
            if DEBUG:
                where = (P.ToMM(ends[0][0]), P.ToMM(ends[0][1]))
                print(f"    surgery {net}: rip {cls} {nname} stub={k in stub_keys} "
                      f"at ({where[0]:.2f},{where[1]:.2f})")
            board.Remove(item)
            ripped.append(item)
            ripped_keys.add(k)
            ripped_info.append((k, cls, nname, ends, k in stub_keys))
        grid = FineGrid(board, origin)
        target_anchors = [(target_pos, target_cells)] if isinstance(target_pos, tuple) or target_pos is None else target_pos
        if not grid.connect_anchors(net, tree, target_anchors):
            if DEBUG:
                print(f"    surgery {net}: hard route failed (attempt {attempt}, "
                      f"{len(ripped)} ripped)")
            continue  # the free gap shifts the next soft route
        grid = FineGrid(board, origin)
        bynet = {}
        for entry in ripped_info:
            bynet.setdefault(entry[2], []).append(entry)
        if not all(rewire_net(board, grid, n, info, origin)
                   for n, info in bynet.items()):
            if DEBUG:
                print(f"    surgery {net}: rewire failed, forbid ripped "
                      f"footprints and retry")
            # the blocked net took the corridor and the fragment cannot be
            # re-linked: restore the checkpoint and hard-block the ripped
            # footprints so the next soft route avoids them entirely.
            board = _load_board(checkpoint)
            for key, cls, nname, ends, is_stub in ripped_info:
                for ex, ey in ends:
                    i = int(round((ex - origin.x) / STEP))
                    j = int(round((ey - origin.y) / STEP))
                    rad = 13 if cls == "PCB_VIA" else 8
                    y0, y1 = max(0, j - rad), min(grid.ny, j + rad + 1)
                    x0, x1 = max(0, i - rad), min(grid.nx, i + rad + 1)
                    extra[:, y0:y1, x0:x1] = True
            ripped = []
            ripped_keys = set()
            ripped_info = []
            grid = FineGrid(board, origin)
            continue
        opens, dangling, clear = drc_counts(board, project_dir, stem)
        if clear == 0 and opens < base[0] and dangling > base[1]:
            rep_trim = rerun_drc(board, project_dir, stem)
            board = trim_dangling_tracks(board, rep_trim, project_dir, stem,
                                         checkpoint + ".trim")
            opens, dangling, clear = drc_counts(board, project_dir, stem)
        if DEBUG:
            print(f"    surgery {net}: attempt {attempt} -> opens {opens} "
                  f"(base {base[0]}), dangling {dangling} (base {base[1]}), "
                  f"clearance {clear}")
        if opens <= base[0] and dangling <= base[1] and clear == 0:
            return True, board
        board = _load_board(checkpoint)
        break
    return False, _load_board(checkpoint)


def _surgery_plane_component(board, origin, netname, comp_anchors, checkpoint,
                             project_dir, stem, base, reach_mm=4.5):
    """Rip-and-rewire surgery specifically for an isolated plane-net pad/component
    (e.g. U17.11 VDDQ, U17.13 GND, U17.25 VPP): soft-routes from the isolated pad
    to ALL legal fresh via sites within `reach_mm`, rips the few blocking signal
    tracks, stitches the pad to a plane via, rewires ripped tracks, and accepts
    ONLY if a fresh KiCad DRC strictly reduces opens with 0 regressions."""
    grid = FineGrid(board, origin)
    net = board.FindNet(netname)
    if net is None:
        return False, _load_board(checkpoint)
    code = net.GetNetCode()
    edge = edge_mask(grid)
    net_codes = {str(n.GetNetname()): n.GetNetCode()
                 for n in board.GetNetsByName().values()}
    power_codes = [net_codes[k] for k in POWER_NETS if k in net_codes]
    other_power = [c for c in power_codes if c != code]
    starts = sorted(c for _, cells in comp_anchors for c in cells)
    if not starts:
        return False, _load_board(checkpoint)

    xs = [c[1] * STEP for c in starts]
    ys = [c[2] * STEP for c in starts]
    view = grid.bounds(min(xs), min(ys), max(xs), max(ys), P.FromMM(reach_mm))
    sy, sx = view[0].start, view[1].start
    src_layers = sorted({c[0] for c in starts})

    ripped = []
    ripped_keys = set()
    ripped_info = []
    extra = np.zeros(grid.owner.shape, bool)

    for attempt in range(10):
        # Fresh legal via sites within reach_mm on the pad's layer (or any layer).
        site_mask = (~grid.holes[view]) & (grid.via_owner[view] == -1)
        tj, ti = np.nonzero(site_mask)
        if len(ti) == 0:
            break
        targets = [(lay, int(i) + sx, int(j) + sy) for lay in src_layers for j, i in zip(tj, ti)]
        path = None
        for cost in COST_LADDER:
            path = soft_route(grid, code, starts, targets, edge, cost=cost,
                              blocked=other_power, extra=extra)
            if path and len(path) <= MAX_PATH:
                break
            path = None
        if not path:
            break

        copper, halo = path_foreign_cells(grid, path, code, edge)
        track_items = covering_items(board, copper | halo, code, origin)
        via_items = {item_key(it) for it in track_items if it.GetClass() == "PCB_VIA"}
        items = []
        stub_keys = set()
        cover_codes = set()
        for it in track_items:
            k = item_key(it)
            if k in ripped_keys:
                continue
            is_via = it.GetClass() == "PCB_VIA"
            if is_via and k not in via_items:
                continue
            if it.GetNetCode() in power_codes:
                if not is_via or not stub_relocatable(board, grid, it, origin):
                    continue
                stub_keys.add(k)
            elif is_via and not stub_relocatable(board, grid, it, origin):
                continue
            cover_codes.add(it.GetNetCode())
            items.append(it)

        stuck = [(l, i, j) for l, i, j in copper | halo
                 if int(grid.owner[l][j, i]) > 0
                 and int(grid.owner[l][j, i]) not in cover_codes]
        if not items and (copper | halo):
            stuck = list(copper | halo)
        if stuck:
            for l, i, j in stuck:
                extra[l][j, i] = True
            continue
        if not items or len(ripped) + len(items) > MAX_RIPUP:
            break

        for item in items:
            k = item_key(item)
            cls = item.GetClass()
            nname = str(item.GetNetname())
            if cls == "PCB_VIA":
                p = item.GetPosition()
                ends = [(p.x, p.y)]
            else:
                s, e = item.GetStart(), item.GetEnd()
                ends = [(s.x, s.y), (e.x, e.y)]
            board.Remove(item)
            ripped.append(item)
            ripped_keys.add(k)
            ripped_info.append((k, cls, nname, ends, k in stub_keys))

        grid = FineGrid(board, origin)
        net = board.FindNet(netname)
        stitched_ok = (
            _stitch_component_to_via(board, grid, net, comp_anchors, multi_layer=False, reach_mm=reach_mm)
            or _stitch_component_to_via(board, grid, net, comp_anchors, multi_layer=True, reach_mm=reach_mm + 2.0)
        )
        if not stitched_ok:
            continue

        grid = FineGrid(board, origin)
        bynet = {}
        for entry in ripped_info:
            bynet.setdefault(entry[2], []).append(entry)
        if not all(rewire_net(board, grid, n, info, origin) for n, info in bynet.items()):
            board = _load_board(checkpoint)
            for key, cls, nname, ends, is_stub in ripped_info:
                for ex, ey in ends:
                    i = int(round((ex - origin.x) / STEP))
                    j = int(round((ey - origin.y) / STEP))
                    rad = 13 if cls == "PCB_VIA" else 8
                    y0, y1 = max(0, j - rad), min(grid.ny, j + rad + 1)
                    x0, x1 = max(0, i - rad), min(grid.nx, i + rad + 1)
                    extra[:, y0:y1, x0:x1] = True
            ripped, ripped_keys, ripped_info = [], set(), []
            grid = FineGrid(board, origin)
            continue

        opens, dangling, clear = drc_counts(board, project_dir, stem)
        if clear == 0 and opens < base[0] and dangling > base[1]:
            rep_trim = rerun_drc(board, project_dir, stem)
            board = trim_dangling_tracks(board, rep_trim, project_dir, stem,
                                         checkpoint + ".trim")
            opens, dangling, clear = drc_counts(board, project_dir, stem)
        if opens < base[0] and dangling <= base[1] and clear == 0:
            return True, board
        board = _load_board(checkpoint)
        break
    return False, _load_board(checkpoint)


def surgery_plane_stitch(board, origin, report, project_dir, stem, tmpdir):
    """Run targeted plane-via rip-and-rewire surgery for any plane-net pad still
    isolated after hard `stitch_plane_opens`."""
    flagged = [n for n in PLANE_NETS if n in flagged_unconnected_nets(report)]
    if not flagged:
        return board
    base = drc_counts(board, project_dir, stem)
    for netname in flagged:
        grid = FineGrid(board, origin)
        comps = board_components(board, grid, netname, unify_plane_vias=True)
        isolated = [c for c in comps if not c["has_via"]]
        for idx, comp in enumerate(isolated):
            comp_key = comp["key"]
            grid = FineGrid(board, origin)
            cur_comps = board_components(board, grid, netname, unify_plane_vias=True)
            cur = next((c for c in cur_comps if c["key"] == comp_key and not c["has_via"]), None)
            if cur is None:
                continue
            cp = f"{tmpdir}/plane-surg-cp.kicad_pcb"
            _save_board(cp, board)
            ok, board = _surgery_plane_component(
                board, origin, netname, cur["anchors"], cp, project_dir, stem, base
            )
            if ok:
                base = drc_counts(board, project_dir, stem)
    return board


def surgery_pass(board, origin, report, project_dir, stem, tmpdir):
    """Deterministic surgery fallback using geometric connected components for
    every net that still has [unconnected_items] after plain repair and plane stitch."""
    flagged = flagged_unconnected_nets(report)
    failures = []
    base = drc_counts(board, project_dir, stem)
    for net in flagged:
        grid = FineGrid(board, origin)
        comps = board_components(board, grid, net, unify_plane_vias=(net in PLANE_NETS))
        if len(comps) < 2:
            # Fallback to globally sorted DRC endpoints if union-find merged them.
            pts = parse_unconnected(report, include_vias=True, order="sorted").get(net, [])
            tree = []
            for point in pts:
                cells = endpoint_cells(grid, point, net)
                if not cells:
                    failures.append((net, point))
                    continue
                pos = (P.FromMM(point[1]), P.FromMM(point[2]), point[5])
                if not tree:
                    tree.append((pos, cells))
                    continue
                if grid.connect(net, tree, cells, lead_end=pos):
                    tree.append((pos, cells))
                    continue
                checkpoint = f"{tmpdir}/surg-cp.kicad_pcb"
                _save_board(checkpoint, board)
                ok, board = surgery_pair(board, origin, net, tree, pos, cells,
                                         checkpoint, project_dir, stem, base)
                if ok:
                    tree.append((pos, cells))
                    grid = FineGrid(board, origin)
                    base = drc_counts(board, project_dir, stem)
                else:
                    failures.append((net, point))
            continue

        # Order components so the largest (most anchors, or plane-via'd) is root tree.
        comps.sort(key=lambda c: (not c["has_via"], -len(c["anchors"]), c["key"]))
        tree = list(comps[0]["anchors"])
        for cidx, comp in enumerate(comps[1:], 1):
            t_anchors = comp["anchors"]
            t_cells = [c for _, cells in t_anchors for c in cells]
            if grid.connect_anchors(net, tree, t_anchors):
                tree.extend(t_anchors)
                base = drc_counts(board, project_dir, stem)
                continue
            checkpoint = f"{tmpdir}/surg-cp.kicad_pcb"
            _save_board(checkpoint, board)
            ok, board = surgery_pair(board, origin, net, tree, t_anchors, t_cells,
                                     checkpoint, project_dir, stem, base)
            if ok:
                tree.extend(t_anchors)
                grid = FineGrid(board, origin)
                base = drc_counts(board, project_dir, stem)
            else:
                failures.append((net, comp["key"]))
    return board, failures


def parse_dangling_tracks(report):
    """Return deterministically sorted [(net, x_mm, y_mm, layer_idx)] from [track_dangling]."""
    text = open(report).read()
    blocks = re.findall(r"\[track_dangling\].*?(?=\n\[|\Z)", text, re.S)
    items = set()
    for block in blocks:
        for m in ITEM.finditer(block):
            if m.group(3):
                lay = LAYER_NAME.get(m.group(4))
                if lay is not None:
                    items.add((m.group(3), float(m.group(1)), float(m.group(2)), lay))
    return sorted(items)


def trim_dangling_tracks(board, report, project_dir, stem, tmpdir):
    """DRC-gated cleanup for any [track_dangling] stub: removes a flagged
    track segment ONLY if removing it strictly reduces [track_dangling]
    without increasing [unconnected_items] or adding clearance errors."""
    os.makedirs(tmpdir, exist_ok=True)  # callers may pass a non-existent subdir
    for round_idx in range(3):
        flagged = parse_dangling_tracks(report)
        if not flagged:
            break
        base = drc_counts(board, project_dir, stem)
        if base[1] == 0:
            break
        removed_any = False
        for idx, (netname, x_mm, y_mm, lay_idx) in enumerate(flagged):
            net = board.FindNet(netname)
            if net is None:
                continue
            code = net.GetNetCode()
            tx, ty = P.FromMM(x_mm), P.FromMM(y_mm)
            layer = LAYERS[lay_idx]
            tol2 = P.FromMM(0.05) ** 2
            cands = []
            for item in board.GetTracks():
                if item.GetClass() != "PCB_TRACK" or item.GetNetCode() != code:
                    continue
                if item.GetLayer() != layer:
                    continue
                s, e = item.GetStart(), item.GetEnd()
                d_end = min((s.x - tx) ** 2 + (s.y - ty) ** 2,
                            (e.x - tx) ** 2 + (e.y - ty) ** 2)
                if d_end <= tol2:
                    length2 = (e.x - s.x) ** 2 + (e.y - s.y) ** 2
                    cands.append((d_end, length2, item_key(item), item))
            if not cands:
                continue
            cands.sort(key=lambda r: (r[0], r[1], r[2]))
            for c_idx, (_, _, _, cand) in enumerate(cands):
                cp = f"{tmpdir}/trim-cp.kicad_pcb"
                _save_board(cp, board)
                board.Remove(cand)
                counts = drc_counts(board, project_dir, stem)
                if counts[0] <= base[0] and counts[1] < base[1] and counts[2] == 0:
                    base = counts
                    removed_any = True
                    break
                board = _load_board(cp)
            if removed_any:
                break
        if not removed_any:
            break
        report = rerun_drc(board, project_dir, stem)
    return board


PRUNE_TOL_NM = 1000  # 1 um coordinate quantization for deterministic nodes
PRUNE_INCLUDE = ("RESET_N", "ALERT_N", "ZQ", "DM", "DQ")
PRUNE_EXCLUDE = ("CK", "DQS", "CA", "CS")


def _prune_net_selected(name):
    """v10-A orphan-net selection: RESET_N/ALERT_N/ZQ*/DM*/DQ* only; CK/DQS/CA/CS
    are always excluded so the validated fly-by tails and SI never move."""
    if name.startswith(PRUNE_EXCLUDE):
        return False
    return any(name.startswith(p) for p in PRUNE_INCLUDE)


def _prune_q(pos):
    return (pos.x // PRUNE_TOL_NM, pos.y // PRUNE_TOL_NM)


def _prune_traces(board, code):
    return sorted((t for t in board.GetTracks()
                   if t.GetClass() == "PCB_TRACK" and t.GetNetCode() == code),
                  key=item_key)


def _prune_pad_boxes(board, netname):
    """Deterministically sorted list of (pad position, half-extents + tol) boxes
    for every pad of the net. Track endpoints land on pad centers (small SMD) or
    on pad edges (long J1 contact pads), so landing is tested against the pad
    bounding box expanded by PRUNE_TOL_NM, not against the exact center."""
    out = []
    for fp in sorted(board.GetFootprints(), key=lambda f: f.GetReference()):
        for p in sorted(fp.Pads(), key=lambda q: q.GetPadName()):
            if p.GetNetname() != netname:
                continue
            pos = p.GetPosition()
            hx = p.GetSizeX() // 2 + PRUNE_TOL_NM
            hy = p.GetSizeY() // 2 + PRUNE_TOL_NM
            out.append((pos, hx, hy))
    return out


def _prune_landed_nodes(pad_boxes, nodes):
    """For each pad box, the sorted list of graph nodes inside it."""
    landed = []
    for pos, hx, hy in pad_boxes:
        hits = sorted(n for n in nodes
                      if abs(n[0] * PRUNE_TOL_NM - pos.x) <= hx
                      and abs(n[1] * PRUNE_TOL_NM - pos.y) <= hy)
        landed.append(hits)
    return landed


def _prune_pt_seg_dist_nm(pt, a, b):
    """Distance (nm, integer math) from point pt to segment a-b."""
    abx, aby = b.x - a.x, b.y - a.y
    apx, apy = pt.x - a.x, pt.y - a.y
    ll = abx * abx + aby * aby
    if ll == 0:
        return (apx * apx + apy * apy) ** 0.5
    t = max(0, min(1, (apx * abx + apy * aby) / ll))
    dx, dy = apx - t * abx, apy - t * aby
    return (dx * dx + dy * dy) ** 0.5


def _prune_touch(sa, ea, sb, eb, tol_nm):
    """True if trace a-b touches trace c-d: shared endpoint or endpoint lying
    on the other segment (pass-through T junctions)."""
    for p, (s, e) in ((sa, (sb, eb)), (ea, (sb, eb)), (sb, (sa, ea)), (eb, (sa, ea))):
        if _prune_pt_seg_dist_nm(p, s, e) <= tol_nm:
            return True
    return False


def _prune_pads_connected(board, code, pad_boxes):
    """Connectivity guard: union-find over the net's PCB_TRACE_T items using
    shared endpoints and endpoint-on-segment contact (1 um tolerance), then BFS
    over the union-find components (PCB_VIA_T are point nodes on trace ends and
    never bridge distinct positions). Every pad must remain in the single
    connected component; a pad landing in no component counts as disconnected
    (conservative -> caller rolls back)."""
    traces = _prune_traces(board, code)
    n = len(traces)
    ends = [(t.GetStart(), t.GetEnd()) for t in traces]
    adj = defaultdict(set)
    for i in range(n):
        for j in range(i + 1, n):
            if _prune_touch(ends[i][0], ends[i][1], ends[j][0], ends[j][1],
                            PRUNE_TOL_NM):
                adj[i].add(j)
                adj[j].add(i)
    # map pads to traces via endpoints inside the pad box (deterministic order)
    pad_starts = []
    for pos, hx, hy in pad_boxes:
        hit = None
        for idx in range(n):
            for p in ends[idx]:
                if abs(p.x - pos.x) <= hx and abs(p.y - pos.y) <= hy:
                    hit = idx
                    break
            if hit is not None:
                break
        if hit is None:
            return False
        pad_starts.append(hit)
    # BFS from the first pad's trace: every other pad trace must be reachable
    seen = {pad_starts[0]}
    stack = [pad_starts[0]]
    while stack:
        cur = stack.pop()
        for nxt in sorted(adj[cur]):
            if nxt not in seen:
                seen.add(nxt)
                stack.append(nxt)
    return all(s in seen for s in pad_starts)


def prune_safe_dead_ends(board, target_nets=None, log=print, tmpdir=None):
    """Deterministic pruning of zero-length tracks, dead-end tracks (free end off
    pad, no via, degree 1, no segment contact) and orphan vias (off pad, <= 1
    touching track) on the target nets only.

    Architecture keeps SWIG handle churn at two board loads: (1) all geometry of
    the target nets is extracted into plain tuples, (2) candidate removal is
    simulated on a touch graph (shared endpoints or endpoint-on-segment within
    PRUNE_TOL_NM) with a BFS that must keep every pad of the net in the single
    connected component, (3) the approved items are removed from the board in one
    pass without re-iterating, (4) the board is saved, reloaded once and every
    net is re-verified; on any verification failure the pre-prune checkpoint is
    restored. Coordinates are quantized to PRUNE_TOL_NM and all keys/lists are
    sorted, so the pass is fully deterministic. Checkpoint files live in the
    caller's tmpdir; no new /tmp directories are created."""
    nets = sorted(n.GetNetname() for n in board.GetNetsByNetcode().values())
    if target_nets is None:
        targets = [n for n in nets if _prune_net_selected(n)]
    else:
        targets = sorted(n for n in nets
                         if n in target_nets and not n.startswith(PRUNE_EXCLUDE))
    before = {d for d in os.listdir("/tmp") if d.startswith("ddr5-")}
    cp_pre = f"{tmpdir}/prune-pre.kicad_pcb" if tmpdir else None
    cp_post = f"{tmpdir}/prune-post.kicad_pcb" if tmpdir else None

    # Phase 1: extract geometry as plain tuples (no SWIG handles retained)
    info = {}
    for netname in targets:
        net = board.FindNet(netname)
        if net is None:
            continue
        code = net.GetNetCode()
        traces = []
        vias = []
        for item in board.GetTracks():
            if item.GetNetCode() != code:
                continue
            if item.GetClass() == "PCB_TRACK":
                s, e = item.GetStart(), item.GetEnd()
                traces.append((item_key(item), item.GetLayer(),
                               (s.x, s.y), (e.x, e.y)))
            elif item.GetClass() == "PCB_VIA":
                p = item.GetPosition()
                vias.append((item_key(item), (p.x, p.y)))
        traces.sort(key=lambda r: r[0])
        vias.sort(key=lambda r: r[0])
        pad_boxes = _prune_pad_boxes(board, netname)
        pad_boxes = sorted(((ref, nm, (p.x, p.y), hx, hy)
                            for ref, nm, p, hx, hy in
                            [(fp.GetReference(), q.GetPadName(), q.GetPosition(),
                              q.GetSizeX() // 2 + PRUNE_TOL_NM,
                              q.GetSizeY() // 2 + PRUNE_TOL_NM)
                             for fp in board.GetFootprints() for q in fp.Pads()
                             if q.GetNetname() == netname]))
        if traces and pad_boxes:
            info[netname] = {"code": code, "traces": traces, "vias": vias,
                             "pad_boxes": pad_boxes}

    # Phase 2: simulate removals on the tuple touch graph
    removal_keys = set()
    blocked = set()
    removed_counts = {n: {"tracks": 0, "vias": 0} for n in targets}

    class Sim:
        def __init__(self, netname):
            d = info[netname]
            self.traces = list(d["traces"])
            self.vias = list(d["vias"])
            self.pad_boxes = d["pad_boxes"]
            self.removed = set()

        def active(self):
            return [t for t in self.traces if t[0] not in self.removed]

        def touches(self, sa, ea, sb, eb):
            for p, (s, e) in ((sa, (sb, eb)), (ea, (sb, eb)),
                              (sb, (sa, ea)), (eb, (sa, ea))):
                if _prune_pt_seg_dist_nm(P.VECTOR2I(*p), P.VECTOR2I(*s),
                                         P.VECTOR2I(*e)) <= PRUNE_TOL_NM:
                    return True
            return False

        def pads_connected(self):
            act = self.active()
            n = len(act)
            adj = defaultdict(set)
            for i in range(n):
                for j in range(i + 1, n):
                    if self.touches(act[i][2], act[i][3], act[j][2], act[j][3]):
                        adj[i].add(j)
                        adj[j].add(i)
            starts = []
            for pos, hx, hy in ((b[2], b[3], b[4]) for b in self.pad_boxes):
                hit = None
                for i, t in enumerate(act):
                    for p in (t[2], t[3]):
                        if abs(p[0] - pos[0]) <= hx and abs(p[1] - pos[1]) <= hy:
                            hit = i
                            break
                    if hit is not None:
                        break
                if hit is None:
                    return False
                starts.append(hit)
            seen = {starts[0]}
            stack = [starts[0]]
            while stack:
                cur = stack.pop()
                for nxt in sorted(adj[cur]):
                    if nxt not in seen:
                        seen.add(nxt)
                        stack.append(nxt)
            return all(s in seen for s in starts)

    for netname in sorted(info):
        sim = Sim(netname)
        while True:
            act = sim.active()
            viact = [v for v in sim.vias if v[0] not in sim.removed]
            pad_boxes = [(P.VECTOR2I(*b[2]), b[3], b[4]) for b in sim.pad_boxes]

            def on_pad(pos):
                return any(abs(pos[0] - b[0].x) <= b[1]
                           and abs(pos[1] - b[0].y) <= b[2] for b in pad_boxes)

            degree = defaultdict(int)
            for t in act:
                degree[_prune_q(P.VECTOR2I(*t[2]))] += 1
                degree[_prune_q(P.VECTOR2I(*t[3]))] += 1
            candidates = []
            for idx, t in enumerate(act):
                key = t[0]
                if key in blocked:
                    continue
                s, e = t[2], t[3]
                if _prune_q(P.VECTOR2I(*s)) == _prune_q(P.VECTOR2I(*e)):
                    candidates.append((0, key))
                    continue
                free = False
                for p in (s, e):
                    pos = P.VECTOR2I(*p)
                    if on_pad(p):
                        continue
                    if any(_prune_q(P.VECTOR2I(*v[1])) == _prune_q(pos)
                           for v in viact):
                        continue
                    if degree[_prune_q(pos)] == 1:
                        free = True
                        break
                if free:
                    candidates.append((1, key))
            for v in viact:
                key = v[0]
                if key in blocked:
                    continue
                if on_pad(v[1]):
                    continue
                vnode = _prune_q(P.VECTOR2I(*v[1]))
                touching = sum(1 for t in act
                               if _prune_q(P.VECTOR2I(*t[2])) == vnode
                               or _prune_q(P.VECTOR2I(*t[3])) == vnode)
                if touching <= 1:
                    candidates.append((2, key))
            if not candidates:
                break
            order, key = min(candidates)
            sim.removed.add(key)
            if sim.pads_connected():
                removed_counts[netname]["tracks" if key[0] == "trk"
                            else "vias"] += 1
                removal_keys.add(key)
            else:
                sim.removed.discard(key)
                blocked.add(key)

    # Phase 3: apply approved removals in one pass (no iteration after Remove)
    victims = [item for item in board.GetTracks() if item_key(item) in removal_keys]
    for item in victims:
        board.Remove(item)
    if cp_pre:
        _save_board(cp_pre, board)

    # Phase 4: save, reload once, re-verify every net; rollback on failure
    result = board
    if cp_post:
        _save_board(cp_post, board)
        result = _load_board(cp_post)
    for netname in sorted(info):
        code = info[netname]["code"]
        pad_boxes = [ (P.VECTOR2I(*b[2]), b[3], b[4]) for b in info[netname]["pad_boxes"] ]
        if not _prune_pads_connected(result, code, pad_boxes):
            log(f"Prune rollback for {netname}: post-prune connectivity failed")
            if cp_pre:
                result = _load_board(cp_pre)
            removal_keys = set()
            removed_counts = {n: {"tracks": 0, "vias": 0} for n in targets}
            break
    after = {d for d in os.listdir("/tmp") if d.startswith("ddr5-")}
    log(f"Prune pass (repair_routes.py): "
        f"{sum(r['tracks'] for r in removed_counts.values())} dead tracks, "
        f"{sum(r['vias'] for r in removed_counts.values())} orphan vias removed; "
        f"temp dirs +{len(after - before)}")
    for netname in targets:
        r = removed_counts[netname]
        if r["tracks"] or r["vias"]:
            log(f"  {netname}: {r['tracks']} tracks, {r['vias']} vias")
    return result, removed_counts


def rerun_drc(board, project_dir, stem):
    """Save the board next to copies of the project rules and run KiCad DRC.
    Deletes temporary board/rules copies right after kicad-cli finishes and
    registers the tempdir for atexit cleanup so /tmp never fills up."""
    directory = tempfile.mkdtemp(prefix="ddr5-drc-")
    _TEMP_DIRS.append(directory)
    board_path = f"{directory}/{stem}.kicad_pcb"
    out = f"{directory}/drc.rpt"
    try:
        _save_board(board_path, board)
        for name in ("kicad_pro", "kicad_dru"):
            shutil.copy(f"{project_dir}/{stem}.{name}", f"{directory}/{stem}.{name}")
        subprocess.run(["kicad-cli", "pcb", "drc", "--refill-zones", "--save-board",
                        "--severity-all", "-o", out, board_path], check=True,
                       stdout=subprocess.DEVNULL)
    except Exception:
        shutil.rmtree(directory, ignore_errors=True)
        raise
    finally:
        for fname in (f"{stem}.kicad_pcb", f"{stem}.kicad_pro", f"{stem}.kicad_dru"):
            fpath = os.path.join(directory, fname)
            if os.path.exists(fpath):
                try:
                    os.remove(fpath)
                except OSError:
                    pass
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", nargs="?",
                        default=str(D.HERE.parent / "hardware" / f"{D.PROJECT}.kicad_pcb"))
    parser.add_argument("-o", "--output", default=None)
    parser.add_argument("-r", "--report",
                        default=str(D.HERE.parent / "docs" / "drc.rpt"))
    args = parser.parse_args()
    import os
    from gen_pcb import ORIGIN
    board_abs = os.path.abspath(args.board)
    board_dir = os.path.dirname(board_abs)
    board_stem = os.path.splitext(os.path.basename(board_abs))[0]
    if os.path.exists(os.path.join(board_dir, f"{board_stem}.kicad_pro")):
        project_dir, stem = board_dir, board_stem
    else:
        project_dir, stem = str(D.HERE.parent / "hardware"), D.PROJECT
    _init_project_rules(project_dir, stem)
    board = _load_board(args.board)
    report = args.report
    if not os.path.exists(report):
        report = rerun_drc(board, project_dir, stem)
    origin = P.VECTOR2I(P.FromMM(ORIGIN[0]), P.FromMM(ORIGIN[1]))
    board, failures = repair(board, origin, report, project_dir, stem)
    out = args.output or args.board
    _save_board(out, board)
    board = _load_board(out)
    report = rerun_drc(board, project_dir, stem)
    tmpdir = tempfile.mkdtemp(prefix="ddr5-surgery-")
    try:
        board = stitch_plane_opens(board, origin, report, project_dir, stem, tmpdir)
        _save_board(out, board)
        report = rerun_drc(board, project_dir, stem)
        board = surgery_plane_stitch(board, origin, report, project_dir, stem, tmpdir)
        _save_board(out, board)
        report = rerun_drc(board, project_dir, stem)
        board, surgery_failures = surgery_pass(board, origin, report, project_dir, stem, tmpdir)
        _save_board(out, board)
        report = rerun_drc(board, project_dir, stem)
        board = trim_dangling_tracks(board, report, project_dir, stem, tmpdir)
        _save_board(out, board)
        board, prune_counts = prune_safe_dead_ends(board, tmpdir=tmpdir)
        _save_board(out, board)
        final = rerun_drc(board, project_dir, stem)
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)
    text = open(final).read()
    opens = text.count("[unconnected_items]")
    dangling = text.count("[via_dangling]")
    tracks = text.count("[track_dangling]")
    summary = (f"Repair pass (repair_routes.py): {len(failures)} unresolved endpoints; "
               f"DRC {opens} unconnected, {dangling} dangling vias, {tracks} dangling tracks\n")
    summary += (f"Surgery pass (repair_routes.py): {len(surgery_failures)} endpoints left; "
                f"DRC {opens} unconnected, {dangling} dangling vias, {tracks} dangling tracks\n")
    summary += (f"Prune pass (repair_routes.py): "
                f"{sum(c['tracks'] for c in prune_counts.values())} dead tracks, "
                f"{sum(c['vias'] for c in prune_counts.values())} orphan vias removed\n")
    with open(D.HERE.parent / "docs" / "routing-log.txt", "a") as log:
        log.write(summary)
    print(f"repair: {len(failures)} unresolved endpoints; "
          f"surgery left {len(surgery_failures)}")
    print(f"DRC now {opens} unconnected, {dangling} dangling vias, {tracks} dangling tracks")
    for net, point in surgery_failures[:20]:
        print(f"  {net}: {point}")


if __name__ == "__main__":
    main()
