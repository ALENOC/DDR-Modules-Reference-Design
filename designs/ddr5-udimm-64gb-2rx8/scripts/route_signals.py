"""First signal-routing pass for the dual-rank DDR5 UDIMM.

Position and clearance constraints are rasterized onto four signal layers.
The prototype leaves length tuning and coupled-pair routing to a later pass.
"""

import math

import numpy as np
import pcbnew as P

import design as D
from ddrgen.astar_grid import astar

LAYERS = (P.F_Cu, P.In2_Cu, P.In7_Cu, P.B_Cu)
STEP = P.FromMM(0.10)
TRACK = P.FromMM(0.10)
OUTER_SE_TRACK = P.FromMM(0.115)
VIA = P.FromMM(0.40)
CLEAR = P.FromMM(0.125)

DEFAULT_DCOST = [(1, 1, 1), (1, 1.4, 1.2), (1, 1.4, 1.2), (1, 1, 1)]
FANOUT_DCOST = [(2, 1, 1.5), (1, 4.0, 2.5), (4.0, 1, 2.5), (2, 1, 1.5)]
SPINE_DCOST = [(1, 1, 1), (1, 4.0, 2.5), (4.0, 1, 2.5), (1, 1, 1)]
FEED_DCOST = [(1, 1.2, 1.1), (1, 2.5, 1.8), (2.5, 1, 1.8), (1, 1.2, 1.1)]
BUS_TOP_Y_MM = (5.8, 5.4, 5.0, 4.6, 4.2, 3.8, 3.4, 3.0, 2.6, 2.2, 1.8, 1.4, 1.0)
BUS_LOW5_Y_MM = (8.4, 8.0, 7.6, 7.2, 6.8)
BUS_LOW4_Y_MM = (8.2, 7.8, 7.4, 7.0)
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

    def connect(self, name, starts, targets, *,
                dircost=None, extra_cost=None, block_mask=None, via_block=None,
                margins=(P.FromMM(3.0), P.FromMM(12.0)), via_cost=12.0,
                return_path=False):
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
            path = astar(allowed, cost, via,
                         np.full(via.shape, via_cost, np.float32),
                         dc, src, dst, sx, sy)
            if path:
                self._commit(net, path)
                return path if return_path else True
        return None if return_path else False

    def _commit(self, net, path):
        def track(a, b):
            if a == b:
                return
            item = P.PCB_TRACK(self.board)
            item.SetStart(self.position(*a[1:]))
            item.SetEnd(self.position(*b[1:]))
            item.SetWidth(TRACK)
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
    for other_net, other_j in reserved.items():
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


def _route_flyby_inter_dram(grid, pins, failures):
    """Route CA/CK/CS inter-DRAM chains per channel with column-paired risers
    (halving vertical In7.Cu congestion on CA0..CA12) and reserved In2.Cu lanes.
    Returns deferred J1 feed records for Pass 3."""
    by_ch = {"A": [], "B": []}
    for pin, net in pins:
        if not net or not net.startswith(("CA", "CK", "CS")):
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
                        combined = _dedup_cells(group[0] + group[1] + _sample_path(bridge, 3))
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
                        sampled = _sample_path(path, 3)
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
                    net_cells.extend(_sample_path(spath, 5))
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
                    sampled = _sample_path(mpath, 4)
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
                    net_cells.extend(_sample_path(opath, 5))
                else:
                    failures.append(f"{net} segment {seg_idx}")
            first_col_cells[net] = _dedup_cells(first_cells)
            all_net_cells[net] = _dedup_cells(net_cells)
            deferred_feeds.append((ch, pin, net, 150))

    return deferred_feeds, first_spine_taps, first_col_cells, all_net_cells


SIDEBAND_BUSES = ("HSA", "HSDA", "PWR_EN", "PWR_GOOD", "HSCL", "LSCL", "LSDA")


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
                (box.GetEnd().x - box.GetOrigin().x) >= P.FromMM(0.80)
                and (box.GetEnd().y - box.GetOrigin().y) >= P.FromMM(0.80)
            )
            by_fp_net.setdefault((ref, netname), []).append(
                (len(cells), is_large, pin, pad.GetPosition(), cells)
            )
    return by_fp_net


def _path_vertices(path):
    """Return ONLY true KiCad endpoints of `path`: start, end, bend corners, and
    via positions. Branching from true vertices instead of mid-segment points
    prevents collinear mid-segment track_dangling stubs."""
    if not path:
        return []
    if len(path) <= 2:
        return _dedup_cells(list(path))
    verts = [path[0]]
    prev = path[0]
    direction = None
    for cur in path[1:]:
        if cur[0] != prev[0]:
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

    for (ref, pin), (netname, layer, strip, cells) in corridors.items():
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


def _stitch_priority_plane_pads(grid, stitched, anchored_by_fp_net, corridors, pending_pads):
    """Anchor ALL plane pads (GND, VDD, VDDQ, VPP) on U17 and inductors L*
    (including U17.10/13/24 GND, U17.11 VDDQ, U17.25 VPP, L2.2 VDDQ) with per-pad
    QFN exit protection so no plane via or stub blocks any sibling or neighbor pin."""
    by_fp_net = _non_dram_plane_pads(grid)
    # Stitch inductors L* first (away from U17 perimeter), then U17 supply/GND pads.
    def order_key(item):
        ref, netname = item[0]
        return (0 if ref.startswith("L") else 1, 0 if netname != "GND" else 1, ref, netname)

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
            # Per-pad protection: protect ALL other pending QFN pads, even same-net siblings!
            block_mask, via_block = _build_qfn_keepout(
                grid, corridors, pending_pads, skip_pads=((ref, pin),),
                track_pad=1, via_pad=3,
            )
            if _stitch_single_plane_pad(grid, net, pad_pos, cells, reach_mm=4.0,
                                        block_mask=block_mask, via_avoid=via_block):
                anchored_cells.extend(cells)
                stitched.add((ref, pin))
                pending_pads.discard((ref, pin))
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
                   return_tree=False, vertices_only=False):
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
            added = _path_vertices(path) if vertices_only else _sample_path(path, 4)
            tree = _dedup_cells(tree + t_cells + added)
        else:
            failures.append(f"{name} terminal {best_i + 1}")
    return tree if return_tree else None


def _route_global_dram_nets(grid, failures):
    """Route RESET_N and ALERT_N after inter-DRAM CA/CK/CS chains and before J1 feeds:
    pair rank-0/rank-1 vias within each DRAM column first, then MST-connect all nodes
    while staying out of the J1 feed bottleneck where possible."""
    all_xs = D.LANE_X["A"] + D.LANE_X["B"]
    j1_avoid = np.zeros(grid.owner.shape, dtype=np.float32)
    j1_avoid[:, 220:, :] = 4.0

    for name in ("RESET_N", "ALERT_N"):
        dram_vias = list(grid.vias.get(name, ()))
        col_groups = _group_by_column(dram_vias, all_xs, reverse=False)
        dram_terminals = []
        for group in col_groups:
            if len(group) == 2:
                bridge = grid.connect(
                    name, group[0], group[1],
                    margins=(P.FromMM(2.0), P.FromMM(6.0)),
                    return_path=True,
                )
                if bridge:
                    dram_terminals.append(_dedup_cells(group[0] + group[1] + _sample_path(bridge, 3)))
                else:
                    dram_terminals.extend(group)
            else:
                dram_terminals.extend(group)

        pins_for_net = [(part.ref, pin) for part in D.PARTS for pin, net in part.pins.items() if net == name]
        non_dram = [
            grid.terminals[ref, pin] for ref, pin in pins_for_net
            if not (ref.startswith("U") and int(ref[1:]) <= 16)
            and (ref, pin) in grid.terminals
        ]
        terminals = non_dram + dram_terminals
        _route_mst_net(grid, name, terminals, failures, extra_cost=j1_avoid)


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


def _route_j1_feeds(grid, deferred_feeds, first_spine_taps, first_col_cells, all_net_cells, failures):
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
        use_spine = (ch == "A") or (net in ch_b_spine_nets)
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


def _route_pmic_and_sideband(grid, stitched, anchored_by_fp_net, failures):
    """Conflict-free PMIC (U17) + SPD Hub (U18) routing with HARD per-pad radial
    exit corridors (0.60 mm on F.Cu) for every unrouted U17/U18 pin:
    1. All non-J1 local PMIC/hub nets shortest-span first (BOOT_SWC, SW_*,
       VIO_1V0, VDDSPD local, VIN_BULK local).
    2. ALL U17 + L* plane pads (GND, VDD, VDDQ, VPP) with per-pad keep-out.
    3. All 7 sideband buses (HSA, HSDA, PWR_EN, PWR_GOOD, HSCL, LSCL, LSDA).
    4. J1 edge feeds for local rails (VIN_BULK, VDDSPD, etc.).
    5. Stage B plane stitch for remaining passive and U18 plane pads."""
    pos_map = _pad_pos_map(grid)
    corridors = _qfn_pad_exit_corridors(grid, refs=("U17", "U18"), reach_cells=6)
    pending_pads = {k for k in corridors if k not in stitched}

    pmic_local = {}
    pmic_j1 = {}
    for part in D.PARTS:
        ref = part.ref
        if ref.startswith("U") and ref[1:].isdigit() and 1 <= int(ref[1:]) <= 16:
            continue
        for pin, name in part.pins.items():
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
        for k, (n, _, _, _) in corridors.items():
            if n == netname:
                pending_pads.discard(k)

    # Pass 1: all non-J1 local PMIC/hub nets with hard radial exit keep-out on unrouted QFN pins.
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

    # Pass 2: stitch ALL plane pads on L* and U17 (VDDQ, VDD, VPP, GND) per pad.
    _stitch_priority_plane_pads(grid, stitched, anchored_by_fp_net, corridors, pending_pads)

    # Pass 3: Hub I2C & PMIC sideband buses with hard radial exit keep-out on remaining QFN pins.
    for name in SIDEBAND_BUSES:
        pins_for_net = [(part.ref, pin) for part in D.PARTS for pin, net in part.pins.items() if net == name]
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

    # Pass 4: J1 edge feeds for PMIC/hub rails (VIN_BULK, VDDSPD, etc.).
    for name in sorted(pmic_j1.keys()):
        j1_terms = pmic_j1[name]
        tree_cells = local_trees.get(name, [])
        terminals = ([(None, tree_cells)] if tree_cells else []) + j1_terms
        _route_mst_net(
            grid, name, terminals, failures,
            margins=(P.FromMM(4.0), P.FromMM(14.0), P.FromMM(28.0), P.FromMM(40.0)),
            vertices_only=True,
        )

    # Pass 5: Stage B plane stitch for remaining passive and U18 plane pads.
    _stitch_external_plane_pads(grid, stitched, anchored_by_fp_net)


def _track_key(item):
    s, e = item.GetStart(), item.GetEnd()
    return (item.GetNetCode(), item.GetLayer(),
            min(s.x, e.x), min(s.y, e.y), max(s.x, e.x), max(s.y, e.y))


def _widen_outer_se_tracks(board, pre_existing_keys):
    """Widen newly routed F.Cu/B.Cu tracks of 40-ohm single-ended classes
    (DQ*, DM*, CA*, CS*, excluding DQS* differential pairs) from 0.100 mm to
    0.115 mm. Keeps CopperGrid routing bit-identical while centering microstrip
    Z0 near 40 ohm with >= 0.139 mm clearance to all foreign copper."""
    outer_layers = (P.F_Cu, P.B_Cu)
    for item in board.GetTracks():
        if item.GetClass() != "PCB_TRACK":
            continue
        if item.GetLayer() not in outer_layers:
            continue
        if _track_key(item) in pre_existing_keys:
            continue
        name = str(item.GetNetname())
        if name.startswith("DQS"):
            continue
        if name.startswith(("DQ", "DM", "CA", "CS")):
            item.SetWidth(OUTER_SE_TRACK)


def route(board, origin):
    pre_existing = {
        _track_key(item) for item in board.GetTracks()
        if item.GetClass() == "PCB_TRACK"
    }
    grid = CopperGrid(board, origin)
    failures = []
    zq_parts = [part for part in D.PARTS if part.ref.startswith("R") and part.pins["1"].startswith("ZQ_")]
    for part in zq_parts:
        net = part.pins["1"]
        if not grid.connect(net, grid.terminals[part.ref, "1"], grid.vias[net][0]):
            failures.append(net)
    pins = sorted(D.BY_REF["J1"].pins.items(),
                  key=lambda p: (not (p[1] or "").startswith("DQS"), int(p[0])))
    for pin, net in pins:
        if not net or not net.startswith(("DQ", "DM")):
            continue
        tree = grid.terminals["J1", pin]
        targets = tuple(grid.vias[net])
        for branch, terminal in enumerate(targets, 1):
            if grid.connect(net, tree, terminal):
                tree += terminal
            else:
                failures.append(f"{net} branch {branch}")
    deferred_feeds, first_spine_taps, first_col_cells, all_net_cells = _route_flyby_inter_dram(
        grid, pins, failures
    )
    stitched, anchored_by_fp_net = _stitch_thermal_and_inward_plane_pads(grid)
    _route_global_dram_nets(grid, failures)
    _route_j1_feeds(grid, deferred_feeds, first_spine_taps, first_col_cells, all_net_cells, failures)
    _route_pmic_and_sideband(grid, stitched, anchored_by_fp_net, failures)
    _widen_outer_se_tracks(board, pre_existing)
    return failures
