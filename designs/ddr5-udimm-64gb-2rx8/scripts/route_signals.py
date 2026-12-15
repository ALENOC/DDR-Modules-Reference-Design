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
VIA = P.FromMM(0.40)
CLEAR = P.FromMM(0.125)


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
        return P.VECTOR2I(self.origin.x + i * STEP, self.origin.y + j * STEP)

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
            (layer, i + view[1].start, j + view[0].start)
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

    def connect(self, name, starts, targets):
        net = self.board.FindNet(name)
        code = net.GetNetCode()
        if not starts or not targets:
            return False
        for margin in (P.FromMM(3.0), P.FromMM(12.0)):
            pts = starts + targets
            view = self.bounds(min(i for _, i, _ in pts) * STEP, min(j for _, _, j in pts) * STEP,
                               max(i for _, i, _ in pts) * STEP, max(j for _, _, j in pts) * STEP, margin)
            owners = self.owner[(slice(None), *view)]
            allowed = (owners == -1) | (owners == code)
            via_owner = self.via_owner[view]
            via = ~self.holes[view] & ((via_owner == -1) | (via_owner == code))
            sy, sx = view[0].start, view[1].start
            src = [p for p in starts if allowed[p[0], p[2] - sy, p[1] - sx]]
            dst = [p for p in targets if allowed[p[0], p[2] - sy, p[1] - sx]]
            if not src or not dst:
                return False
            path = astar(allowed, np.zeros(allowed.shape, np.float32), via,
                         np.full(via.shape, 12, np.float32),
                         [(1, 1, 1), (1, 1.4, 1.2), (1, 1.4, 1.2), (1, 1, 1)],
                         src, dst, sx, sy)
            if path:
                self._commit(net, path)
                return True
        return False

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
                via = P.PCB_VIA(self.board)
                via.SetPosition(self.position(*prev[1:]))
                via.SetLayerPair(P.F_Cu, P.B_Cu)
                via.SetWidth(VIA)
                via.SetDrill(P.FromMM(0.20))
                via.SetNet(net)
                self.board.Add(via)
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


def route(board, origin):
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
    for pin, net in pins:
        if not net or not net.startswith(("CA", "CK", "CS")):
            continue
        reverse = "_A" in net
        package_nodes = sorted(grid.vias[net], key=lambda cells: cells[0][1], reverse=reverse)
        chain = [grid.terminals["J1", pin], *package_nodes]
        for segment, (start, end) in enumerate(zip(chain, chain[1:]), 1):
            if not grid.connect(net, start, end):
                failures.append(f"{net} segment {segment}")
    # Hub I2C before the PMIC-side buses: HSA/HSDA approach the edge pins
    # through corridors that HSCL and PWR_GOOD would otherwise claim first.
    for name in ("HSA", "HSDA", "RESET_N", "ALERT_N", "PWR_EN", "PWR_GOOD", "HSCL", "LSCL", "LSDA"):
        pins_for_net = [(part.ref, pin) for part in D.PARTS for pin, net in part.pins.items() if net == name]
        terminals = [grid.terminals[ref, pin] for ref, pin in pins_for_net
                     if not (ref.startswith("U") and int(ref[1:]) <= 16)]
        if name in {"RESET_N", "ALERT_N"}:
            terminals.extend(grid.vias[name])
        tree = terminals.pop(0)
        while terminals:
            _, x, y = tree[-1]
            i = min(range(len(terminals)),
                    key=lambda i: abs(terminals[i][0][1] - x) + abs(terminals[i][0][2] - y))
            terminal = terminals.pop(i)
            if grid.connect(name, tree, terminal):
                tree += terminal
            else:
                failures.append(f"{name} terminal {i + 1}")
    return failures
