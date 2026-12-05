"""Consolidate collinear tracks and small routing jogs on the DDR4 16 GB PCB."""

from collections import defaultdict
import argparse
import json
import math
from pathlib import Path

import pcbnew as P

import route

MAX_SHORTENING = P.FromMM(0.35)
MAX_JOG = P.FromMM(0.20)


def xy(point):
    return point.x, point.y


def distance(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def point_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_sq = dx * dx + dy * dy
    if not length_sq:
        return distance(p, a)
    t = max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length_sq))
    return distance(p, (a[0] + t * dx, a[1] + t * dy))


def direction(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    g = math.gcd(dx, dy)
    return (dx // g, dy // g) if g else (0, 0)


def octilinear(a, b):
    dx, dy = abs(b[0] - a[0]), abs(b[1] - a[1])
    return not dx or not dy or dx == dy


def doglegs(a, b):
    if octilinear(a, b):
        yield (a, b)
        return
    dx, dy = b[0] - a[0], b[1] - a[1]
    d = min(abs(dx), abs(dy))
    vx = d if dx > 0 else -d
    vy = d if dy > 0 else -d
    yield (a, (a[0] + vx, a[1] + vy), b)
    yield (a, (b[0] - vx, b[1] - vy), b)


def points_between(path, spacing):
    for a, b in zip(path, path[1:]):
        count = max(1, math.ceil(distance(a, b) / spacing))
        for i in range(count + 1):
            t = i / count
            yield a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t


def near_path(path, other, tolerance):
    segments = tuple(zip(other, other[1:]))
    return all(any(point_segment(p, a, b) <= tolerance for a, b in segments)
               for p in points_between(path, P.FromMM(0.10)))


def copper_groups(board):
    groups = defaultdict(list)
    pads = defaultdict(list)
    vias = defaultdict(list)
    for footprint in board.GetFootprints():
        for pad in footprint.Pads():
            pads[pad.GetNetCode()].append(pad)
    for item in board.GetTracks():
        if item.GetClass() == "PCB_VIA":
            vias[item.GetNetCode()].append(item)
        elif item.GetClass() == "PCB_TRACK":
            groups[item.GetNetCode(), item.GetLayer()].append(item)
    return groups, pads, vias


def chains(tracks, pads, vias, layer):
    ends = defaultdict(list)
    for i, t in enumerate(tracks):
        ends[xy(t.GetStart())].append(i)
        ends[xy(t.GetEnd())].append(i)
    anchors = set()
    layer_pads = [pad for pad in pads if pad.IsOnLayer(layer)]
    for t in tracks:
        start, end = xy(t.GetStart()), xy(t.GetEnd())
        tolerance = t.GetWidth() // 2 + MAX_JOG
        for pad in layer_pads:
            box = pad.GetBoundingBox()
            # Keep full pad landings, including edge or mid-segment contacts.
            if (max(start[0], end[0]) + tolerance >= box.GetLeft()
                    and min(start[0], end[0]) - tolerance <= box.GetRight()
                    and max(start[1], end[1]) + tolerance >= box.GetTop()
                    and min(start[1], end[1]) - tolerance <= box.GetBottom()):
                anchors.update((start, end))
        for via in vias:
            if point_segment(xy(via.GetPosition()), start, end) <= (
                    via.GetWidth(P.F_Cu) / 2 + tolerance):
                anchors.update((start, end))
    for node, ids in ends.items():
        if node in anchors:
            continue
        if len(ids) != 2 or tracks[ids[0]].GetWidth() != tracks[ids[-1]].GetWidth():
            anchors.add(node)
            continue
        if any(point_segment(node, xy(t.GetStart()), xy(t.GetEnd())) <= t.GetWidth() / 2
               for i, t in enumerate(tracks) if i not in ids):
            anchors.add(node)
    seen = set()
    for node in sorted(anchors):
        for first in ends[node]:
            if first in seen:
                continue
            points = [node]
            indices = []
            next_id = first
            while next_id not in seen:
                seen.add(next_id)
                indices.append(next_id)
                track = tracks[next_id]
                a, b = xy(track.GetStart()), xy(track.GetEnd())
                end = b if a == points[-1] else a
                points.append(end)
                if end in anchors:
                    break
                next_id = next(i for i in ends[end] if i != next_id)
            if points[-1] != points[0]:
                yield points, indices


def shorten(path, grid, layer, net, width, budget, movable):
    merged = [path[0]]
    for i in range(1, len(path) - 1):
        if direction(merged[-1], path[i]) != direction(path[i], path[i + 1]):
            merged.append(path[i])
    merged.append(path[-1])
    if not movable:
        return merged, 0.0

    step = P.FromMM(route.GRID)
    sx, sy = P.FromMM(route.OX), P.FromMM(route.OY)
    owners = grid.own[route.LAYERS.index(layer)]
    # For jog removal use the conservative grid only on the router's 0.10 mm tracks.
    if width > P.FromMM(route.TW):
        return merged, 0.0
    i = 0
    saved = 0.0
    while i + 2 < len(merged):
        for j in range(min(i + 5, len(merged) - 1), i + 1, -1):
            old = merged[i:j + 1]
            old_length = sum(distance(a, b) for a, b in zip(old, old[1:]))
            if old[0] == old[-1] or old_length > P.FromMM(4):
                continue
            for candidate in doglegs(old[0], old[-1]):
                length = sum(distance(a, b) for a, b in zip(candidate, candidate[1:]))
                delta = old_length - length
                if len(candidate) >= len(old) or delta < -1 or delta + saved > budget:
                    continue
                if not near_path(candidate, old, MAX_JOG) or not near_path(old, candidate, MAX_JOG):
                    continue
                pixels = [(round((x - sx) / step), round((y - sy) / step))
                          for x, y in points_between(candidate, step / 3)]
                if any(not (0 <= x < owners.shape[1] and 0 <= y < owners.shape[0]
                            and owners[y, x] in (-1, net)) for x, y in pixels):
                    continue
                merged[i:j + 1] = candidate
                saved += max(0, delta)
                break
            else:
                continue
            break
        i += 1
    return merged, saved


CHAMFER = (0.20, 0.15, 0.10)   # mm: a square corner is cut back by the largest that fits


def free_along(path, owners, net, width):
    """True when a track of this width along path keeps the clearance of the
    router grid: its centre on cells free for the net, and for a track wider
    than the router's every cell within the extra half width as well."""
    step = P.FromMM(route.GRID)
    sx, sy = P.FromMM(route.OX), P.FromMM(route.OY)
    extra = max(0, math.ceil((width - P.FromMM(route.TW)) / 2 / step))
    for x, y in points_between(path, step / 3):
        cx, cy = round((x - sx) / step), round((y - sy) / step)
        for dy in range(-extra, extra + 1):
            for dx in range(-extra, extra + 1):
                if dx * dx + dy * dy > extra * extra:
                    continue
                i, j = cx + dx, cy + dy
                if not (0 <= i < owners.shape[1] and 0 <= j < owners.shape[0]
                        and owners[j, i] in (-1, net)):
                    return False
    return True


def is_matched(name):
    """Length matched copper keeps its shape: the clock and strobe pairs, and
    the command/address bus of ca_bus.py."""
    return name.startswith(("CK0", "CK1", "DQS")) or name.lstrip("/") in route.D.CA_FLYBY


def unit(d):
    n = math.hypot(*d)
    return (d[0] / n, d[1] / n)


def turn_ok(node, new_dir, others):
    """The directions leaving a node stay at least 135 degrees apart when the
    node joins two tracks (a bend of 45 degrees at most) and at least 90
    degrees apart at a junction."""
    if not others:
        return True
    limit = math.cos(math.radians(135 if len(others) == 1 else 90)) + 1e-6
    a = unit(new_dir)
    for d in others:
        b = unit(d)
        if a[0] * b[0] + a[1] * b[1] > limit:
            return False
    return True


def square_corners(board, grid, passes=4):
    """Square corners where exactly two tracks of one width meet away from
    pads and vias: a 45 degree chamfer when both legs are long enough, else
    the corner moves along the longer leg until the short leg is itself the
    45 degree run. Every change keeps the clearance of the router grid and
    leaves no bend sharper than 45 degrees at the neighbouring nodes."""
    fixed = 0
    for _ in range(passes):
        _, pads, vias = copper_groups(board)
        ends = defaultdict(list)
        for t in board.GetTracks():
            if t.GetClass() == "PCB_TRACK" and t.GetLayer() in route.LAYERS:
                for p in (xy(t.GetStart()), xy(t.GetEnd())):
                    ends[t.GetNetCode(), t.GetLayer(), p].append(t)

        def other_end(t, p):
            a, b = xy(t.GetStart()), xy(t.GetEnd())
            return b if a == p else a

        def leaving(net, layer, node, skip):
            return [(q[0] - node[0], q[1] - node[1])
                    for t in ends[net, layer, node] if t not in skip
                    for q in (other_end(t, node),)]

        def in_part(net, layer, node):
            """The corner lies on the copper of a pad or via of its net."""
            for via in vias[net]:
                if distance(xy(via.GetPosition()), node) <= via.GetWidth(P.F_Cu) / 2:
                    return True
            for pad in pads[net]:
                if not pad.IsOnLayer(layer):
                    continue
                box = pad.GetBoundingBox()
                if box.GetLeft() <= node[0] <= box.GetRight() and box.GetTop() <= node[1] <= box.GetBottom():
                    return True
            return False

        touched = set()
        changed = 0
        for (net, layer, c), ts in sorted(ends.items(), key=lambda kv: (kv[0][0], kv[0][1], kv[0][2])):
            if len(ts) != 2 or c in touched or ts[0].GetWidth() != ts[1].GetWidth():
                continue
            if net <= 0 or is_matched(ts[0].GetNetname()):
                continue
            a, b = other_end(ts[0], c), other_end(ts[1], c)
            if a in touched or b in touched or a == b:
                continue
            u, v = direction(a, c), direction(c, b)
            if (u[0] * v[0] + u[1] * v[1] != 0 or max(map(abs, u + v)) > 1
                    or u == (0, 0) or v == (0, 0)):
                continue
            width = ts[0].GetWidth()
            if in_part(net, layer, c):
                continue
            owners = grid.own[route.LAYERS.index(layer)]
            # per axis extent of each leg (its length when axis aligned)
            su = max(abs(c[0] - a[0]), abs(c[1] - a[1]))
            sv = max(abs(b[0] - c[0]), abs(b[1] - c[1]))
            new = None
            for mm in CHAMFER:
                k = P.FromMM(mm)
                ku = k if 0 in u else round(k / math.sqrt(2))
                kv = k if 0 in v else round(k / math.sqrt(2))
                if 2 * ku > su or 2 * kv > sv:
                    continue
                p = (c[0] - ku * u[0], c[1] - ku * u[1])
                q = (c[0] + kv * v[0], c[1] + kv * v[1])
                if free_along((p, q), owners, net, width):
                    new = ("chamfer", p, q)
                    break
            if new is None:
                if su <= sv:
                    m = (c[0] + su * v[0], c[1] + su * v[1])
                    ok = turn_ok(a, (m[0] - a[0], m[1] - a[1]), leaving(net, layer, a, ts))
                    if m != b:
                        ok = ok and turn_ok(m, (a[0] - m[0], a[1] - m[1]), [(b[0] - m[0], b[1] - m[1])])
                    else:
                        ok = ok and turn_ok(b, (a[0] - b[0], a[1] - b[1]), leaving(net, layer, b, ts))
                else:
                    m = (c[0] - sv * u[0], c[1] - sv * u[1])
                    ok = turn_ok(b, (m[0] - b[0], m[1] - b[1]), leaving(net, layer, b, ts))
                    if m != a:
                        ok = ok and turn_ok(m, (b[0] - m[0], b[1] - m[1]), [(a[0] - m[0], a[1] - m[1])])
                    else:
                        ok = ok and turn_ok(a, (b[0] - a[0], b[1] - a[1]), leaving(net, layer, a, ts))
                if ok and free_along((a, m, b), owners, net, width):
                    new = ("move", m)
            if new is None:
                continue
            ta, tb = ts
            if new[0] == "chamfer":
                _, p, q = new
                for t, e in ((ta, p), (tb, q)):
                    if xy(t.GetStart()) == c:
                        t.SetStart(P.VECTOR2I(*e))
                    else:
                        t.SetEnd(P.VECTOR2I(*e))
                t = P.PCB_TRACK(board)
                t.SetStart(P.VECTOR2I(*p))
                t.SetEnd(P.VECTOR2I(*q))
                t.SetWidth(width)
                t.SetLayer(layer)
                t.SetNet(ta.GetNet())
                board.Add(t)
                for x in (ta, tb, t):
                    grid.add_item(x)
            else:
                m = new[1]
                for t in (ta, tb):
                    if xy(t.GetStart()) == c:
                        t.SetStart(P.VECTOR2I(*m))
                    else:
                        t.SetEnd(P.VECTOR2I(*m))
                for t in (ta, tb):
                    if xy(t.GetStart()) == xy(t.GetEnd()):
                        board.Delete(t)
                    else:
                        grid.add_item(t)
            touched.update((a, b, c))
            changed += 1
        fixed += changed
        if not changed:
            break
    return fixed


def clean(board):
    grid = route.Grid(board)
    groups, pads, vias = copper_groups(board)
    saved_by_net = defaultdict(float)
    consolidated = reshaped = 0
    for (net, layer), tracks in sorted(groups.items()):
        if net <= 0 or layer not in route.LAYERS:
            continue
        name = tracks[0].GetNetname()
        # length matched copper keeps its shape (collinear merges only): the
        # clock and strobe pairs, and the command/address bus of ca_bus.py
        matched = is_matched(name)
        for old, ids in chains(tracks, pads[net], vias[net], layer):
            width = tracks[ids[0]].GetWidth()
            budget = max(0, MAX_SHORTENING - saved_by_net[net])
            new, saved = shorten(old, grid, layer, net, width, budget, not matched)
            if new == old:
                continue
            if len(new) < 2 or len(new) > len(old):
                raise ValueError(f"Invalid track consolidation on {name}")
            for a, b in zip(new, new[1:]):
                t = P.PCB_TRACK(board)
                t.SetStart(P.VECTOR2I(*a))
                t.SetEnd(P.VECTOR2I(*b))
                t.SetWidth(width)
                t.SetLayer(layer)
                t.SetNet(tracks[ids[0]].GetNet())
                board.Add(t)
                grid.add_item(t)
            for i in ids:
                board.Delete(tracks[i])
            saved_by_net[net] += saved
            consolidated += len(old) - len(new)
            if saved:
                reshaped += 1
    return consolidated, reshaped


def remove_unused_vias(board, report):
    """Remove only vias reported as dangling by KiCad on this board."""
    data = json.loads(report.read_text())
    uuids = {item["uuid"] for violation in data["violations"]
             if violation["type"] == "via_dangling" for item in violation["items"]}
    vias = [item for item in board.GetTracks()
            if item.GetClass() == "PCB_VIA" and item.m_Uuid.AsString() in uuids]
    if len(vias) != len(uuids):
        raise ValueError("The DRC report references vias absent from the source board")
    for via in vias:
        board.Delete(via)
    return len(vias)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--unused-vias", type=Path, metavar="DRC_JSON",
                        help="also remove vias marked dangling in a KiCad DRC report")
    args = parser.parse_args()
    board = P.LoadBoard(str(args.source))
    removed, reshaped = clean(board)
    chamfered = square_corners(board, route.Grid(board))
    if args.unused_vias:
        dropped = remove_unused_vias(board, args.unused_vias)
        print(f"Removed {dropped} dangling vias")
    if not P.SaveBoard(str(args.output), board):
        raise SystemExit(f"cannot save {args.output}")
    print(f"Consolidated {removed} segments, shortened {reshaped} paths, chamfered {chamfered} square corners")


if __name__ == "__main__":
    main()
