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


def clean(board):
    grid = route.Grid(board)
    groups, pads, vias = copper_groups(board)
    saved_by_net = defaultdict(float)
    consolidated = reshaped = 0
    for (net, layer), tracks in sorted(groups.items()):
        if net <= 0 or layer not in route.LAYERS:
            continue
        name = tracks[0].GetNetname()
        critical_pair = name.startswith(("CK", "DQS"))
        for old, ids in chains(tracks, pads[net], vias[net], layer):
            width = tracks[ids[0]].GetWidth()
            budget = max(0, MAX_SHORTENING - saved_by_net[net])
            new, saved = shorten(old, grid, layer, net, width, budget, not critical_pair)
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
    if args.unused_vias:
        dropped = remove_unused_vias(board, args.unused_vias)
        print(f"Removed {dropped} dangling vias")
    if not P.SaveBoard(str(args.output), board):
        raise SystemExit(f"cannot save {args.output}")
    print(f"Consolidated {removed} segments, shortened {reshaped} paths")


if __name__ == "__main__":
    main()
