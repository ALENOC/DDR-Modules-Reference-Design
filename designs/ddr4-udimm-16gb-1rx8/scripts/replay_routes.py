"""Apply the checked DDR4 16 GB route repairs to the generated layout."""

import argparse
from collections import Counter, defaultdict
from pathlib import Path
import hashlib
import json

import pcbnew as P


def key(item):
    net = item.GetNetname()
    if item.GetClass() == "PCB_VIA":
        pos = item.GetPosition()
        return ("via", net, pos.x, pos.y, item.GetWidth(P.F_Cu), item.GetDrillValue())
    if item.GetClass() == "PCB_TRACK":
        a, b = item.GetStart(), item.GetEnd()
        coords = sorted(((a.x, a.y), (b.x, b.y)))
        return ("track", net, item.GetLayer(), item.GetWidth(), *coords[0], *coords[1])
    raise ValueError(f"Unexpected copper object {item.GetClass()}")


def fingerprint(items):
    packed = json.dumps(sorted(key(i) for i in items), separators=(",", ":"))
    return hashlib.sha256(packed.encode("utf-8")).hexdigest()


def apply(board, patch):
    by_key = defaultdict(list)
    for item in board.GetTracks():
        by_key[key(item)].append(item)
    removed = Counter(map(tuple, patch["remove"]))
    added = Counter(map(tuple, patch["add"]))
    if fingerprint(board.GetTracks()) != patch["source_sha256"]:
        raise ValueError("The route repair requires the unpatched reference routing")
    nets = {k[1]: board.FindNet(k[1]) for k in added}
    if any(v is None for v in nets.values()):
        raise ValueError("A repair net is absent from the source board")
    for record, count in removed.items():
        for item in by_key[record][:count]:
            board.Delete(item)
    for record, count in sorted(added.items()):
        kind, name, *params = record
        for _ in range(count):
            if kind == "via":
                x, y, width, drill = params
                item = P.PCB_VIA(board)
                item.SetPosition(P.VECTOR2I(x, y))
                item.SetLayerPair(P.F_Cu, P.B_Cu)
                item.SetWidth(width)
                item.SetDrill(drill)
            else:
                layer, width, ax, ay, bx, by = params
                item = P.PCB_TRACK(board)
                item.SetStart(P.VECTOR2I(ax, ay))
                item.SetEnd(P.VECTOR2I(bx, by))
                item.SetLayer(layer)
                item.SetWidth(width)
            item.SetNet(nets[name])
            board.Add(item)
    return sum(removed.values()), sum(added.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    patch = json.loads(Path(__file__).with_name("route-repairs.json").read_text())
    board = P.LoadBoard(str(args.source))
    removed, added = apply(board, patch)
    if not P.SaveBoard(str(args.output), board):
        raise SystemExit(f"cannot save {args.output}")
    print(f"Route repair: replaced {removed} copper items with {added}")


if __name__ == "__main__":
    main()
