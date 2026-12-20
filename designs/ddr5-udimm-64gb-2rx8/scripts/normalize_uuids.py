#!/usr/bin/env python3
"""Assign deterministic UUIDs to every board item so regenerated files are
byte-stable across runs. KiCad gives freshly created tracks, footprints and
zones random UUIDs, and the saver writes items ordered by UUID, which churns
the whole file even when the geometry is identical."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import design  # noqa: F401  (design.py puts common/tools, i.e. ddrgen, on sys.path)
import pcbnew as P
from ddrgen.kicad import uid

path = Path(sys.argv[1])
board = P.LoadBoard(str(path))
if board is None:
    raise SystemExit(f"cannot load {path}")

def kiid(uuid_str):
    return P.KIID(uuid_str)

for fp in board.GetFootprints():
    fp.SetUuid(kiid(uid("fp", fp.GetReference())))
    for field in fp.GetFields():
        field.SetUuid(kiid(uid("fld", fp.GetReference(), field.GetName())))
    for n, shape in enumerate(fp.GraphicalItems()):
        shape.SetUuid(kiid(uid("fpgfx", fp.GetReference(), n)))
    for n, pad in enumerate(fp.Pads()):
        pad.SetUuid(kiid(uid("pad", fp.GetReference(), n, pad.GetPadName())))
for zone in board.Zones():
    zone.SetUuid(kiid(uid("zone", zone.GetZoneName(), zone.GetNetname(), str(zone.GetLayer()))))
for n, drawing in enumerate(board.GetDrawings()):
    drawing.SetUuid(kiid(uid("bdraw", n)))
seen_keys = {}
for item in board.GetTracks():
    if isinstance(item, P.PCB_VIA):
        p = item.GetPosition()
        key = ("via", item.GetNetname(), p.x, p.y)
    else:
        s, e = item.GetStart(), item.GetEnd()
        key = ("seg", item.GetNetname(), str(item.GetLayer()), s.x, s.y, e.x, e.y, item.GetWidth())
    n = seen_keys.get(key, 0)
    seen_keys[key] = n + 1
    item.SetUuid(kiid(uid("trk", *key, n)))

P.SaveBoard(str(path), board)
print(f"normalized {len(board.GetFootprints())} footprints, "
      f"{len(board.GetTracks())} tracks, {len(list(board.Zones()))} zones in {path}")
