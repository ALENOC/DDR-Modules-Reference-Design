"""Widen the tracks of supply nets as far as the copper of other nets allows.

Every track gets the largest of the given widths that keeps `clear` mm to tracks, vias and pads of other nets on its
layer and `edge` mm to the card edge. Tracks inside a pad row (a track no longer than the pad it leaves) stay as wide as
the pad. Copper areas flow around the wider tracks at the next fill."""
import collections
import math

import pcbnew as P

from ddrgen.tidy import cross, pt_seg, seg_seg

M = 1e6


def _pad_poly(pad, lay):
    q = P.SHAPE_POLY_SET()
    pad.TransformShapeToPolygon(q, lay, 0, 5000, P.ERROR_OUTSIDE)
    c = q.Outline(0)
    return [(c.CPoint(i).x / M, c.CPoint(i).y / M) for i in range(c.PointCount())]


def gap(a, b, items):
    """Copper to copper distance of the line a-b (no width) to the nearest item."""
    best = 9.0
    for kind, g in items:
        if kind == "track":
            d = seg_seg(a, b, g[0], g[1]) - g[2]
        elif kind == "via":
            d = pt_seg(g[0], a, b) - g[1]
        else:
            d = min(seg_seg(a, b, p, q) for p, q in zip(g, g[1:] + g[:1]))
            if any(cross(a, b, p, q) for p, q in zip(g, g[1:] + g[:1])):
                d = 0.0
        best = min(best, d)
    return best


def widen(board, widths, clear=0.13, hole=0.21):
    """widths: {net: (allowed widths in mm, ascending)}. Returns {net: Counter of mm per new width}."""
    out = {}
    tracks = list(board.GetTracks())
    pads = [(p.GetNetname(), p) for f in board.GetFootprints() for p in f.Pads()]
    edges = [(d.GetStart(), d.GetEnd()) for d in board.GetDrawings() if d.GetLayer() == P.Edge_Cuts and d.GetClass() == "PCB_SHAPE"]
    for net, steps in widths.items():
        done = collections.Counter()
        for t in [t for t in tracks if t.GetNetname() == net and t.Type() != P.PCB_VIA_T]:
            lay = t.GetLayer()
            a, b = ((p.x / M, p.y / M) for p in (t.GetStart(), t.GetEnd()))
            box = [min(a[0], b[0]) - 1.2, min(a[1], b[1]) - 1.2, max(a[0], b[0]) + 1.2, max(a[1], b[1]) + 1.2]
            items = []
            for o in tracks:
                if o.GetNetname() == net:
                    continue
                s, e = o.GetStart(), o.GetEnd()
                if max(s.x, e.x) / M < box[0] or min(s.x, e.x) / M > box[2] or max(s.y, e.y) / M < box[1] or min(s.y, e.y) / M > box[3]:
                    continue
                if o.Type() == P.PCB_VIA_T:
                    items.append(("via", ((s.x / M, s.y / M), max(o.GetWidth(lay) / 2 / M, o.GetDrill() / 2 / M + hole - clear))))
                elif o.GetLayer() == lay:
                    items.append(("track", ((s.x / M, s.y / M), (e.x / M, e.y / M), o.GetWidth() / 2 / M)))
            for n, p in pads:
                c = p.GetBoundingBox()
                if n != net and p.IsOnLayer(lay) and not (c.GetRight() / M < box[0] or c.GetLeft() / M > box[2] or
                                                          c.GetBottom() / M < box[1] or c.GetTop() / M > box[3]):
                    items.append(("pad", _pad_poly(p, lay)))
            for s, e in edges:
                items.append(("track", ((s.x / M, s.y / M), (e.x / M, e.y / M), 0.15)))
            room = 2 * (gap(a, b, items) - clear)
            new = max([w for w in steps if w <= room + 1e-6], default=0.0)
            for n, p in pads:                                   # not wider than the pad where it ends
                if n == net and p.IsOnLayer(lay) and any(p.HitTest(P.VECTOR2I(int(x * M), int(y * M))) for x, y in (a, b)):
                    new = min(new, min(p.GetBoundingBox().GetWidth(), p.GetBoundingBox().GetHeight()) / M)
            if new * M > t.GetWidth() + 100:
                t.SetWidth(int(round(new * M)))
            done[round(t.GetWidth() / M, 2)] += t.GetLength() / M
        out[net] = done
    return out
