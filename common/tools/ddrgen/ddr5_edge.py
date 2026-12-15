"""DDR5 UDIMM card-edge footprint and board outline.

Dimensions follow the Advantech AQD-D5V16GN56-HB drawing, page 3, and
Micron DDR5 UDIMM Core, figure 2. Verify fit and milling tolerances on
the target connector before fabrication.
"""

from math import sqrt
from pathlib import Path

from ddrgen.kicad import num, q, uid
from ddrgen.pinouts import ddr5_udimm_288 as EDGE

FOOTPRINT = "DDR5_UDIMM_288_CardEdge"
EDGE_RISE = 0.50
LEFT_RAMP = (36.075, 45.425)
RIGHT_RAMP = (101.525, 110.875)
RAMP_SLOPE = EDGE_RISE / (LEFT_RAMP[1] - LEFT_RAMP[0])
KEY_CHAMFER = 0.20
LATCH_INSET = 2.10
LATCH_RADIUS = 0.65
LATCH_OPENINGS = ((14.60, 17.60), (8.00, 11.00))


def _bottom_edge():
    """Bottom edge segments and the key arch in footprint coordinates."""
    center = EDGE.KEY_CENTER_X
    r = EDGE.KEY_WIDTH / 2
    left, right = center - r, center + r
    shoulder = -EDGE.KEY_DEPTH + r
    points = [
        (0, -EDGE_RISE), (LEFT_RAMP[0], -EDGE_RISE), (LEFT_RAMP[1], 0),
        (left - KEY_CHAMFER, 0), (left, -KEY_CHAMFER), (left, shoulder),
    ]
    yield from _segments(points)
    yield (left, shoulder), (center, -EDGE.KEY_DEPTH), (right, shoulder)
    points = [
        (right, shoulder), (right, -KEY_CHAMFER), (right + KEY_CHAMFER, 0),
        (RIGHT_RAMP[0], 0), (RIGHT_RAMP[1], -EDGE_RISE),
        (EDGE.CARD_LENGTH, -EDGE_RISE),
    ]
    yield from _segments(points)


def _segments(points):
    return zip(points, points[1:])


def _edge_height(x):
    a, b = LEFT_RAMP
    c, d = RIGHT_RAMP
    left_fraction = max(0, min(1, (b - x) / (b - a)))
    right_fraction = max(0, min(1, (x - c) / (d - c)))
    return EDGE_RISE * max(left_fraction, right_fraction)


def _side():
    """One side in board coordinates, from the top left down to the fingers."""
    h = EDGE.CARD_HEIGHT
    r = LATCH_RADIUS
    inner = LATCH_INSET - r
    delta = r / sqrt(2)
    previous = (0, 0)
    for near, far in LATCH_OPENINGS:
        top, bottom = h - far, h - near
        yield previous, (0, top)
        yield (0, top), (inner, top)
        yield (inner, top), (inner + delta, top + r - delta), (LATCH_INSET, top + r)
        yield (LATCH_INSET, top + r), (LATCH_INSET, bottom - r)
        yield (LATCH_INSET, bottom - r), (inner + delta, bottom - r + delta), (inner, bottom)
        yield (inner, bottom), (0, bottom)
        previous = (0, bottom)
    yield previous, (0, h - EDGE_RISE)


def draw_outline(board, origin=(0.0, 0.0)):
    """Add the closed board outline at the origin of its upper left corner."""
    import pcbnew as pcb

    def point(x, y):
        return pcb.VECTOR2I(pcb.FromMM(origin[0] + x), pcb.FromMM(origin[1] + y))

    w, h = EDGE.CARD_LENGTH, EDGE.CARD_HEIGHT
    outline = [((0, 0), (w, 0))]
    for part in _side():
        outline.append(part)
        outline.append(tuple((w - x, y) for x, y in part))
    for part in _bottom_edge():
        outline.append(tuple((x, h + y) for x, y in part))
    for part in outline:
        shape = pcb.PCB_SHAPE(board)
        shape.SetLayer(pcb.Edge_Cuts)
        shape.SetWidth(pcb.FromMM(0.05))
        if len(part) == 2:
            shape.SetShape(pcb.SHAPE_T_SEGMENT)
            shape.SetStart(point(*part[0]))
            shape.SetEnd(point(*part[1]))
        else:
            shape.SetShape(pcb.SHAPE_T_ARC)
            shape.SetArcGeometry(*(point(*p) for p in part))
        board.Add(shape)


def write_footprint(path):
    """Write all 288 contacts. Footprint origin is the lower left card datum."""
    name = FOOTPRINT
    output = [
        f'(footprint {q(name)} (version 20260206) (generator "ddrgen") (layer "F.Cu")',
        '  (descr "288-contact DDR5 UDIMM gold fingers, 0.85 mm pitch")',
        '  (tags "DDR5 UDIMM DIMM card edge gold fingers")',
        '  (attr smd exclude_from_pos_files exclude_from_bom)',
        f'  (property "Reference" "J1" (at {num(EDGE.KEY_CENTER_X)} -5.3) (layer "F.SilkS")'
        ' (effects (font (size 1 1) (thickness 0.15))))',
        f'  (property "Value" {q(name)} (at {num(EDGE.KEY_CENTER_X)} -6.8) (layer "F.Fab")'
        ' (effects (font (size 1 1) (thickness 0.15))))',
    ]
    for side in ("F", "B"):
        output.append(
            f'  (fp_rect (start 2.8 -2.8) (end 130.55 0.05)'
            f' (stroke (width 0.05) (type default)) (fill no) (layer "{side}.CrtYd"))'
        )
    for i, part in enumerate(_bottom_edge()):
        labels = ("start", "end") if len(part) == 2 else ("start", "mid", "end")
        kind = "line" if len(part) == 2 else "arc"
        points = " ".join(
            f"({label} {num(x)} {num(y)})"
            for label, (x, y) in zip(labels, part, strict=True)
        )
        output.append(
            f'  (fp_{kind} {points} (stroke (width 0.1) (type default))'
            f' (layer "Dwgs.User") (uuid {q(uid(name, "edge", i))}))'
        )
    for pin in (1, 144, 145, 288):
        side = "F" if pin <= 144 else "B"
        justify = "" if side == "F" else " (justify mirror)"
        output.append(
            f'  (fp_text user {q(str(pin))} (at {num(EDGE.contact_x(pin))} -3.60)'
            f' (layer "{side}.SilkS") (uuid {q(uid(name, "label", pin))})'
            f' (effects (font (size 0.8 0.8) (thickness 0.12)){justify}))'
        )
    for pin in EDGE.PINS:
        x = EDGE.contact_x(pin)
        half_width = EDGE.CONTACT_WIDTH / 2
        # A rectangular pad needs setback at both its ends on a sloped edge.
        rise = max(_edge_height(x - half_width), _edge_height(x + half_width))
        setback = EDGE.CONTACT_SETBACK
        if any(x + half_width >= a and x - half_width <= b for a, b in (LEFT_RAMP, RIGHT_RAMP)):
            # Convert normal clearance to a vertical offset and allow for rounding.
            setback = setback * sqrt(1 + RAMP_SLOPE**2) + 0.0002
        bottom = -rise - setback
        top = -EDGE.CONTACT_TOP
        side = "F" if pin <= 144 else "B"
        output.append(
            f'  (pad {q(str(pin))} smd rect (at {num(x)} {num((bottom + top) / 2)})'
            f' (size {num(EDGE.CONTACT_WIDTH)} {num(bottom - top)})'
            f' (layers "{side}.Cu" "{side}.Mask") (uuid {q(uid(name, "pad", pin))}))'
        )
    output.append(")")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(output) + "\n", encoding="utf-8")
    return path
