"""Generate card-edge (gold finger) footprints.

Footprint origin: left card edge (front view) on the lowest point of the card
bottom edge. +x to the right, +y down (KiCad), so contacts sit at negative y.
Front contacts are on F.Cu, back contacts on B.Cu at the same x (the back pin
sits directly behind its front partner). No paste: contacts are hard gold.

The card outline (with the key notch and the curved bottom edge) is drawn by the
board generator from the same pinout module; the footprint only carries a
reference copy of the bottom edge on Dwgs.User.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ddrgen.kicad import num, q, uid  # noqa: E402
from ddrgen.pinouts import ddr4_udimm_288 as udimm  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
LIB = os.path.join(ROOT, "common", "kicad", "footprints", "ddr_modules.pretty")

CONTACT_TOP = 2.60      # contact top above the lowest edge point (all contacts)
CONTACT_GAP = 0.15      # small setback from the (local) card edge; the bevel removes the rest


def edge_polyline(m):
    """Bottom edge polyline (x, y) in footprint coordinates, left to right."""
    a0, a1 = m.RAMP_LEFT
    b0, b1 = m.RAMP_RIGHT
    r = m.EDGE_RISE
    kx0 = m.KEY_CENTER_X - m.KEY_WIDTH / 2
    kx1 = m.KEY_CENTER_X + m.KEY_WIDTH / 2
    return [(0, -r), (a0, -r), (a1, 0), (kx0, 0), "KEY", (kx1, 0), (b0, 0), (b1, -r),
            (m.CARD_LENGTH, -r)]


def ddr4_udimm_288(path):
    m = udimm
    name = "DDR4_UDIMM_288_CardEdge"
    out = []
    out.append(f'(footprint {q(name)} (version 20260206) (generator "ddrgen") '
               f'(generator_version "1.0") (layer "F.Cu")')
    out.append(f'  (descr {q("DDR4 288-pin UDIMM card edge, 0.85 mm pitch, front pins 1-144, back pins 145-288, curved contact edge per JEDEC MO-309 / Micron module drawing")})')
    out.append('  (tags "DDR4 UDIMM DIMM 288 card edge gold finger")')
    out.append(f'  (property "Reference" "J1" (at {num(m.KEY_CENTER_X)} -5.5 0) (layer "F.SilkS") '
               f'(uuid {q(uid(name, "ref"))}) (effects (font (size 1 1) (thickness 0.15))))')
    out.append(f'  (property "Value" {q(name)} (at {num(m.KEY_CENTER_X)} -7 0) (layer "F.Fab") '
               f'(uuid {q(uid(name, "val"))}) (effects (font (size 1 1) (thickness 0.15))))')
    out.append('  (attr smd)')
    # courtyard around the contact field on both sides
    for lay in ("F.CrtYd", "B.CrtYd"):
        out.append(f'  (fp_rect (start 2.6 -{num(CONTACT_TOP + 0.3)}) (end {num(m.CARD_LENGTH - 2.6)} 0.05) '
                   f'(stroke (width 0.05) (type default)) (fill no) (layer {q(lay)}) (uuid {q(uid(name, lay))}))')
    # reference copy of the bottom edge
    pts = [p for p in edge_polyline(m) if p != "KEY"]
    for i in range(len(pts) - 1):
        (x0, y0), (x1, y1) = pts[i], pts[i + 1]
        if abs(x1 - x0) < 1e-9 and abs(y1 - y0) < 1e-9:
            continue
        if x0 == m.KEY_CENTER_X - m.KEY_WIDTH / 2:
            continue  # skip across the key
        out.append(f'  (fp_line (start {num(x0)} {num(y0)}) (end {num(x1)} {num(y1)}) '
                   f'(stroke (width 0.1) (type default)) (layer "Dwgs.User") (uuid {q(uid(name, "edge", i))}))')
    for lab, x in (("1", m.contact_x(1)), ("144", m.contact_x(144))):
        out.append(f'  (fp_text user {q(lab)} (at {num(x)} -{num(CONTACT_TOP + 1.0)} 0) (layer "F.SilkS") '
                   f'(uuid {q(uid(name, "lbl", lab))}) (effects (font (size 0.8 0.8) (thickness 0.12))))')
    for lab, x in (("145", m.contact_x(145)), ("288", m.contact_x(288))):
        out.append(f'  (fp_text user {q(lab)} (at {num(x)} -{num(CONTACT_TOP + 1.0)} 0) (layer "B.SilkS") '
                   f'(uuid {q(uid(name, "lbl", lab))}) (effects (font (size 0.8 0.8) (thickness 0.12)) (justify mirror)))')
    for pin in range(1, 289):
        x = m.contact_x(pin)
        bottom = -(m.edge_rise(x) + CONTACT_GAP)
        top = -CONTACT_TOP
        h = bottom - top
        cy = (top + bottom) / 2
        layers = '"F.Cu" "F.Mask"' if pin <= 144 else '"B.Cu" "B.Mask"'
        out.append(f'  (pad "{pin}" smd rect (at {num(x)} {num(cy)}) (size {num(m.CONTACT_WIDTH)} {num(h)}) '
                   f'(layers {layers}) (uuid {q(uid(name, "pad", pin))}))')
    out.append(")")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")
    return path


def main():
    p = ddr4_udimm_288(os.path.join(LIB, "DDR4_UDIMM_288_CardEdge.kicad_mod"))
    print("wrote", p)


if __name__ == "__main__":
    main()
