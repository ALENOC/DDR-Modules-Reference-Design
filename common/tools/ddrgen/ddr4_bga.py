"""Generate the DDR4 device footprints used by the 128 GB RDIMM design.

Two compact ddrgen footprints, written into common/kicad/footprints/ddr_modules.pretty/:
FBGA-78_8x12mm_P0.8mm for the 3DS x4 SDRAM (78 balls, pad 0.40 mm) and
FBGA-253_8x13.5mm_P0.5x0.65mm for the DDR4RCD02 controller (253 balls, pad
0.20 mm). Stock Package_BGA has no 8x12 mm FBGA-78 or FBGA-253 family, so
bga_footprint.py derive() cannot cover these two; both tables come from ddrgen
pinouts.
"""

import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ddrgen.kicad import num, q
from ddrgen.models3d import URI
from ddrgen.pinouts import ddr4_x4_3DS as X4
from ddrgen.pinouts import ddr4_rcd02_253 as RCD02

DRAM = "FBGA-78_8x12mm_P0.8mm"
RCD = "FBGA-253_8x13.5mm_P0.5x0.65mm"
PAD = 0.40
RCD_PAD = 0.20
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                   "kicad", "footprints", "ddr_modules.pretty")


def write_footprint(path, name, table, descr, pad_size=PAD):
    path = Path(path)
    half_w, half_h = table.BODY_WIDTH / 2, table.BODY_HEIGHT / 2
    ref_y = num(-half_h - 1.30)
    val_y = num(half_h + 1.30)
    out = [
        f'(footprint {q(name)} (version 20260206) (generator "ddrgen") (layer "F.Cu")',
        f'  (descr {q(descr)})',
        '  (attr smd)',
        f'  (property "Reference" "REF**" (at 0 {ref_y} 0) (layer "F.SilkS")'
        ' (effects (font (size 1 1) (thickness 0.15))))',
        f'  (property "Value" {q(name)} (at 0 {val_y} 0) (layer "F.Fab")'
        ' (effects (font (size 1 1) (thickness 0.15))))',
    ]
    for layer, extra, pen in (("F.Fab", 0, 0.10), ("F.CrtYd", 0.25, 0.05)):
        x, y = num(half_w + extra), num(half_h + extra)
        out.append(f'  (fp_rect (start -{x} -{y}) (end {x} {y}) '
                   f'(stroke (width {num(pen)}) (type default)) (fill no) (layer {q(layer)}))')
    # orientation marker: row A faces the card contacts, the footprint is
    # mounted rotated 180 degrees on the board.
    mx, my = -half_w, -half_h
    out.append(f'  (fp_poly (pts (xy {num(mx)} {num(my)}) '
               f'(xy {num(mx + PAD)} {num(my)}) '
               f'(xy {num(mx)} {num(my + PAD)})) '
               '(stroke (width 0.10) (type default)) (fill yes) (layer "F.SilkS"))')
    for ball in sorted(table.BALLS, key=lambda pin: (pin[0], int(pin[1:]))):
        x, y = table.ball_offset(ball)
        out.append(f'  (pad {q(ball)} smd circle (at {num(x)} {num(y)}) '
                   f'(size {num(pad_size)} {num(pad_size)}) '
                   '(layers "F.Cu" "F.Mask" "F.Paste"))')
    out += [f'  (model "{URI}{name}.step"',
            '    (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0)))', ")"]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(out) + "\n")
    return path


def main():
    out = Path(OUT)
    write_footprint(out / f"{DRAM}.kicad_mod", DRAM, X4,
                    "Micron 32 Gb DDR4 x4 3DS, 78-ball FBGA 8.0 x 12.0 mm (JEDEC ballout)")
    write_footprint(out / f"{RCD}.kicad_mod", RCD, RCD02,
                    "Micron 4RCD0232K DDR4RCD02, 253-ball FCBGA (JESD82-31A.01 Table 20)",
                    pad_size=RCD_PAD)


if __name__ == "__main__":
    main()
