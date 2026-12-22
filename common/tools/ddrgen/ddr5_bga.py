"""Generate the MO-210-AN DDR5 x8 footprint."""

from pathlib import Path

from ddrgen.kicad import num, q
from ddrgen.models3d import URI
from ddrgen.pinouts import ddr5_x8_fbga82 as X8

NAME = "DDR5_FBGA-82_9x11.3mm_P0.8mm"


def write_footprint(path):
    path = Path(path)
    half_w, half_h = X8.BODY_WIDTH / 2, X8.BODY_HEIGHT / 2
    out = [
        f'(footprint {q(NAME)} (version 20260206) (generator "ddrgen") (layer "F.Cu")',
        '  (descr "SK hynix 32 Gb DDR5 x8, 82-ball MO-210-AN")',
        '  (attr smd)',
        '  (property "Reference" "REF**" (at 0 -6.7) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))',
        f'  (property "Value" {q(NAME)} (at 0 6.7) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))',
    ]
    for layer, extra, pen in (("F.Fab", 0, 0.10), ("F.CrtYd", 0.25, 0.05)):
        x, y = num(half_w + extra), num(half_h + extra)
        out.append(f'  (fp_rect (start -{x} -{y}) (end {x} {y}) (stroke (width {pen}) (type default)) '
                   f'(fill no) (layer {q(layer)}))')
    out.append('  (fp_poly (pts (xy -4.5 -5.9) (xy -3.8 -5.9) (xy -4.5 -6.4)) '
               '(stroke (width 0.10) (type default)) (fill yes) (layer "F.SilkS"))')
    for ball in sorted(X8.BALLS, key=lambda pin: (pin[0], int(pin[1:]))):
        x, y = X8.ball_offset(ball)
        out.append(f'  (pad {q(ball)} smd circle (at {num(x)} {num(y)}) (size 0.40 0.40) '
                   '(layers "F.Cu" "F.Mask" "F.Paste"))')
    out += [f'  (model "{URI}{NAME}.step"',
            '    (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0)))', ")"]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(out) + "\n")
