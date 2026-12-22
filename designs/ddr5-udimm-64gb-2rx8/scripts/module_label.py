"""Module name on the front silkscreen, centred below the PMIC, and contact numbers clear of vias.
usage: module_label.py <board.kicad_pcb>"""
import os
import sys

import design as D  # noqa: F401  sets the path of ddrgen
import pcbnew as P
from ddrgen import label

LINES = (("DDR5 UDIMM 64GB", 2.2, 0.4, 116.675, 69.4), ("2Rx8 NON-ECC 1.1V", 1.1, 0.18, 116.675, 71.7))


def clear_numbers(b):
    """Shift the contact numbers of J1 to the nearest place where no via breaks a digit."""
    vias = [t for t in b.GetTracks() if t.Type() == P.PCB_VIA_T]
    moved = []
    for d in b.FindFootprintByReference("J1").GraphicalItems():
        if d.GetClass() != "PCB_TEXT" or d.GetLayer() not in (P.F_SilkS, P.B_SilkS):
            continue
        cu = P.F_Cu if d.GetLayer() == P.F_SilkS else P.B_Cu
        at = d.GetPosition()
        at = P.VECTOR2I(at.x, at.y)
        hits = lambda: sum(d.GetEffectiveShape(d.GetLayer()).Collide(v.GetPosition(), v.GetWidth(cu) // 2 + 50000) for v in vias)      # noqa: E731
        steps = sorted(((dx, dy) for dx in range(-12, 13) for dy in range(-12, 3)), key=lambda q: (q[0] ** 2 + q[1] ** 2, q))
        for dx, dy in steps:
            d.SetPosition(P.VECTOR2I(at.x + dx * 100000, at.y + dy * 100000))
            if not hits():
                moved.append("%s by (%.1f, %.1f)" % (d.GetText(), dx / 10, dy / 10))
                break
        else:
            d.SetPosition(at)
    return moved


if __name__ == "__main__":
    path = sys.argv[1]
    pro = os.path.splitext(path)[0] + ".kicad_pro"
    keep = open(pro, "rb").read()
    b = P.LoadBoard(path)
    label.put(b, LINES)
    moved = clear_numbers(b)
    P.SaveBoard(path, b)
    open(pro, "wb").write(keep)                 # SaveBoard rewrites the project settings
    print("label: " + " / ".join(x[0] for x in LINES) + "; contact numbers: " + ", ".join(moved))
