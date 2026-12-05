"""Derive DIMM footprints from KiCad stock BGA footprints.

DIMMs pack the DRAM packages about 1.8 mm apart, so the stock 1 mm courtyard
margin is reduced to 0.25 mm. Pads are unchanged (0.42 mm, NSMD per stock lib).
"""

import os
import re

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
LIB = os.path.join(ROOT, "common", "kicad", "footprints", "ddr_modules.pretty")
STOCK = "/usr/share/kicad/footprints/Package_BGA.pretty"


def derive(stock_name, new_name, half_w, half_h, descr):
    s = open(os.path.join(STOCK, stock_name + ".kicad_mod")).read()
    s = s.replace(f'(footprint "{stock_name}"', f'(footprint "{new_name}"', 1)
    s = re.sub(r'\(descr "[^"]*"\)', f'(descr "{descr}")', s, count=1)

    def fix_crtyd(m):
        blk = m.group(0)
        if "CrtYd" not in blk:
            return blk
        blk = re.sub(r"(-?)4\.75\b", lambda k: f"{k.group(1)}{half_w}", blk)
        blk = re.sub(r"(-?)6\.5\b", lambda k: f"{k.group(1)}{half_h}", blk)
        return blk

    s = re.sub(r"\(fp_line\s*\(start[^()]*\)\s*\(end[^()]*\)\s*\(stroke\s*\([^()]*\)\s*\([^()]*\)\s*\)\s*\(layer \"[FB]\.CrtYd\"\)",
               fix_crtyd, s)
    os.makedirs(LIB, exist_ok=True)
    out = os.path.join(LIB, new_name + ".kicad_mod")
    open(out, "w").write(s)
    return out


def main():
    p = derive("FBGA-78_7.5x11mm_Layout2x3x13_P0.8mm", "FBGA-78_7.5x11mm_P0.8mm_DIMM", 4.0, 5.75,
               "JEDEC 78-ball DDR4 x4/x8 FBGA, 7.5x11 mm body, 0.8 mm pitch, pads from KiCad stock "
               "library, courtyard margin 0.25 mm for DIMM placement")
    print("wrote", p)


if __name__ == "__main__":
    main()
