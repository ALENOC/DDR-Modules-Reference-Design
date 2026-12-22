"""Write the DDR5 UDIMM fabrication and assembly package to fab/."""
import design as D
from ddrgen import fab

NOTES = """
DDR5 UDIMM 64 GB 2Rx8: fabrication notes (engineering prototype)

1. Board 133.35 x 31.25 mm, 10 copper layers, finished thickness 1.27 +/- 0.10 mm at the contacts.
2. Nominal stackup (mm): mask 0.010 / F.Cu 0.035 / prepreg 0.052 / In1 0.017 / 0.075 / In2 0.017 / 0.115 / In3 0.017 /
   0.185 / In4 0.017 / 0.190 / In5 0.017 / 0.185 / In6 0.017 / 0.115 / In7 0.017 / 0.075 / In8 0.017 / prepreg 0.052 /
   B.Cu 0.035 / mask 0.010. Dielectric constant 4.1. Return a pressed stackup for approval before production.
3. Controlled impedance, +/- 10 %, coupons with TDR report:
   40 ohm single ended, 0.10 mm track, F.Cu and B.Cu (reference In1, In8), In2 and In7
   75 ohm differential, 0.125 mm track and 0.135 mm gap on F.Cu and B.Cu, 0.115 mm track on In2 and In7
   The 0.18 to 0.19 mm clock tracks on In2 and In7 are intended: do not correct them to 40 or 75 ohm.
4. Smallest track and clearance 0.10 mm, copper to drill 0.20 mm. Vias 0.40 mm pad, 0.20 mm finished drill, plated.
5. Contacts: hard gold 0.76 um minimum over 3 um nickel, bevelled edge. ENIG on all other pads.
6. Laminate Tg 150 C or higher. For use above DDR5-6400 a low-loss laminate (tan d 0.010 or lower) is preferred.
7. 100 % electrical test against the IPC-D-356 netlist. IPC class 2, class 3 annular ring where it fits.
"""

if __name__ == "__main__":
    fab.export(str(D.HERE.parent), D.PROJECT, D.PARTS, NOTES,
               ["F.Cu"] + ["In%d.Cu" % i for i in range(1, 9)] + ["B.Cu"])
