"""Write the RDIMM fabrication and assembly package to fab/."""
import os

import design as D
from ddrgen import fab

NOTES = """
DDR4 RDIMM 128 GB 2S4Rx4: fabrication notes (engineering prototype)

1. Board 133.35 x 31.25 mm, 14 copper layers, finished thickness 1.40 +/- 0.10 mm at the contacts.
2. Outer copper 35 um finished, inner copper 15.2 um. Dielectrics from the top: prepreg 0.075 mm and core 0.100 mm in turn,
   seven prepregs and six cores. Dielectric constant 4.2 and 4.6. Return a pressed stackup for approval before production.
3. Layer order: F, GND, SIG2, GND3, SIG4, VDD, SIG6, SIG7, GND8, SIG9, GND10, SIG11, VPP with VTT, B.
4. Impedance coupons with TDR report for the 0.10 mm single tracks and for the clock pairs (0.127 mm track, 0.12 mm gap).
   Computed values are in docs/stackup-and-rules.md. Do not change track widths without approval.
5. Smallest track and clearance 0.10 mm, copper to drill 0.20 mm. Through vias only, 0.30 mm pad with 0.15 mm drill in
   the escape fields and 0.40 mm with 0.20 mm elsewhere. Vias in pads of the register field are filled and capped if used.
6. Contacts: hard gold 0.76 um minimum over 3 um nickel, bevelled edge. ENIG on all other pads.
7. 100 % electrical test against the IPC-D-356 netlist.
"""

if __name__ == "__main__":
    import pcbnew as P
    root = os.path.dirname(D.HERE)
    b = P.LoadBoard(os.path.join(root, "hardware", D.PROJECT + ".kicad_pcb"))
    fab.export(root, D.PROJECT, D.PARTS, NOTES, [b.GetLayerName(l) for l in b.GetEnabledLayers().CuStack()])
