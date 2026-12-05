# Stackup and routing rules

The 32 GB card carries sixteen BGAs, eight on each side. Every rank 1 package sits right
behind the rank 0 package of the same byte lane, so the two fan-out fields share one area of
the board. Six layers were not enough to route it (the first six layer run left 168
command/address segments open), so this design uses eight layers with five routing layers.

| Layer | Role | Copper (mm) | Dielectric to next layer (mm) |
| --- | --- | ---: | ---: |
| F.Cu | Rank 0 BGAs, routing, ground fill | 0.035 | 0.0994 (prepreg 2116, er 4.16) |
| In1.Cu | Ground plane | 0.0152 | 0.10 (core, er 4.6) |
| In2.Cu | Signals, referenced to In1 | 0.0152 | 0.20 (prepreg 1080 x2, er 4.2) |
| In3.Cu | VDD plane and VTT island | 0.0152 | 0.10 (core, er 4.6) |
| In4.Cu | Signals, referenced to In3 | 0.0152 | 0.54 (prepreg 7628 x3, er 4.4) |
| In5.Cu | Signals, referenced to In6 | 0.0152 | 0.10 (core, er 4.6) |
| In6.Cu | Ground plane | 0.0152 | 0.0994 (prepreg 2116, er 4.16) |
| B.Cu | Rank 1 BGAs, routing, ground fill | 0.035 | |

Nominal thickness 1.40 mm. This is a custom stackup: confirm materials, pressed thickness and
impedance with the fabricator before ordering. In4 and In5 face each other across 0.54 mm,
which keeps broadside coupling low.

## Fan-out

Each ball that needs a via gets one of the interstitial sites around it (0.4 mm, 0.4 mm away).
A site holds one through via, so front and back balls of the same net share it and balls of
different nets never do. The assignment is solved per package pair by
`common/tools/ddrgen/viasites.py` (augmenting path matching, signals and supplies together).
DDR4 address mirroring on rank 1 puts A3/A4, A5/A6, A7/A8, A11/A13, BA0/BA1 and BG0/BG1 on
mirror image balls, so these twelve nets use one via for both packages. The other command
nets have a front and a back via at each position and the fly-by chain visits both.

Both ranks use the same DRAM bit to contact mapping (SPD bytes 60 to 77 describe one map), so
every DQ, DM and DQS net runs from its contact to the rank 0 ball via and continues with a short
link to the rank 1 ball via. The idle rank terminates its stub with its own ODT.

## Widths

Same rules as the 16 GB card: 0.10 mm tracks and 0.10 mm clearance inside the BGA fields and
next to the contacts, DQ and DM widen to 0.21 mm and DQS and CK pairs to 0.175 mm (coupled)
elsewhere; command/address stays 0.10 mm. Vias are 0.40 mm pads with 0.20 mm drills at 0.55 mm
minimum pitch.
