# Stackup and routing rules

Ten copper layers, 1.27 mm nominal at the contacts. The generator writes the stackup in `scripts/gen_pcb.py`.

| Layer | Role | Copper (mm) | Dielectric to next layer (mm) |
| --- | --- | ---: | ---: |
| F.Cu | BGA escape, DQ, DQS, clock lead-in | 0.035 | 0.052 |
| In1.Cu | Ground plane | 0.017 | 0.075 |
| In2.Cu | Signals: CA, CK0, CS0, DQ | 0.017 | 0.115 |
| In3.Cu | VDD plane | 0.017 | 0.185 |
| In4.Cu | VPP plane | 0.017 | 0.190 |
| In5.Cu | Ground plane | 0.017 | 0.185 |
| In6.Cu | VDDQ plane | 0.017 | 0.115 |
| In7.Cu | Signals: CA, CK1, CS1, DQ | 0.017 | 0.075 |
| In8.Cu | Ground plane | 0.017 | 0.052 |
| B.Cu | BGA escape, DQ, DQS, clock lead-in | 0.035 | |

The dielectric constant is 4.1 in every report. The fabricator has to confirm materials, pressed thickness and
impedance before an order.

| Nets | Width | Impedance (2D solver) |
| --- | ---: | ---: |
| DQ, DM, CA, CS outer / inner | 0.12 / 0.108 mm | 36.6 / 39.6 ohm |
| DQS and clock lead-in, outer / inner | 0.125 / 0.115 mm, 0.135 mm gap | 67 / 70 ohm differential |
| Clock legs between the DRAMs, inner | 0.18 to 0.19 mm, 0.8 mm apart | 28.5 to 29.5 ohm per leg |

Rules: 0.10 mm smallest track, 0.125 mm clearance, 0.10 mm for the wide clock legs, 0.20 mm copper to drill,
0.25 mm copper to card edge, 0.20 mm for the contacts, vias 0.40 mm with a 0.20 mm drill. The custom rules file
needs a unit on every value: without it KiCad drops the file and reports no error.
