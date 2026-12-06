# Production Package — DDR4 UDIMM 16 GB 1Rx8

Ready-to-quote fabrication and SMT assembly outputs exported from
[ddr4_udimm_16gb_1rx8.kicad_pcb](../hardware/ddr4_udimm_16gb_1rx8.kicad_pcb) and
[ddr4_udimm_16gb_1rx8.kicad_sch](../hardware/ddr4_udimm_16gb_1rx8.kicad_sch) via
[`scripts/export_fab.py`](../scripts/export_fab.py).

## File inventory

| File / folder | Purpose |
| --- | --- |
| [`ddr4_udimm_16gb_1rx8-gerbers.zip`](ddr4_udimm_16gb_1rx8-gerbers.zip) | Upload-ready ZIP containing all 8 copper layers, masks, paste, `Edge.Cuts`, `.gbrjob`, Excellon PTH/NPTH drills, and `FAB-NOTES.txt` |
| [`gerbers/`](gerbers/) | Unpacked Gerber X2 and Excellon drill files |
| [`ddr4_udimm_16gb_1rx8.d356`](ddr4_udimm_16gb_1rx8.d356) | IPC-D-356 netlist for bare-board 100% electrical open/short test |
| [`ddr4_udimm_16gb_1rx8-PTH-drill-map.pdf`](ddr4_udimm_16gb_1rx8-PTH-drill-map.pdf) | Plated through-hole (PTH) drill hit map |
| [`ddr4_udimm_16gb_1rx8-NPTH-drill-map.pdf`](ddr4_udimm_16gb_1rx8-NPTH-drill-map.pdf) | Non-plated through-hole (NPTH) drill hit map |
| [`ddr4_udimm_16gb_1rx8-drill-report.txt`](ddr4_udimm_16gb_1rx8-drill-report.txt) | Drill tool count and finished hole size summary |
| [`ddr4_udimm_16gb_1rx8-bom.csv`](ddr4_udimm_16gb_1rx8-bom.csv) | Production BOM with dielectric/voltage specs (`10 V` X7R/X5R MLCCs) and `Populate` flags |
| [`ddr4_udimm_16gb_1rx8-cpl-jlcpcb.csv`](ddr4_udimm_16gb_1rx8-cpl-jlcpcb.csv) | Turn-key SMT Component Placement List (`Designator,Mid X,Mid Y,Layer,Rotation`, `J1` edge fingers excluded) |
| [`ddr4_udimm_16gb_1rx8-pos.csv`](ddr4_udimm_16gb_1rx8-pos.csv) | Standard KiCad centroid file (`mm`) |
| [`ddr4_udimm_16gb_1rx8-assembly-top.pdf`](ddr4_udimm_16gb_1rx8-assembly-top.pdf) | Top-side (`F.Fab` / `F.Courtyard`) assembly drawing |
| [`ddr4_udimm_16gb_1rx8-assembly-bottom.pdf`](ddr4_udimm_16gb_1rx8-assembly-bottom.pdf) | Bottom-side (mirrored `B.Fab` / `B.Courtyard`) assembly drawing |
| [`ddr4_udimm_16gb_1rx8-schematic.pdf`](ddr4_udimm_16gb_1rx8-schematic.pdf) | Full 5-sheet reference schematic PDF |
| [`FAB-NOTES.txt`](FAB-NOTES.txt) | Shop-floor fabrication specification |

## PCB ordering checklist (JLCPCB Custom 8L / PCBWay Advanced / Eurocircuits)

| Setting | Required value |
| --- | --- |
| Layers & thickness | **8 layers**, **`1.40 mm ± 0.10 mm`** (JEDEC MO-309) |
| Material & Tg | FR-4 `Tg >= 150 °C` (or low-loss `FR408HR`/`TU-872SLK` for `> 4000 MT/s` builds) |
| Copper weight | **1 oz outer** (`F.Cu`/`B.Cu`), **0.5 oz inner** (`In1`–`In6`) |
| Min trace / via | `0.10 mm / 0.10 mm`, `0.20 mm` drill / `0.40 mm` via pad (do not modify `0.10 mm` inner-plane clearances) |
| Surface finish | **ENIG + Hard Gold fingers** (`>= 30 µin Au / 120 µin Ni`) |
| Edge bevel | **30° bevel** on gold-finger mating edge (`0.25–0.35 mm` setback) |
| Impedance control | **Yes** — `50 ohm ± 10%` CA/CK (`0.10 mm`), `40 ohm ± 10%` DQ/DM (`0.18/0.21 mm`), `78–80 ohm ± 10%` diff DQS (`0.175 mm` / `0.125 mm` gap) |
| Electrical test | **100% netlist test** against `ddr4_udimm_16gb_1rx8.d356` |

> Request and approve the fabricator's pressed-thickness EQ and TDR coupon report before batch manufacturing.

## SMT assembly & bring-up notes

1. **Stencil:** `0.10–0.12 mm` laser-cut stainless stencil with nano-coating recommended for `0.8 mm` FBGA-78 + `0402` passives.
2. **Gold finger protection:** `J1` (`DDR4_UDIMM_288`) is bare PCB copper/hard-gold (not a placed part); mask fingers with high-temp Kapton tape before paste printing/reflow.
3. **Inspection:** Check A1 orientation on `U1..U4`, `U6..U9` and `U5` (`34AA04-I/ST`) against `assembly-top.pdf` and `assembly-bottom.pdf`; perform **X-ray inspection** on all 8 FBGA-78 DRAMs (see [assembly.md](../docs/assembly.md)).
4. **SPD & qualification:** Flash the `DDR4-2666` or `DDR4-3200` image from `../spd/` per [spd-programming.md](../docs/spd-programming.md) and execute [bring-up.md](../docs/bring-up.md).
