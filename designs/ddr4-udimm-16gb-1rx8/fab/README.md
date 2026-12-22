# Production Package, DDR4 UDIMM 16 GB 1Rx8

Ready-to-quote fabrication and SMT assembly outputs exported from
[ddr4_udimm_16gb_1rx8.kicad_pcb](../hardware/ddr4_udimm_16gb_1rx8.kicad_pcb) and
[ddr4_udimm_16gb_1rx8.kicad_sch](../hardware/ddr4_udimm_16gb_1rx8.kicad_sch) via
[`scripts/export_fab.py`](../scripts/export_fab.py).

## File inventory

| File / folder | Purpose |
| --- | --- |
| [`ddr4_udimm_16gb_1rx8-jlcpcb-gerbers.zip`](ddr4_udimm_16gb_1rx8-jlcpcb-gerbers.zip) | **JLCPCB-ready ZIP**: strict RS-274X, Protel extensions (`.gtl`, `.g1`-`.g6`, `.gbl`, `.gts`/`.gbs`, `.gtp`/`.gbp`, `.gto`/`.gbo`, `.gm1`), merged Excellon `.drl`, no X2 / `.gbrjob` / `.txt` |
| [`ddr4_udimm_16gb_1rx8-bom-jlcpcb.csv`](ddr4_udimm_16gb_1rx8-bom-jlcpcb.csv) | **JLCPCB SMT BOM** (`Comment,Designator,Footprint,LCSC Part #`, 113 placed SMT parts matching CPL 1:1) |
| [`ddr4_udimm_16gb_1rx8-cpl-jlcpcb.csv`](ddr4_udimm_16gb_1rx8-cpl-jlcpcb.csv) | Turn-key SMT Component Placement List (`Designator,Mid X,Mid Y,Layer,Rotation`, `J1` edge fingers excluded) |
| [`ddr4_udimm_16gb_1rx8-gerbers.zip`](ddr4_udimm_16gb_1rx8-gerbers.zip) | General fab ZIP (Gerber X2 + `.gbrjob` + separate PTH/NPTH drills + `FAB-NOTES.txt`) |
| [`gerbers/`](gerbers/) | Unpacked Gerber X2 and Excellon drill files |
| [`ddr4_udimm_16gb_1rx8.d356`](ddr4_udimm_16gb_1rx8.d356) | IPC-D-356 netlist for bare-board 100% electrical open/short test |
| [`ddr4_udimm_16gb_1rx8-PTH-drill-map.pdf`](ddr4_udimm_16gb_1rx8-PTH-drill-map.pdf) | Plated through-hole (PTH) drill hit map |
| [`ddr4_udimm_16gb_1rx8-NPTH-drill-map.pdf`](ddr4_udimm_16gb_1rx8-NPTH-drill-map.pdf) | Non-plated through-hole (NPTH) drill hit map |
| [`ddr4_udimm_16gb_1rx8-drill-report.txt`](ddr4_udimm_16gb_1rx8-drill-report.txt) | Drill tool count and finished hole size summary |
| [`ddr4_udimm_16gb_1rx8-bom.csv`](ddr4_udimm_16gb_1rx8-bom.csv) | Production BOM with dielectric/voltage specs (`10 V` X7R/X5R MLCCs) and `Populate` flags |
| [`ddr4_udimm_16gb_1rx8-pos.csv`](ddr4_udimm_16gb_1rx8-pos.csv) | Standard KiCad centroid file (`mm`) |
| [`ddr4_udimm_16gb_1rx8-assembly-top.pdf`](ddr4_udimm_16gb_1rx8-assembly-top.pdf) | Top-side (`F.Fab` / `F.Courtyard`) assembly drawing |
| [`ddr4_udimm_16gb_1rx8-assembly-bottom.pdf`](ddr4_udimm_16gb_1rx8-assembly-bottom.pdf) | Bottom-side (mirrored `B.Fab` / `B.Courtyard`) assembly drawing |
| [`ddr4_udimm_16gb_1rx8-schematic.pdf`](ddr4_udimm_16gb_1rx8-schematic.pdf) | Full 5-sheet reference schematic PDF |
| [`FAB-NOTES.txt`](FAB-NOTES.txt) | Shop-floor fabrication specification |

## JLCPCB quick upload

1. **Bare PCB:** upload [`ddr4_udimm_16gb_1rx8-jlcpcb-gerbers.zip`](ddr4_udimm_16gb_1rx8-jlcpcb-gerbers.zip) directly on JLCPCB (uses RS-274X without X2 headers, Protel extensions, and a merged Excellon `.drl`). Select **8 layers**, **`1.4 mm`** thickness with custom stackup, **ENIG + Gold Fingers (30° bevel)**, and **Impedance Control**.
2. **Optional SMT assembly:** upload [`ddr4_udimm_16gb_1rx8-bom-jlcpcb.csv`](ddr4_udimm_16gb_1rx8-bom-jlcpcb.csv) together with [`ddr4_udimm_16gb_1rx8-cpl-jlcpcb.csv`](ddr4_udimm_16gb_1rx8-cpl-jlcpcb.csv) (exact 1:1 match of all 113 placed SMT components, `J1` excluded). Select in-stock LCSC `10 V` X7R/X5R MLCCs and `1%` `0402` resistors, supply or consign the DDR4 SDRAMs and `34AA04-I/ST`, and verify IC pin-1 orientation in JLCPCB's 3D assembly viewer.

## PCB ordering checklist (JLCPCB Custom 8L / PCBWay Advanced / Eurocircuits)

| Setting | Required value |
| --- | --- |
| Layers & thickness | **8 layers**, **`1.40 mm ± 0.10 mm`** (JEDEC MO-309) |
| Material & Tg | FR-4 `Tg >= 150 °C` (or low-loss `FR408HR`/`TU-872SLK` for `> 4000 MT/s` builds) |
| Copper weight | **1 oz outer** (`F.Cu`/`B.Cu`), **0.5 oz inner** (`In1`-`In6`) |
| Min trace / via | `0.10 mm / 0.10 mm`, `0.20 mm` drill / `0.40 mm` via pad (do not modify `0.10 mm` inner-plane clearances) |
| Surface finish | **ENIG + Hard Gold fingers** (`>= 30 µin Au / 120 µin Ni`) |
| Edge bevel | **30° bevel** on gold-finger mating edge (`0.25 to 0.35 mm` setback) |
| Impedance control | **Yes**, `50 ohm ± 10%` CA/CK (`0.10 mm`), `40 ohm ± 10%` DQ/DM (`0.18/0.21 mm`), `78 to 80 ohm ± 10%` diff DQS (`0.175 mm` / `0.125 mm` gap) |
| Electrical test | **100% netlist test** against `ddr4_udimm_16gb_1rx8.d356` |

> Request and approve the fabricator's pressed-thickness EQ and TDR coupon report before batch manufacturing.

## SMT assembly & bring-up notes

1. **Stencil:** `0.10 to 0.12 mm` laser-cut stainless stencil with nano-coating recommended for `0.8 mm` FBGA-78 + `0402` passives.
2. **Gold finger protection:** `J1` (`DDR4_UDIMM_288`) is bare PCB copper/hard-gold (not a placed part); mask fingers with high-temp Kapton tape before paste printing/reflow.
3. **Inspection:** Check A1 orientation on `U1..U4`, `U6..U9` and `U5` (`34AA04-I/ST`) against `assembly-top.pdf` and `assembly-bottom.pdf`; perform **X-ray inspection** on all 8 FBGA-78 DRAMs (see [assembly.md](../docs/assembly.md)).
4. **SPD & qualification:** Flash the `DDR4-2666` or `DDR4-3200` image from `../spd/` per [spd-programming.md](../docs/spd-programming.md) and execute [bring-up.md](../docs/bring-up.md).

## 2-Up Production Panel (`panel/`)

For panelized bare-PCB fabrication (with **30° gold-finger bevel**) and turn-key **JLCPCB SMT assembly**, a dedicated **2-up back-to-back H-frame panel** (`151.35 × 71.50 mm`) is generated in [`panel/`](panel/) from [ddr4_udimm_16gb_1rx8_panel.kicad_pcb](../hardware/ddr4_udimm_16gb_1rx8_panel.kicad_pcb):

- Both gold-finger edges sit cleanly on the **outer top and outer bottom perimeters** for unobstructed 30° beveling (**no V-cuts**).
- Four `5.00 mm` tab-routed breakaway bridges (`5 × Ø0.60 mm` mouse-bites per tab) attach each DIMM's non-connector edge to a `5.00 mm` central spine between two `7.00 mm` conveyor rails.
- Includes `4 × Ø2.00 mm` NPTH tooling holes and `3` asymmetric double-sided optical fiducials (`1.00 mm` ENIG / `3.00 mm` mask opening).

![2-up DDR4 UDIMM production panel](panel/panel-preview.png)

| Panel file | Purpose |
| --- | --- |
| [`panel/ddr4_udimm_16gb_1rx8-panel-jlcpcb-gerbers.zip`](panel/ddr4_udimm_16gb_1rx8-panel-jlcpcb-gerbers.zip) | **JLCPCB panel Gerber ZIP**: RS-274X, Protel extensions, merged Excellon `.drl` |
| [`panel/ddr4_udimm_16gb_1rx8-panel-bom-jlcpcb.csv`](panel/ddr4_udimm_16gb_1rx8-panel-bom-jlcpcb.csv) | **JLCPCB panel SMT BOM** (226 placed SMT parts across `_1` and `_2`, `J1_*` excluded) |
| [`panel/ddr4_udimm_16gb_1rx8-panel-cpl-jlcpcb.csv`](panel/ddr4_udimm_16gb_1rx8-panel-cpl-jlcpcb.csv) | **JLCPCB panel SMT CPL** (226 components matching BOM 1:1) |
| [`panel/ddr4_udimm_16gb_1rx8-panel-gerbers.zip`](panel/ddr4_udimm_16gb_1rx8-panel-gerbers.zip) | General panel fab ZIP (Gerber X2 + `.gbrjob` + separate PTH/NPTH + `PANEL-NOTES.txt`) |
| [`panel/ddr4_udimm_16gb_1rx8-panel.d356`](panel/ddr4_udimm_16gb_1rx8-panel.d356) | Panel IPC-D-356 bare-board electrical test netlist |
| [`panel/ddr4_udimm_16gb_1rx8-panel-drill-report.txt`](panel/ddr4_udimm_16gb_1rx8-panel-drill-report.txt) | Panel drill tool count summary |
| [`panel/ddr4_udimm_16gb_1rx8-panel-assembly-top.pdf`](panel/ddr4_udimm_16gb_1rx8-panel-assembly-top.pdf) | Top-side panel assembly drawing |
| [`panel/ddr4_udimm_16gb_1rx8-panel-assembly-bottom.pdf`](panel/ddr4_udimm_16gb_1rx8-panel-assembly-bottom.pdf) | Bottom-side (mirrored) panel assembly drawing |
| [`panel/PANEL-NOTES.txt`](panel/PANEL-NOTES.txt) | Panel dimensions, mouse-bites, tooling holes, fiducials, and depaneling spec |
