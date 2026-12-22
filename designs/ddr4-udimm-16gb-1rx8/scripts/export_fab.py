"""Export production Gerber, drill, IPC-D-356, SMT placement, BOM, and assembly PDFs.

Generates a self-contained manufacturing package in ../fab/ from the routed
KiCad PCB and schematic, including:
  - fab/fab_jlcpcb:
      - fab/ddr4_udimm_16gb_1rx8-jlcpcb-gerbers.zip Strict RS-274X + Protel extensions + merged Excellon drill (JLCPCB upload)
      - fab/ddr4_udimm_16gb_1rx8-bom-jlcpcb.csv     JLCPCB SMT BOM (Comment,Designator,Footprint,LCSC Part #)
  - fab/gerbers/                            8-layer Gerber X2 + Edge.Cuts + .gbrjob + Excellon PTH/NPTH + FAB-NOTES.txt
  - fab/ddr4_udimm_16gb_1rx8-gerbers.zip    Upload-ready archive of fab/gerbers/
  - fab/ddr4_udimm_16gb_1rx8.d356           IPC-D-356 bare-board electrical test netlist
  - fab/ddr4_udimm_16gb_1rx8-drill-map.pdf  Drill hole map PDF
  - fab/ddr4_udimm_16gb_1rx8-drill-report.txt Drill tool summary report
  - fab/ddr4_udimm_16gb_1rx8-bom.csv        Production BOM with electrical ratings & Populate flag
  - fab/ddr4_udimm_16gb_1rx8-pos.csv        Standard KiCad centroid placement file (mm)
  - fab/ddr4_udimm_16gb_1rx8-cpl-jlcpcb.csv SMT CPL formatted for turn-key PCBA (J1 edge excluded)
  - fab/ddr4_udimm_16gb_1rx8-assembly-top.pdf    Top-side assembly drawing PDF
  - fab/ddr4_udimm_16gb_1rx8-assembly-bottom.pdf Bottom-side (mirrored) assembly drawing PDF
  - fab/ddr4_udimm_16gb_1rx8-schematic.pdf       Full multi-sheet schematic PDF
  - fab/FAB-NOTES.txt                       Shop-floor fabrication notes
  - fab/README.md                           Fabrication and SMT assembly package guide
"""

import csv
import glob
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import build_panel  # noqa: E402
import design as D  # noqa: E402

ROOT = os.path.dirname(D.HERE)
HW = os.path.join(ROOT, "hardware")
FAB = os.path.join(ROOT, "fab")
GERBERS = os.path.join(FAB, "gerbers")
PANEL_FAB = os.path.join(FAB, "panel")
PRJ = D.PROJECT
PCB = os.path.join(HW, f"{PRJ}.kicad_pcb")
PANEL_PCB = os.path.join(HW, f"{PRJ}_panel.kicad_pcb")
SCH = os.path.join(HW, f"{PRJ}.kicad_sch")

BOM_DESCRIPTIONS = {
    "100n": ("MLCC 100nF 10V X7R +-10% 0402 (min 6.3V for 1.35V OC)", "Yes"),
    "1u": ("MLCC 1uF 10V X5R +-10% 0402 (min 6.3V for 1.35V OC)", "Yes"),
    "10u": ("MLCC 10uF 10V X5R +-10% 0603 (min 6.3V for 1.35V OC)", "Yes"),
    "240 1%": ("Thick-film Resistor 240 Ohm 1% 1/16W 0402 (ZQ cal)", "Yes"),
    "39 1%": ("Thick-film Resistor 39 Ohm 1% 1/16W 0402 (CA VTT term)", "Yes"),
    "36 1%": ("Thick-film Resistor 36 Ohm 1% 1/16W 0402 (CK0 term)", "Yes"),
    "75 1%": ("Thick-film Resistor 75 Ohm 1% 1/16W 0402 (CK1 term)", "Yes"),
    D.DRAM_MPN: ("DDR4 SDRAM 16Gb (2Gx8) 3200MT/s FBGA-78 (see docs/dram-alternatives.md)", "Yes"),
    D.SPD_MPN: ("DDR4 SPD EEPROM 4Kb I2C TSSOP-8 (program per docs/spd-programming.md)", "Yes"),
    "DDR4_UDIMM_288": ("288-pin DDR4 UDIMM gold edge fingers (part of bare PCB)", "DNI (PCB Edge)"),
}

JLCPCB_COMMENTS = {
    "100n": "100nF 10V X7R",
    "1u": "1uF 10V X5R",
    "10u": "10uF 10V X5R",
    "240 1%": "240R 1%",
    "39 1%": "39R 1%",
    "36 1%": "36R 1%",
    "75 1%": "75R 1%",
    D.DRAM_MPN: D.DRAM_MPN,
    D.SPD_MPN: D.SPD_MPN,
}

JLCPCB_EXTS = {
    ".gtl", ".g1", ".g2", ".g3", ".g4", ".g5", ".g6", ".gbl",
    ".gts", ".gbs", ".gtp", ".gbp", ".gto", ".gbo", ".gm1", ".drl",
}

FAB_NOTES = """========================================================================
FABRICATION NOTES - DDR4 UDIMM 16 GB 1Rx8 (JEDEC MO-309 / 8-Layer)
========================================================================

1. OUTLINE & DIMENSIONS
   - Board outline: Edge.Cuts Gerber (133.35 x 31.25 mm nominal).
   - Finished board thickness: 1.40 mm +/- 0.10 mm (measured over copper/mask,
     excluding gold-finger plating tolerance, per JEDEC MO-309 UDIMM spec).
   - Route key notch and side latch notches cleanly per Edge.Cuts.

2. 8-LAYER STACKUP & CONTROLLED IMPEDANCE
   - Material: FR-4, Tg >= 150 C (Shengyi S1000-2M, Isola FR408HR, or eq.;
     for >4000 MT/s OC builds, low-loss laminate tan_d <= 0.010 preferred).
   - Copper weight: Outer (F.Cu / B.Cu) 1 oz finished (35 um);
                    Inner (In1.Cu .. In6.Cu) 0.5 oz (15.2 - 17.5 um).
   - Nominal dielectric stackup:
       F.Cu - In1.Cu : 0.068 mm prepreg (1080, er ~ 4.2)
       In1.Cu - In2.Cu: 0.100 mm core (er ~ 4.6)
       In2.Cu - In3.Cu: 0.200 mm prepreg (1080 x2, er ~ 4.2)
       In3.Cu - In4.Cu: 0.090 mm core (er ~ 4.6)
       In4.Cu - In5.Cu: 0.613 mm prepreg (7628 x3, er ~ 4.4)
       In5.Cu - In6.Cu: 0.100 mm core (er ~ 4.6)
       In6.Cu - B.Cu  : 0.068 mm prepreg (1080, er ~ 4.2)
   - Submit fabricator stackup EQ and TDR coupon proposal for approval prior
     to volume production.
   - Required TDR impedance test coupons (provide TDR report with lot):
       * SE 50 Ohm +/- 10%: 0.10 mm tracks on In2 (ref In1), In4 (ref In3),
                            In5 (ref In6), and F.Cu/B.Cu (ref In1/In6).
       * SE 40 Ohm +/- 10%: 0.18 mm tracks on F.Cu/B.Cu and 0.21 mm on In4.
       * Diff 78-80 Ohm +/- 10%: 0.175 mm / 0.125 mm gap (0.30 mm pitch) on B.Cu.

3. TRACE / SPACE / DRILL & SURFACE FINISH
   - Minimum trace / clearance: 0.10 mm / 0.10 mm (preserve 0.10 mm antipad
     webs on inner planes In1.Cu, In3.Cu, In6.Cu - do NOT widen clearances).
   - Through-vias: 0.20 mm finished drill / 0.40 mm pad (tent vias in mask).
   - SMD pads finish: ENIG (Au >= 0.05 um / Ni 3-5 um), lead-free compatible.
   - Edge connector fingers (pins 1-144 top, 145-288 bottom):
       * Hard gold plating: >= 0.76 um (30 uin) Au over >= 3.0 um (120 uin) Ni.
       * Mating edge bevel: 30 deg double-sided bevel, 0.25-0.35 mm setback,
         mask-free chamfer zone on gold fingers.
   - Solder mask: Green LPI both sides per F.Mask / B.Mask.
   - Silkscreen: None (F.SilkS / B.SilkS intentionally omitted).

4. QUALITY & ELECTRICAL TEST
   - Fabrication class: IPC-A-600 Class 2.
   - 100% electrical flying-probe / bed-of-nails open/short test verified
     against provided IPC-D-356 netlist (ddr4_udimm_16gb_1rx8.d356).
"""

PANEL_NOTES = """========================================================================
2-UP PRODUCTION PANEL NOTES - DDR4 UDIMM 16 GB 1Rx8 (151.35 x 71.50 mm)
========================================================================

1. PANEL ARCHITECTURE (2-UP BACK-TO-BACK H-FRAME, TAB-ROUTED)
   - Overall panel size: 151.35 x 71.50 mm (exceeds JLCPCB >= 50 x 50 mm
     gold-finger bevel minimum and >= 70 x 70 mm SMT conveyor minimum).
   - Unit 1 (top half, rotated 180 deg, suffix _1): gold fingers face TOP outer edge.
   - Unit 2 (bottom half, 0 deg, suffix _2): gold fingers face BOTTOM outer edge.
   - Left/right 7.00 mm tooling rails joined by a rigid 5.00 mm central FR-4 spine.
   - NO V-CUTS: 100% tab-routed (2.00 mm slots) to allow clean 30 deg double-sided
     beveling along both outer gold-finger edges.

2. BREAKAWAY TABS & DEPANELING
   - Four 5.00 mm tabs per module along the top non-connector edge ONLY
     (zero tabs near gold fingers, latch notches, or edge passives C2..C9).
   - Each tab has 5 x 0.60 mm NPTH mouse-bites on 0.95 mm pitch (0.35 mm web),
     offset slightly into the routing slot to preserve board edge integrity.
   - Depanel using a routing/hook blade or gentle downward snap away from passive
     components after SMT reflow and X-ray inspection.

3. TOOLING HOLES & OPTICAL FIDUCIALS
   - 4 x 2.00 mm NPTH tooling holes on side rails:
     (3.50, 5.00), (3.50, 66.50), (147.85, 5.00), (147.85, 66.50) mm.
   - 3 asymmetric double-sided global fiducials (1.00 mm ENIG Cu / 3.00 mm mask opening):
     (3.50, 15.00), (3.50, 56.50), (147.85, 19.00) mm.

4. STACKUP, FINISH & ELECTRICAL TEST
   - Same 8-layer 1.40 +/- 0.10 mm controlled-impedance spec as FAB-NOTES.txt.
   - ENIG surface finish + 30 uin hard gold fingers + 30 deg double-sided bevel
     on BOTH outer mating edges (Y = 0.00 and Y = 71.50 mm).
   - 100% electrical netlist test against ddr4_udimm_16gb_1rx8-panel.d356.
"""

FAB_README = """# Production Package, DDR4 UDIMM 16 GB 1Rx8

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
"""


def run(cmd):
    subprocess.run(cmd, check=True)


def write_production_bom(path):
    groups = {}
    for p in D.PARTS:
        fp = p.footprint.split(":")[-1]
        key = (p.value, fp, p.mpn)
        groups.setdefault(key, []).append(p.ref)

    def sort_key(item):
        (val, fp, mpn), refs = item
        return refs[0]

    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Qty", "Value", "Footprint", "Description", "MPN", "Populate", "References"])
        for (val, fp, mpn), refs in sorted(groups.items(), key=sort_key):
            desc_key = mpn or val
            desc, pop = BOM_DESCRIPTIONS.get(desc_key, ("", "Yes"))
            w.writerow([len(refs), val, fp, desc, mpn, pop, " ".join(refs)])


def write_jlcpcb_bom(path, suffixes=("",)):
    groups = {}
    for p in D.PARTS:
        if p.ref == "J1":
            continue
        fp = p.footprint.split(":")[-1]
        key = (p.value, fp, p.mpn)
        for sfx in suffixes:
            groups.setdefault(key, []).append(f"{p.ref}{sfx}")

    def sort_key(item):
        (val, fp, mpn), refs = item
        return refs[0]

    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (val, fp, mpn), refs in sorted(groups.items(), key=sort_key):
            comment = JLCPCB_COMMENTS.get(mpn or val, val)
            w.writerow([comment, ",".join(refs), fp, ""])


def export_jlcpcb_gerber_zip(pcb_path, zip_path):
    with tempfile.TemporaryDirectory() as tmpdir:
        out = tmpdir + "/"
        run([
            "kicad-cli", "pcb", "export", "gerbers",
            "--layers",
            "F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,In5.Cu,In6.Cu,B.Cu,"
            "F.Mask,B.Mask,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,Edge.Cuts",
            "--no-x2", "--no-netlist", "--check-zones",
            "--precision", "6", "-o", out, pcb_path,
        ])
        run([
            "kicad-cli", "pcb", "export", "drill",
            "--format", "excellon", "--excellon-units", "mm",
            "--excellon-zeros-format", "decimal", "--excellon-oval-format", "alternate",
            "-o", out, pcb_path,
        ])
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            for fn in sorted(os.listdir(tmpdir)):
                ext = os.path.splitext(fn)[1].lower()
                full = os.path.join(tmpdir, fn)
                if os.path.isfile(full) and ext in JLCPCB_EXTS:
                    zf.write(full, arcname=fn)


def _is_non_smt_helper(ref):
    return ref == "J1" or ref.startswith(("J1_", "TOOL", "MB", "FID"))


def write_jlcpcb_cpl(pos_csv, cpl_csv):
    with open(pos_csv, newline="") as fin, open(cpl_csv, "w", newline="") as fout:
        reader = csv.DictReader(fin)
        writer = csv.writer(fout)
        writer.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for row in reader:
            ref = row["Ref"].strip()
            if _is_non_smt_helper(ref):
                continue
            side = row["Side"].strip().lower()
            layer = "Top" if side == "top" else "Bottom"
            writer.writerow([
                ref,
                f"{float(row['PosX']):.4f}mm",
                f"{float(row['PosY']):.4f}mm",
                layer,
                f"{float(row['Rot']):.1f}",
            ])


def export_panel_package(panel_pcb):
    if os.path.isdir(PANEL_FAB):
        shutil.rmtree(PANEL_FAB)
    os.makedirs(PANEL_FAB, exist_ok=True)
    pfx = f"{PRJ}-panel"

    export_jlcpcb_gerber_zip(panel_pcb, os.path.join(PANEL_FAB, f"{pfx}-jlcpcb-gerbers.zip"))

    with tempfile.TemporaryDirectory() as tmpdir:
        out = tmpdir + "/"
        run([
            "kicad-cli", "pcb", "export", "gerbers",
            "--layers",
            "F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,In5.Cu,In6.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,Edge.Cuts",
            "--check-zones", "-o", out, panel_pcb,
        ])
        run([
            "kicad-cli", "pcb", "export", "drill",
            "--format", "excellon", "--excellon-units", "mm", "--excellon-separate-th",
            "--generate-report", "--report-path", os.path.join(PANEL_FAB, f"{pfx}-drill-report.txt"),
            "-o", out, panel_pcb,
        ])
        notes_path = os.path.join(PANEL_FAB, "PANEL-NOTES.txt")
        with open(notes_path, "w") as f:
            f.write(PANEL_NOTES)
        shutil.copy2(notes_path, os.path.join(tmpdir, "PANEL-NOTES.txt"))
        with zipfile.ZipFile(
            os.path.join(PANEL_FAB, f"{pfx}-gerbers.zip"), "w", compression=zipfile.ZIP_DEFLATED
        ) as zf:
            for fn in sorted(os.listdir(tmpdir)):
                full = os.path.join(tmpdir, fn)
                if os.path.isfile(full):
                    zf.write(full, arcname=fn)

    run(["kicad-cli", "pcb", "export", "ipcd356", "-o", os.path.join(PANEL_FAB, f"{pfx}.d356"), panel_pcb])

    with tempfile.TemporaryDirectory() as tmpdir:
        pos_csv = os.path.join(tmpdir, f"{pfx}-pos.csv")
        run([
            "kicad-cli", "pcb", "export", "pos",
            "--side", "both", "--smd-only", "--format", "csv", "--units", "mm",
            "-o", pos_csv, panel_pcb,
        ])
        write_jlcpcb_cpl(pos_csv, os.path.join(PANEL_FAB, f"{pfx}-cpl-jlcpcb.csv"))
    write_jlcpcb_bom(os.path.join(PANEL_FAB, f"{pfx}-bom-jlcpcb.csv"), suffixes=("_1", "_2"))

    run([
        "kicad-cli", "pcb", "export", "pdf",
        "--mode-single", "--layers", "F.Fab,F.Courtyard,Edge.Cuts",
        "--sketch-pads-on-fab-layers", "--scale", "0", "--include-border-title", "--black-and-white",
        "-o", os.path.join(PANEL_FAB, f"{pfx}-assembly-top.pdf"), panel_pcb,
    ])
    run([
        "kicad-cli", "pcb", "export", "pdf",
        "--mode-single", "--layers", "B.Fab,B.Courtyard,Edge.Cuts",
        "--mirror", "--sketch-pads-on-fab-layers", "--scale", "0", "--include-border-title", "--black-and-white",
        "-o", os.path.join(PANEL_FAB, f"{pfx}-assembly-bottom.pdf"), panel_pcb,
    ])

    with tempfile.TemporaryDirectory() as tmpdir:
        preview_pdf = os.path.join(tmpdir, "panel-preview.pdf")
        preview_raw = os.path.join(tmpdir, "panel-preview-raw")
        run([
            "kicad-cli", "pcb", "export", "pdf",
            "--mode-single", "--layers", "F.Cu,B.Cu,F.Mask,F.Fab,Edge.Cuts",
            "--scale", "0", "-o", preview_pdf, panel_pcb,
        ])
        run(["pdftoppm", "-png", "-r", "180", "-singlefile", preview_pdf, preview_raw])
        run([
            "magick", preview_raw + ".png",
            "-trim", "+repage", "-bordercolor", "white", "-border", "24",
            os.path.join(PANEL_FAB, "panel-preview.png"),
        ])

    print(f"panel package exported to {PANEL_FAB}")


def main():
    if os.path.isdir(GERBERS):
        shutil.rmtree(GERBERS)
    os.makedirs(GERBERS, exist_ok=True)

    run([
        "kicad-cli", "pcb", "export", "gerbers",
        "--layers", "F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,In5.Cu,In6.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,Edge.Cuts",
        "--subtract-soldermask", "--check-zones",
        "-o", GERBERS + "/", PCB,
    ])

    drill_rpt = os.path.join(FAB, f"{PRJ}-drill-report.txt")
    run([
        "kicad-cli", "pcb", "export", "drill",
        "--format", "excellon", "--excellon-units", "mm", "--excellon-separate-th",
        "--generate-map", "--map-format", "pdf",
        "--generate-report", "--report-path", drill_rpt,
        "-o", GERBERS + "/", PCB,
    ])
    for old_map in glob.glob(os.path.join(FAB, "*drill-map.pdf")):
        os.remove(old_map)
    for pdf_map in glob.glob(os.path.join(GERBERS, "*-drl_map.pdf")):
        tag = "PTH" if "-PTH-" in os.path.basename(pdf_map) else "NPTH"
        shutil.move(pdf_map, os.path.join(FAB, f"{PRJ}-{tag}-drill-map.pdf"))

    run(["kicad-cli", "pcb", "export", "ipcd356", "-o", os.path.join(FAB, f"{PRJ}.d356"), PCB])

    pos_csv = os.path.join(FAB, f"{PRJ}-pos.csv")
    run([
        "kicad-cli", "pcb", "export", "pos",
        "--side", "both", "--smd-only", "--format", "csv", "--units", "mm",
        "-o", pos_csv, PCB,
    ])
    write_jlcpcb_cpl(pos_csv, os.path.join(FAB, f"{PRJ}-cpl-jlcpcb.csv"))
    write_jlcpcb_bom(os.path.join(FAB, f"{PRJ}-bom-jlcpcb.csv"))
    write_production_bom(os.path.join(FAB, f"{PRJ}-bom.csv"))

    run(["kicad-cli", "sch", "export", "pdf", "-o", os.path.join(FAB, f"{PRJ}-schematic.pdf"), SCH])
    run([
        "kicad-cli", "pcb", "export", "pdf",
        "--mode-single", "--layers", "F.Fab,F.Courtyard,Edge.Cuts",
        "--sketch-pads-on-fab-layers", "--scale", "0", "--include-border-title", "--black-and-white",
        "-o", os.path.join(FAB, f"{PRJ}-assembly-top.pdf"), PCB,
    ])
    run([
        "kicad-cli", "pcb", "export", "pdf",
        "--mode-single", "--layers", "B.Fab,B.Courtyard,Edge.Cuts",
        "--mirror", "--sketch-pads-on-fab-layers", "--scale", "0", "--include-border-title", "--black-and-white",
        "-o", os.path.join(FAB, f"{PRJ}-assembly-bottom.pdf"), PCB,
    ])

    fab_notes_path = os.path.join(FAB, "FAB-NOTES.txt")
    with open(fab_notes_path, "w") as f:
        f.write(FAB_NOTES)
    shutil.copy2(fab_notes_path, os.path.join(GERBERS, "FAB-NOTES.txt"))

    with open(os.path.join(FAB, "README.md"), "w") as f:
        f.write(FAB_README)

    zip_path = os.path.join(FAB, f"{PRJ}-gerbers.zip")
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for fn in sorted(os.listdir(GERBERS)):
            full = os.path.join(GERBERS, fn)
            if os.path.isfile(full):
                zf.write(full, arcname=fn)

    export_jlcpcb_gerber_zip(PCB, os.path.join(FAB, f"{PRJ}-jlcpcb-gerbers.zip"))

    panel_pcb = build_panel.build_panel()
    export_panel_package(panel_pcb)

    print(f"production package exported to {FAB}")


if __name__ == "__main__":
    main()
