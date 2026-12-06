"""Export production Gerber, drill, IPC-D-356, SMT placement, BOM, and assembly PDFs.

Generates a self-contained manufacturing package in ../fab/ from the routed
KiCad PCB and schematic, including:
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
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import design as D  # noqa: E402

ROOT = os.path.dirname(D.HERE)
HW = os.path.join(ROOT, "hardware")
FAB = os.path.join(ROOT, "fab")
GERBERS = os.path.join(FAB, "gerbers")
PRJ = D.PROJECT
PCB = os.path.join(HW, f"{PRJ}.kicad_pcb")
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

FAB_README = """# Production Package — DDR4 UDIMM 16 GB 1Rx8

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


def write_jlcpcb_cpl(pos_csv, cpl_csv):
    with open(pos_csv, newline="") as fin, open(cpl_csv, "w", newline="") as fout:
        reader = csv.DictReader(fin)
        writer = csv.writer(fout)
        writer.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for row in reader:
            ref = row["Ref"].strip()
            if ref == "J1":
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

    print(f"production package exported to {FAB}")


if __name__ == "__main__":
    main()
