"""Fabrication and assembly outputs of a generated module, from its KiCad files.

export(root, project, parts, notes) fills <root>/fab with Gerbers and drill files
(also zipped), the IPC-D-356 netlist, BOM, placement list, assembly and schematic
PDFs and FAB-NOTES.txt. `parts` are the Part objects of the design module; the edge
connector J1 is bare copper and stays out of the placement list."""
import csv
import glob
import os
import shutil
import subprocess
import zipfile


def run(*cmd):
    subprocess.run(["kicad-cli", *cmd], check=True, stdout=subprocess.DEVNULL)


def export(root, project, parts, notes, copper, describe=None):
    fab = os.path.join(root, "fab")
    ger = os.path.join(fab, "gerbers")
    shutil.rmtree(ger, ignore_errors=True)
    os.makedirs(ger)
    pcb = os.path.join(root, "hardware", project + ".kicad_pcb")
    sch = os.path.join(root, "hardware", project + ".kicad_sch")
    base = os.path.join(fab, project)
    run("pcb", "export", "gerbers", "--subtract-soldermask", "-l",
        ",".join(copper + ["F.Paste", "B.Paste", "F.SilkS", "B.SilkS", "F.Mask", "B.Mask", "Edge.Cuts"]), "-o", ger + "/", pcb)
    run("pcb", "export", "drill", "--format", "excellon", "--excellon-units", "mm", "--excellon-separate-th",
        "--generate-map", "--map-format", "pdf", "-o", ger + "/", pcb)
    for f in glob.glob(os.path.join(ger, "*.pdf")):
        shutil.move(f, os.path.join(fab, os.path.basename(f)))
    run("pcb", "export", "ipcd356", "-o", base + ".d356", pcb)
    run("sch", "export", "pdf", "-o", base + "-schematic.pdf", sch)
    for side, s in (("top", "F"), ("bottom", "B")):
        run("pcb", "export", "pdf", "--mode-single", "--black-and-white", *(["--mirror"] if s == "B" else []),
            "-l", "%s.Fab,%s.Mask,Edge.Cuts" % (s, s), "-o", "%s-assembly-%s.pdf" % (base, side), pcb)
    pos = base + "-pos.csv"
    run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "-o", pos, pcb)
    rows = [r for r in csv.DictReader(open(pos)) if r["Ref"] != "J1"]
    with open(base + "-cpl.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for r in rows:
            w.writerow([r["Ref"], r["PosX"] + "mm", r["PosY"] + "mm", r["Side"].capitalize(), r["Rot"]])
    groups = {}
    for p in parts:
        if p.ref != "J1":
            groups.setdefault((p.value, p.footprint.split(":")[-1], p.mpn), []).append(p.ref)
    with open(base + "-bom.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Value", "Footprint", "MPN", "Qty", "Designators", "Description"])
        for (v, fp, mpn), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
            refs.sort(key=lambda r: (r.rstrip("0123456789"), int("".join(c for c in r if c.isdigit()))))
            w.writerow([v, fp, mpn, len(refs), ",".join(refs), (describe or {}).get(v, "")])
    placed, listed = {r["Ref"] for r in rows}, {r for g in groups.values() for r in g}
    if placed != listed:
        raise SystemExit("BOM and placement differ: %s" % sorted(placed ^ listed))
    with open(os.path.join(fab, "FAB-NOTES.txt"), "w") as f:
        f.write(notes.strip() + "\n")
    with zipfile.ZipFile(base + "-gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(ger)):
            z.write(os.path.join(ger, f), f)
        z.write(os.path.join(fab, "FAB-NOTES.txt"), "FAB-NOTES.txt")
    print("fab package: %d files in gerbers/, %d placed parts, %d BOM lines" % (len(os.listdir(ger)), len(rows), len(groups)))
