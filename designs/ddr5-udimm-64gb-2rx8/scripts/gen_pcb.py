"""Generate the ten-layer DDR5 placement draft from the checked schematic."""

import json
import os
from pathlib import Path
import subprocess
import tempfile

import pcbnew as P

import design as D
from ddrgen.ddr5_edge import draw_outline
from ddrgen import models3d
from ddrgen.kicad import find, find_all, parse, uid
from gen_library import FP
from power import PMIC_CORNERS
from gen_schematic import SHEETS
from escape import route
from route_signals import route as route_signals

HW = D.HERE.parent / "hardware"
ORIGIN = (50.0, 50.0)
STOCK_FP = Path(os.environ.get("KICAD10_FOOTPRINT_DIR", "/usr/share/kicad/footprints"))
LAYER_NAMES = ("F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "In5.Cu", "In6.Cu", "In7.Cu", "In8.Cu", "B.Cu")
# 1.25 mm finished board, inside the JESD308 UDIMM 1.27 mm +/- 0.10 mm spec:
# copper 2x0.035 + 8x0.017 = 0.206 mm, dielectrics sum to 1.044 mm.
DIELECTRIC_MM = (0.052, 0.075, 0.115, 0.185, 0.190, 0.185, 0.115, 0.075, 0.052)


def read_nets():
    with tempfile.TemporaryDirectory(prefix="ddr5-netlist-") as directory:
        netlist = Path(directory) / "design.net"
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr",
                        "-o", str(netlist), str(HW / f"{D.PROJECT}.kicad_sch")], check=True)
        sections = parse(netlist.read_text())
    actual = {}
    for net in find_all(find(sections, "nets"), "net"):
        name = find(net, "name")[1].lstrip("/")
        for node in find_all(net, "node"):
            actual[find(node, "ref")[1], find(node, "pin")[1]] = name
    expected = {(part.ref, pin): net for part in D.PARTS for pin, net in part.pins.items() if net}
    actual_connected = {k: v for k, v in actual.items() if not v.startswith("unconnected-")}
    if actual_connected != expected:
        diffs = [(k, expected.get(k), actual_connected.get(k))
                 for k in sorted(expected.keys() | actual_connected.keys())
                 if expected.get(k) != actual_connected.get(k)]
        raise ValueError(f"Schematic netlist differs from design: {diffs[:20]}")
    # Deterministic iteration order: kicad-cli netlist emission order is not
    # guaranteed stable across runs, so sort by (ref, pin) before returning.
    return {key: actual[key] for key in sorted(actual)}


def position(x, y):
    return P.VECTOR2I(P.FromMM(ORIGIN[0] + x), P.FromMM(ORIGIN[1] + y))


def place(board, nets):
    board_nets = {}
    for name in sorted(set(nets.values())):
        net_info = P.NETINFO_ITEM(board, name)
        board.Add(net_info)
        board_nets[name] = net_info
    sheet_titles = {key: title for key, title, _ in SHEETS}
    for part in D.PARTS:
        lib, name = part.footprint.split(":")
        lib_path = FP if lib == "ddr5_modules" else STOCK_FP / (lib + ".pretty")
        footprint = P.FootprintLoad(str(lib_path), name)
        if footprint is None:
            raise ValueError(f"Unknown footprint {part.footprint}")
        pad_names = {pad.GetNumber() for pad in footprint.Pads() if pad.GetNumber()}
        if pad_names != part.pins.keys():
            raise ValueError(f"Footprint {part.ref} pads differ from schematic: {pad_names ^ part.pins.keys()}")
        x, y, angle, back = D.PLACEMENT[part.ref]
        board.Add(footprint)
        footprint.SetFPID(P.LIB_ID(lib, name))
        footprint.SetReference(part.ref)
        footprint.SetValue(part.value)
        for field, value in (("MPN", part.mpn), ("Note", part.note)):
            if value:
                footprint.SetField(field, value)
        for field in footprint.GetFields():
            if field.GetName() in {"MPN", "Note"}:
                field.SetVisible(False)
        if part.ref.startswith(("C", "R", "L")) or part.ref in {"U17", "U18"}:
            footprint.Reference().SetVisible(False)
        footprint.SetPosition(position(x, y))
        footprint.SetOrientationDegrees(angle)
        if back:
            footprint.Flip(footprint.GetPosition(), P.FLIP_DIRECTION_LEFT_RIGHT)
        sheet_uuid = uid(D.PROJECT, "sheet", part.sheet)
        sym_uuid = uid(part.sheet, "sym", part.ref, 1)
        footprint.SetPath(P.KIID_PATH(f"/{sheet_uuid}/{sym_uuid}"))
        footprint.SetSheetname(sheet_titles[part.sheet])
        footprint.SetSheetfile(part.sheet + ".kicad_sch")
        for pad in footprint.Pads():
            net = nets.get((part.ref, pad.GetNumber()))
            if part.ref == "U17" and pad.GetNumber() in PMIC_CORNERS:
                continue                    # joined to the ground areas by power_copper.py, not by the router
            if net:
                pad.SetNet(board_nets[net])


def stackup():
    rows = ['    (stackup', '      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))']
    for i, layer in enumerate(LAYER_NAMES):
        cu_mm = 0.035 if i in (0, len(LAYER_NAMES) - 1) else 0.017
        rows.append(f'      (layer "{layer}" (type "copper") (thickness {cu_mm}))')
        if i < len(DIELECTRIC_MM):
            dielectric = "core" if i % 2 else "prepreg"
            rows.append(f'      (layer "dielectric {i + 1}" (type "{dielectric}") '
                        f'(thickness {DIELECTRIC_MM[i]}) (material "FR4") (epsilon_r 4.1) (loss_tangent 0.02))')
    rows.extend(['      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))',
                 '      (copper_finish "Hard gold fingers")', '      (edge_connector bevelled)', '    )'])
    return "\n".join(rows) + "\n"


def write_project():
    path = HW / f"{D.PROJECT}.kicad_pro"
    data = json.loads(path.read_text()) if path.exists() else {"meta": {"filename": path.name, "version": 3}}
    setting = data.setdefault("board", {}).setdefault("design_settings", {})
    rules = setting.setdefault("rules", {})
    rules.update(min_copper_edge_clearance=0.0, min_clearance=0.10,
                 min_hole_clearance=0.20, min_hole_to_hole=0.25,
                 min_track_width=0.10, min_via_diameter=0.40, min_through_hole_diameter=0.20)
    classes = data.setdefault("net_settings", {"meta": {"version": 4}}).setdefault("classes", [])
    default = next((cls for cls in classes if cls.get("name") == "Default"), None)
    default_values = {"name": "Default", "clearance": 0.125, "track_width": 0.10,
                      "via_diameter": 0.40, "via_drill": 0.20}
    if default is None:
        classes.append(default_values)
    else:
        default.update(default_values)
    sch = data.get("schematic")
    if isinstance(sch, dict) and isinstance(sch.get("top_level_sheets"), list):
        sch["top_level_sheets"] = [
            [row[0], D.PROJECT] if (isinstance(row, list) and len(row) == 2
                                    and isinstance(row[1], str)
                                    and row[1].startswith(("plane-", "cand-", "base")))
            else row
            for row in sch["top_level_sheets"]
        ]
    path.write_text(json.dumps(data, indent=2) + "\n")
    rules = HW / f"{D.PROJECT}.kicad_dru"
    rules.write_text('''(version 1)
(rule "copper to card edge"
  (constraint edge_clearance (min 0.25mm)))
(rule "gold fingers to card edge"
  (constraint edge_clearance (min 0.20mm))
  (condition "A.Reference == 'J1' || B.Reference == 'J1'"))
# widen_clock.py: the clock legs between the DRAMs use the 0.10 mm board minimum
(rule "wide clock chain"
  (layer inner)
  (constraint clearance (min 0.10mm))
  (condition "A.NetName == 'CK*' || B.NetName == 'CK*'"))
''')


def main():
    board = P.CreateEmptyBoard()
    board.SetCopperLayerCount(len(LAYER_NAMES))
    board.GetDesignSettings().SetBoardThickness(P.FromMM(D.EDGE.CARD_THICKNESS))
    draw_outline(board, origin=ORIGIN)
    place(board, read_nets())
    models3d.attach(board)
    route(board, position)
    failures = route_signals(board, position(0, 0))
    log = D.HERE.parent / "docs" / "routing-log.txt"
    log.write_text(f"First signal routing pass: {len(failures)} failed branches or segments\n"
                   + "".join(f"{name}\n" for name in failures))
    path = HW / f"{D.PROJECT}.kicad_pcb"
    P.SaveBoard(str(path), board)
    content = path.read_text()
    path.write_text(content.replace("(setup\n", "(setup\n" + stackup(), 1))
    write_project()
    print(f"Placed {len(D.PARTS)} components on {path}")


if __name__ == "__main__":
    main()
