"""Build a 2-up (1x2) back-to-back H-frame production panel PCB for DDR4 UDIMM.

Panel geometry (151.35 x 71.50 mm):
  - Outer perimeter: X in [0.00, 151.35] mm, Y in [0.00, 71.50] mm.
  - Gold fingers of Unit 1 (rotated 180 deg) face TOP outer edge (Y = 0.00..0.50 mm).
  - Gold fingers of Unit 2 (0 deg) face BOTTOM outer edge (Y = 71.00..71.50 mm).
  - Left/right 7.00 mm tooling rails connect via a 5.00 mm central FR-4 spine (Y = 33.25..38.25 mm).
  - Each UDIMM attaches to the center spine across a 2.00 mm routing slot via four 5.00 mm
    breakaway tabs with five 0.60 mm NPTH mouse-bites per tab (0.35 mm web, zero tabs near
    gold fingers or latch notches).
  - Includes 4 x 2.00 mm NPTH tooling holes and 3 asymmetric double-sided optical fiducials
    (1.00 mm ENIG copper, 3.00 mm mask opening).
"""

from collections import defaultdict
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import design as D  # noqa: E402
import fill_zones  # noqa: E402
import project  # noqa: E402

ROOT = os.path.dirname(D.HERE)
HW = os.path.join(ROOT, "hardware")
SRC_PCB = os.path.join(HW, f"{D.PROJECT}.kicad_pcb")
PANEL_PCB = os.path.join(HW, f"{D.PROJECT}_panel.kicad_pcb")

PANEL_W_MM = 151.350
PANEL_H_MM = 71.500
RAIL_W_MM = 7.000
SLOT_W_MM = 2.000
UNIT_X_OFF_MM = RAIL_W_MM + SLOT_W_MM  # 9.000 mm
UNIT_W_MM = 133.350
UNIT_H_MM = 31.250
SPINE_TOP_MM = UNIT_H_MM + SLOT_W_MM  # 33.250 mm
SPINE_BOT_MM = SPINE_TOP_MM + 5.000   # 38.250 mm
UNIT2_TOP_MM = SPINE_BOT_MM + SLOT_W_MM  # 40.250 mm

TAB_CENTERS_MM = [22.675, 46.675, 104.675, 128.675]
TAB_HALF_W_MM = 2.500
MOUSEBITE_OFFSETS_MM = [-1.90, -0.95, 0.00, 0.95, 1.90]
MOUSEBITE_DRILL_MM = 0.60

TOOLING_HOLES_MM = [
    (3.50, 5.00),
    (3.50, 66.50),
    (147.85, 5.00),
    (147.85, 66.50),
]

FIDUCIALS_MM = [
    (3.50, 15.00),
    (3.50, 56.50),
    (147.85, 19.00),
]


def _vec(x_mm, y_mm):
    return pcbnew.VECTOR2I(pcbnew.FromMM(x_mm), pcbnew.FromMM(y_mm))


def _clear_board(board):
    board.DeleteAllFootprints()
    for tr in list(board.Tracks()):
        board.Delete(tr)
    for z in list(board.Zones()):
        board.Delete(z)
    for dr in list(board.Drawings()):
        board.Delete(dr)
    board.RemoveUnusedNets(None)


def _is_source_top_edge(drawing):
    if drawing.GetLayerName() != "Edge.Cuts":
        return False
    if not isinstance(drawing, pcbnew.PCB_SHAPE):
        return False
    if drawing.GetShape() != pcbnew.SHAPE_T_SEGMENT:
        return False
    s = drawing.GetStart()
    e = drawing.GetEnd()
    return abs(s.y - pcbnew.FromMM(50.0)) < pcbnew.FromMM(0.01) and abs(e.y - pcbnew.FromMM(50.0)) < pcbnew.FromMM(0.01)


def _add_unit(panel, suffix, prefix, rotate_180, tx_mm, ty_mm):
    src = pcbnew.LoadBoard(SRC_PCB)
    pivot = _vec(116.675, 65.625)
    angle_180 = pcbnew.EDA_ANGLE(180, pcbnew.DEGREES_T)
    delta = _vec(tx_mm, ty_mm)

    net_map = {0: panel.FindNet(0)}
    for net in src.GetNetsByNetcode().values():
        code = net.GetNetCode()
        if code == 0:
            continue
        name = net.GetNetname()
        if not name:
            net_map[code] = panel.FindNet(0)
            continue
        mapped_name = f"{prefix}/{name}"
        ni = pcbnew.NETINFO_ITEM(panel, mapped_name)
        panel.Add(ni)
        net_map[code] = ni

    def xform(item):
        if rotate_180:
            item.Rotate(pivot, angle_180)
        item.Move(delta)

    for fp in list(src.Footprints()):
        pad_codes = [p.GetNetCode() for p in fp.Pads()]
        src.RemoveNative(fp)
        xform(fp)
        fp.SetReference(f"{fp.GetReference()}{suffix}")
        panel.Add(fp)
        for pad, src_code in zip(fp.Pads(), pad_codes):
            pad.SetNet(net_map.get(src_code, panel.FindNet(0)))

    for tr in list(src.Tracks()):
        src_code = tr.GetNetCode()
        src.RemoveNative(tr)
        xform(tr)
        panel.Add(tr)
        tr.SetNet(net_map.get(src_code, panel.FindNet(0)))

    for z in list(src.Zones()):
        src_code = z.GetNetCode()
        is_rule = z.GetIsRuleArea()
        src.RemoveNative(z)
        xform(z)
        panel.Add(z)
        if is_rule or src_code == 0:
            z.SetNet(panel.FindNet(0))
        else:
            z.SetNet(net_map.get(src_code, panel.FindNet(0)))

    for dr in list(src.Drawings()):
        if dr.GetLayerName() != "Edge.Cuts":
            continue
        if _is_source_top_edge(dr):
            continue
        src.RemoveNative(dr)
        xform(dr)
        panel.Add(dr)


def _add_edge_line(panel, x1_mm, y1_mm, x2_mm, y2_mm, width_mm=0.05):
    seg = pcbnew.PCB_SHAPE(panel)
    seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
    seg.SetLayer(pcbnew.Edge_Cuts)
    seg.SetWidth(pcbnew.FromMM(width_mm))
    seg.SetStart(_vec(x1_mm, y1_mm))
    seg.SetEnd(_vec(x2_mm, y2_mm))
    panel.Add(seg)


def _add_panel_frame_and_tabs(panel):
    x_left_chamfer = UNIT_X_OFF_MM + 1.250       # 10.250
    x_right_chamfer = UNIT_X_OFF_MM + UNIT_W_MM - 1.250  # 141.100

    tab_edges = [(c - TAB_HALF_W_MM, c + TAB_HALF_W_MM) for c in TAB_CENTERS_MM]
    # Intervals along unit top edges [10.250 .. 141.100]
    unit_intervals = [
        (x_left_chamfer, tab_edges[0][0]),
        (tab_edges[0][1], tab_edges[1][0]),
        (tab_edges[1][1], tab_edges[2][0]),
        (tab_edges[2][1], tab_edges[3][0]),
        (tab_edges[3][1], x_right_chamfer),
    ]
    # Intervals along center spine [7.000 .. 144.350]
    spine_left = RAIL_W_MM
    spine_right = PANEL_W_MM - RAIL_W_MM
    spine_intervals = [
        (spine_left, tab_edges[0][0]),
        (tab_edges[0][1], tab_edges[1][0]),
        (tab_edges[1][1], tab_edges[2][0]),
        (tab_edges[2][1], tab_edges[3][0]),
        (tab_edges[3][1], spine_right),
    ]

    for x0, x1 in unit_intervals:
        _add_edge_line(panel, x0, UNIT_H_MM, x1, UNIT_H_MM)
        _add_edge_line(panel, x0, UNIT2_TOP_MM, x1, UNIT2_TOP_MM)

    for x0, x1 in spine_intervals:
        _add_edge_line(panel, x0, SPINE_TOP_MM, x1, SPINE_TOP_MM)
        _add_edge_line(panel, x0, SPINE_BOT_MM, x1, SPINE_BOT_MM)

    for tx0, tx1 in tab_edges:
        for x in (tx0, tx1):
            _add_edge_line(panel, x, UNIT_H_MM, x, SPINE_TOP_MM)
            _add_edge_line(panel, x, SPINE_BOT_MM, x, UNIT2_TOP_MM)

    # Left tooling rail [0..7]
    _add_edge_line(panel, 0.0, 0.0, RAIL_W_MM, 0.0)
    _add_edge_line(panel, RAIL_W_MM, 0.0, RAIL_W_MM, SPINE_TOP_MM)
    _add_edge_line(panel, RAIL_W_MM, SPINE_BOT_MM, RAIL_W_MM, PANEL_H_MM)
    _add_edge_line(panel, RAIL_W_MM, PANEL_H_MM, 0.0, PANEL_H_MM)
    _add_edge_line(panel, 0.0, PANEL_H_MM, 0.0, 0.0)

    # Right tooling rail [144.35..151.35]
    _add_edge_line(panel, spine_right, 0.0, PANEL_W_MM, 0.0)
    _add_edge_line(panel, PANEL_W_MM, 0.0, PANEL_W_MM, PANEL_H_MM)
    _add_edge_line(panel, PANEL_W_MM, PANEL_H_MM, spine_right, PANEL_H_MM)
    _add_edge_line(panel, spine_right, PANEL_H_MM, spine_right, SPINE_BOT_MM)
    _add_edge_line(panel, spine_right, SPINE_TOP_MM, spine_right, 0.0)


def _verify_closed_outline(panel):
    deg = defaultdict(int)
    for dr in panel.GetDrawings():
        if dr.GetLayerName() != "Edge.Cuts" or not isinstance(dr, pcbnew.PCB_SHAPE):
            continue
        for pt in (dr.GetStart(), dr.GetEnd()):
            key = (round(pt.x / 1000.0), round(pt.y / 1000.0))  # 0.001 mm resolution
            deg[key] += 1
    bad = {k: v for k, v in deg.items() if v != 2}
    if bad:
        raise RuntimeError(f"Panel Edge.Cuts not closed cleanly! Bad vertices: {bad}")


def _add_npth_hole(panel, ref, x_mm, y_mm, drill_mm):
    fp = pcbnew.FOOTPRINT(panel)
    fp.SetReference(ref)
    fp.SetPosition(_vec(x_mm, y_mm))
    fp.SetExcludedFromPosFiles(True)
    fp.SetExcludedFromBOM(True)
    fp.Reference().SetVisible(False)
    fp.Value().SetVisible(False)

    pad = pcbnew.PAD(fp)
    pad.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
    pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    d = pcbnew.FromMM(drill_mm)
    pad.SetSize(pcbnew.VECTOR2I(d, d))
    pad.SetDrillSize(pcbnew.VECTOR2I(d, d))
    pad.SetLayerSet(pcbnew.LSET.AllLayersMask())
    pad.SetPosition(_vec(x_mm, y_mm))
    fp.Add(pad)
    panel.Add(fp)


def _add_fiducial(panel, ref, x_mm, y_mm):
    fp = pcbnew.FOOTPRINT(panel)
    fp.SetReference(ref)
    fp.SetPosition(_vec(x_mm, y_mm))
    fp.SetExcludedFromPosFiles(True)
    fp.SetExcludedFromBOM(True)
    fp.Reference().SetVisible(False)
    fp.Value().SetVisible(False)

    for cu_layer, mask_layer in ((pcbnew.F_Cu, pcbnew.F_Mask), (pcbnew.B_Cu, pcbnew.B_Mask)):
        pad = pcbnew.PAD(fp)
        pad.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        pad.SetProperty(pcbnew.PAD_PROP_FIDUCIAL_GLBL)
        pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        d = pcbnew.FromMM(1.0)
        pad.SetSize(pcbnew.VECTOR2I(d, d))
        lset = pcbnew.LSET()
        lset.AddLayer(cu_layer)
        lset.AddLayer(mask_layer)
        pad.SetLayerSet(lset)
        pad.SetLocalSolderMaskMargin(pcbnew.FromMM(1.0))  # 3.0 mm mask opening
        pad.SetPosition(_vec(x_mm, y_mm))
        fp.Add(pad)
    panel.Add(fp)


def _add_fab_label(panel, text, x_mm, y_mm, size_mm=1.2):
    tb = pcbnew.PCB_TEXT(panel)
    tb.SetLayer(pcbnew.F_Fab)
    tb.SetText(text)
    tb.SetPosition(_vec(x_mm, y_mm))
    tb.SetTextSize(_vec(size_mm, size_mm))
    tb.SetTextThickness(pcbnew.FromMM(0.18))
    panel.Add(tb)


def build_panel():
    panel = pcbnew.LoadBoard(SRC_PCB)
    _clear_board(panel)

    # Unit 1 (Top, rotated 180 deg): gold fingers along top outer edge Y = 0.00..0.50 mm
    _add_unit(panel, "_1", "P1", rotate_180=True, tx_mm=-41.000, ty_mm=-50.000)
    # Unit 2 (Bottom, 0 deg): gold fingers along bottom outer edge Y = 71.00..71.50 mm
    _add_unit(panel, "_2", "P2", rotate_180=False, tx_mm=-41.000, ty_mm=-9.750)

    _add_panel_frame_and_tabs(panel)
    _verify_closed_outline(panel)

    for idx, (tx, ty) in enumerate(TOOLING_HOLES_MM, start=1):
        _add_npth_hole(panel, f"TOOL{idx}", tx, ty, 2.00)

    mb_idx = 1
    for tab_cx in TAB_CENTERS_MM:
        for dx in MOUSEBITE_OFFSETS_MM:
            _add_npth_hole(panel, f"MB{mb_idx}", tab_cx + dx, 31.60, MOUSEBITE_DRILL_MM)
            mb_idx += 1
        for dx in MOUSEBITE_OFFSETS_MM:
            _add_npth_hole(panel, f"MB{mb_idx}", tab_cx + dx, 39.90, MOUSEBITE_DRILL_MM)
            mb_idx += 1

    for idx, (fx, fy) in enumerate(FIDUCIALS_MM, start=1):
        _add_fiducial(panel, f"FID{idx}", fx, fy)

    _add_fab_label(
        panel,
        "DDR4-UDIMM-16GB-1Rx8 2-UP PANEL (151.35x71.50mm) | 8L 1.4mm ENIG + 30deg BEVEL TOP & BOT",
        75.675,
        35.750,
        size_mm=1.1,
    )
    _add_fab_label(panel, "UNIT 1 (ROT 180)", 22.675, 32.35, size_mm=0.8)
    _add_fab_label(panel, "UNIT 2 (0 DEG)", 22.675, 39.15, size_mm=0.8)

    pcbnew.SaveBoard(PANEL_PCB, panel)
    # the rules of the module, with the references of the two units on the panel
    rules = project.DRU
    for side in "AB":
        rules = rules.replace(f"{side}.Reference == 'J1'", f"({side}.Reference == 'J1_1' || {side}.Reference == 'J1_2')")
    with open(os.path.splitext(PANEL_PCB)[0] + ".kicad_dru", "w") as f:
        f.write(rules)
    fill_zones.fill(PANEL_PCB)
    print(f"panel PCB saved to {PANEL_PCB}")
    return PANEL_PCB


if __name__ == "__main__":
    build_panel()
