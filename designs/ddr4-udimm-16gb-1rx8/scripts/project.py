"""Write the KiCad project file (net classes, design rules) and custom DRC rules."""

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402

HW = os.path.join(os.path.dirname(D.HERE), "hardware")

# Routing widths are a density compromise for 0.8 mm pitch BGAs on an 8-layer
# card; see docs/stackup-and-rules.md for the impedance discussion.
CLASSES = [
    # name, track, clearance, via_d, via_drill, dp_width, dp_gap
    ("Default", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("DDR_DATA", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("DDR_STROBE", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("DDR_CMD", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("DDR_CLK", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("PWR_AUX", 0.30, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("PWR_PLANE", 0.30, 0.10, 0.40, 0.20, 0.10, 0.15),
]
PATTERNS = [
    ("DDR_DATA", "DQ?"), ("DDR_DATA", "DQ??"), ("DDR_DATA", "DM?_N"),
    ("DDR_STROBE", "DQS*"),
    ("DDR_CLK", "CK0_*"), ("DDR_CLK", "CK1_*"),
    ("PWR_AUX", "VPP"), ("PWR_AUX", "VTT"), ("PWR_AUX", "VREFCA"), ("PWR_AUX", "VDDSPD"),
    ("PWR_AUX", "CK_TERM"),
    ("PWR_PLANE", "GND"), ("PWR_PLANE", "VDD"),
] + [("DDR_CMD", n) for n in D.CA_FLYBY if not n.startswith("CK")]

NET_CLASS = {}


def net_class(net):
    import fnmatch
    for cls, pat in PATTERNS:
        if fnmatch.fnmatchcase(net, pat):
            return cls
    return "Default"


def class_params(cls):
    for c in CLASSES:
        if c[0] == cls:
            return dict(track=c[1], clearance=c[2], via_d=c[3], via_drill=c[4])
    raise KeyError(cls)


def write_pro():
    classes = []
    for i, (name, tw, cl, vd, vdr, dpw, dpg) in enumerate(CLASSES):
        classes.append({
            "bus_width": 12, "clearance": cl, "diff_pair_gap": dpg, "diff_pair_via_gap": 0.25,
            "diff_pair_width": dpw, "line_style": 0, "microvia_diameter": 0.3,
            "microvia_drill": 0.1, "name": name, "pcb_color": "rgba(0, 0, 0, 0.000)",
            "priority": 2147483647 if name == "Default" else i,
            "schematic_color": "rgba(0, 0, 0, 0.000)", "track_width": tw,
            "tuning_profile": "", "via_diameter": vd, "via_drill": vdr, "wire_width": 6})
    pro = {
        "board": {
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.05, "copper_line_width": 0.2,
                             "copper_text_size_h": 1.0, "copper_text_size_v": 1.0,
                             "copper_text_thickness": 0.15, "silk_line_width": 0.12,
                             "silk_text_size_h": 0.8, "silk_text_size_v": 0.8,
                             "silk_text_thickness": 0.12},
                "rules": {"max_error": 0.005, "min_clearance": 0.09, "min_connection": 0.0,
                          "min_copper_edge_clearance": 0.0, "min_hole_clearance": 0.2,
                          "min_hole_to_hole": 0.25, "min_microvia_diameter": 0.2,
                          "min_microvia_drill": 0.1, "min_resolved_spokes": 1,
                          "min_silk_clearance": 0.0, "min_text_height": 0.6,
                          "min_text_thickness": 0.1, "min_through_hole_diameter": 0.2,
                          "min_track_width": 0.09, "min_via_annular_width": 0.1,
                          "min_via_diameter": 0.4, "solder_mask_to_copper_clearance": 0.0,
                          "use_height_for_length_calcs": True},
                "track_widths": [0.0, 0.1, 0.127, 0.15, 0.2, 0.3, 0.5],
                "via_dimensions": [{"diameter": 0.0, "drill": 0.0},
                                   {"diameter": 0.4, "drill": 0.2},
                                   {"diameter": 0.5, "drill": 0.25}],
                "diff_pair_dimensions": [{"gap": 0.0, "via_gap": 0.0, "width": 0.0},
                                         {"gap": 0.15, "via_gap": 0.25, "width": 0.1}],
                "rule_severities": {"lib_footprint_mismatch": "ignore",
                                    "lib_footprint_issues": "ignore",
                                    "silk_overlap": "ignore", "silk_over_copper": "ignore",
                                    "silk_edge_clearance": "ignore", "text_height": "ignore",
                                    "footprint_type_mismatch": "ignore",
                                    "courtyards_overlap": "warning",
                                    "padstack": "ignore"},
            },
        },
        "meta": {"filename": f"{D.PROJECT}.kicad_pro", "version": 3},
        "net_settings": {
            "classes": classes, "meta": {"version": 5}, "net_colors": None,
            "netclass_assignments": None,
            "netclass_patterns": [{"netclass": c, "pattern": p} for c, p in PATTERNS],
        },
        "erc": {"rule_severities": {"lib_symbol_mismatch": "ignore"}},
        "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
        "sheets": [],
        "text_variables": {},
    }
    with open(os.path.join(HW, f"{D.PROJECT}.kicad_pro"), "w") as f:
        json.dump(pro, f, indent=2)


DRU = """(version 1)

# Every value carries its unit and conditions use A.Reference / B.Reference: KiCad
# drops the whole file without a message when one rule does not parse.

# Copper to card edge. The board setup minimum is 0 so that the contacts can be
# exempted below; every other copper item keeps 0.25 mm.
(rule "copper to edge"
  (constraint edge_clearance (min 0.25mm)))

# Gold contacts stop 0.15 mm short of the card edge; the fab bevels the edge.
(rule "contacts to edge"
  (constraint edge_clearance (min 0.1mm))
  (condition "A.Reference == 'J1' || B.Reference == 'J1'"))

# Copper pours keep 0.3 mm away from the contacts.
(rule "pour to contacts"
  (layer outer)
  (constraint clearance (min 0.3mm))
  (condition "A.Type == 'Zone' && B.Reference == 'J1'"))
"""


def write_dru():
    with open(os.path.join(HW, f"{D.PROJECT}.kicad_dru"), "w") as f:
        f.write(DRU)


if __name__ == "__main__":
    write_pro()
    write_dru()
    print("project files written")
