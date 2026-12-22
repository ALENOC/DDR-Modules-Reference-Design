"""Project paths and directory layout for the DDR4 RDIMM 128GB design.

Also writes the KiCad project file (net classes, design rules) and the custom
DRC rules, so build.sh can call project.write_pro()/project.write_dru()."""

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
DESIGN = os.path.join(REPO, "designs", "ddr4-rdimm-128gb")

HW = os.path.join(DESIGN, "hardware")
DOCS = os.path.join(DESIGN, "docs")
SCRIPTS = os.path.join(DESIGN, "scripts")
SPD = os.path.join(DESIGN, "spd")

# Common tools path
COMMON_TOOLS = os.path.join(REPO, "common", "tools")
DDRGEN = os.path.join(COMMON_TOOLS, "ddrgen")

sys.path.insert(0, DDRGEN)

# KiCad footprint library paths
KICAD_STOCK = "/usr/share/kicad/footprints"
KICAD_LOCAL = os.path.join(REPO, "common", "kicad", "footprints")

# Routing widths are a density compromise for 0.8 mm pitch x4 BGAs on a 14-layer
# card; see docs/stackup-and-rules.md for the impedance discussion.
CLASSES = [
    # name, track, clearance, via_d, via_drill, dp_width, dp_gap
    ("Default", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("DDR_DATA", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("DDR_STROBE", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("DDR_CMD", 0.10, 0.10, 0.40, 0.20, 0.10, 0.15),
    # Clock pairs: 0.127/0.12 gives a coupled Zdiff of 80-83 ohm on the layers
    # Y0..Y3 ride (IPC-2141, si_audit model: In6 83.2, In3 80.3, In5 83.2,
    # In9 80.7, In2 76.5) vs the 82 ohm far-end termination; at 0.10/0.15 the
    # same geometry lands at 90-97 ohm. Within the 0.09/0.09 minimums.
    ("DDR_CLK", 0.127, 0.10, 0.40, 0.20, 0.127, 0.12),
    ("PWR_AUX", 0.30, 0.10, 0.40, 0.20, 0.10, 0.15),
    ("PWR_PLANE", 0.30, 0.10, 0.40, 0.20, 0.10, 0.15),
]
PATTERNS = [
    ("DDR_DATA", "DQ?"), ("DDR_DATA", "DQ??"), ("DDR_DATA", "DM?_n"), ("DDR_DATA", "DM?_n2"),
    ("DDR_STROBE", "DQS*"),
    ("DDR_CLK", "CK?_P"), ("DDR_CLK", "CK?_N"), ("DDR_CLK", "CKE*"),
    # the four DRAM clock pairs Y0..Y3 belong to DDR_CLK too (before this they
    # fell through to Default, which carried the same 0.10/0.15 numbers)
    ("DDR_CLK", "Y?_P"), ("DDR_CLK", "Y?_N"),
    ("PWR_AUX", "VDD"), ("PWR_AUX", "VTT"), ("PWR_AUX", "VREFCA"), ("PWR_AUX", "VDDSPD"),
    ("PWR_PLANE", "GND"),
] + [("DDR_CMD", n) for n in (
    "DA?", "DBA?", "DBG?", "RA?", "CS?_*", "ACT_n", "ALERT_n", "RESET_n",
    "WE_n", "RAS_n", "CAS_n", "AC?", "ZQ*", "ODT*", "TEN", "ERR_IN", "BFUNC",
    # SA?/SCL/SDA are the static SPD I2C straps, not DDR command/address:
    # they stay in Default (identical 0.10/0.10 numbers, DRC-neutral) so KiSI
    # stops checking them with the ddr4_ca profile (run 1: false red on SA2)
    "BPA", "BC?", "BCOM?", "CS?_n")]

NET_CLASS = {}


def net_class(net):
    """Net class for a net name, using the PATTERNS table."""
    import fnmatch
    for cls, pat in PATTERNS:
        if fnmatch.fnmatchcase(net, pat):
            return cls
    return "Default"


def class_params(cls):
    """Track width, clearance and via sizes for a net class."""
    for c in CLASSES:
        if c[0] == cls:
            return dict(track=c[1], clearance=c[2], via_d=c[3], via_drill=c[4])
    raise KeyError(cls)


def write_pro():
    """Write the .kicad_pro: net classes, design settings, ERC severities."""
    classes = []
    for i, (name, tw, cl, vd, vdr, dpw, dpg) in enumerate(CLASSES):
        classes.append({
            "bus_width": 12, "clearance": cl, "diff_pair_gap": dpg,
            "diff_pair_via_gap": 0.25, "diff_pair_width": dpw, "line_style": 0,
            "microvia_diameter": 0.3, "microvia_drill": 0.1, "name": name,
            "pcb_color": "rgba(0, 0, 0, 0.000)",
            "priority": 2147483647 if name == "Default" else i,
            "schematic_color": "rgba(0, 0, 0, 0.000)", "track_width": tw,
            "tuning_profile": "", "via_diameter": vd, "via_drill": vdr,
            "wire_width": 6})
    pro = {
        "board": {"design_settings": {
            "defaults": {"board_outline_line_width": 0.05, "copper_line_width": 0.2,
                         "copper_text_size_h": 1.0, "copper_text_size_v": 1.0,
                         "copper_text_thickness": 0.15, "silk_line_width": 0.12,
                         "silk_text_size_h": 0.8, "silk_text_size_v": 0.8,
                         "silk_text_thickness": 0.12},
            "rules": {"max_error": 0.005, "min_clearance": 0.09,
                      "min_connection": 0.0, "min_copper_edge_clearance": 0.0,
                      "min_hole_clearance": 0.2, "min_hole_to_hole": 0.25,
                      "min_microvia_diameter": 0.2, "min_microvia_drill": 0.1,
                      "min_resolved_spokes": 1, "min_silk_clearance": 0.0,
                      "min_text_height": 0.6, "min_text_thickness": 0.1,
                      "min_through_hole_diameter": 0.15, "min_track_width": 0.09,
                      "min_via_annular_width": 0.07, "min_via_diameter": 0.3,
                      "solder_mask_to_copper_clearance": 0.0,
                      "use_height_for_length_calcs": True},
            "track_widths": [0.0, 0.1, 0.127, 0.15, 0.2, 0.3, 0.5],
            "via_dimensions": [{"diameter": 0.0, "drill": 0.0},
                               {"diameter": 0.3, "drill": 0.15},
                               {"diameter": 0.4, "drill": 0.2},
                               {"diameter": 0.5, "drill": 0.25}],
            "diff_pair_dimensions": [{"gap": 0.0, "via_gap": 0.0, "width": 0.0},
                                     {"gap": 0.12, "via_gap": 0.25, "width": 0.127}],
            "rule_severities": {"lib_footprint_mismatch": "ignore",
                                "lib_footprint_issues": "ignore",
                                "silk_overlap": "ignore", "silk_over_copper": "ignore",
                                "silk_edge_clearance": "ignore",
                                "text_height": "ignore",
                                "footprint_type_mismatch": "ignore",
                                "courtyards_overlap": "warning",
                                "padstack": "ignore"},
        }},
        "meta": {"filename": f"{D.PROJECT}.kicad_pro", "version": 3},
        "net_settings": {"classes": classes, "meta": {"version": 5},
                         "net_colors": None, "netclass_assignments": None,
                         "netclass_patterns": [{"netclass": c, "pattern": p}
                                               for c, p in PATTERNS]},
        "erc": {"rule_severities": {"lib_symbol_mismatch": "ignore"}},
        "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
        "sheets": [], "text_variables": {},
    }
    with open(os.path.join(HW, f"{D.PROJECT}.kicad_pro"), "w") as f:
        json.dump(pro, f, indent=2)


DRU = """(version 1)

# Every value carries its unit: KiCad discards the whole file when a number has
# no unit suffix, and the rules below then silently stop applying.
# Conditions may only use A.<field> / B.<field> of the two items: A.Parent.*
# and A.Parent.Reference1 are not valid KiCad 10 condition syntax and a single
# invalid condition kills the WHOLE file silently (verified: the pre-fix file
# here applied nothing; with A.Reference the rules load and fire).

# Copper to card edge. The board setup minimum stays 0: the baseline check is
# independent of these rules and would flag the J1 fingers (0.135 mm from the
# edge) that the exemption below covers -- with the setup minimum raised to
# 0.25 the same fingers produce 135 violations instead of 1 (verified on the
# routed board). The rule below carries the 0.25 mm for every other item.
(rule "copper to edge"
  (constraint edge_clearance (min 0.25mm)))

# The J1 gold fingers run to 0.135 mm from the bottom edge by design.
(rule "contacts to edge"
  (constraint edge_clearance (min 0.1mm))
  (condition "A.Reference == 'J1' || B.Reference == 'J1'"))

# Outer pours keep 0.2 mm away from the gold fingers: the pours trim 0.5 mm
# from the edge (rule below), so they sit ~0.25 mm from the fingers.
(rule "pour to contacts"
  (layer outer)
  (constraint clearance (min 0.2mm))
  (condition "A.Type == 'Zone' && B.Reference == 'J1'"))

# Copper pours keep 0.5 mm away from the card edge outline (DDR5-style DFM):
# the zone fill trims to this value, which also keeps the inner GND planes
# >= 0.50 mm from the bevel.
(rule "pour to edge"
  (constraint edge_clearance (min 0.5mm))
  (condition "A.Type == 'Zone' || B.Type == 'Zone'"))
"""


def write_dru():
    """Write the custom .kicad_dru rules."""
    with open(os.path.join(HW, f"{D.PROJECT}.kicad_dru"), "w") as f:
        f.write(DRU)


if __name__ == "__main__":
    write_pro()
    write_dru()
    print("project files written to", HW)
