"""Project paths and directory layout for the DDR4 RDIMM 128GB design."""

import os
import sys

REPO = "/home/ale/Projects/DDR-Modules-Reference-Designs"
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
