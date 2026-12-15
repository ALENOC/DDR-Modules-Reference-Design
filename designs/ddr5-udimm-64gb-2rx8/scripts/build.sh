#!/usr/bin/env bash
# Generate the schematic, the board, the routing repair, and the verification reports.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p ../hardware ../docs
python3 gen_library.py
python3 gen_schematic.py
python3 gen_pcb.py
project=../hardware/ddr5_udimm_64gb_2rx8
kicad-cli sch erc --severity-all -o ../docs/erc.rpt "$project.kicad_sch"
# First DRC pass: refill the zones and write the report repair_routes.py reads.
kicad-cli pcb drc --refill-zones --save-board --schematic-parity --severity-all \
    -o ../docs/drc.rpt "$project.kicad_pcb"
# Repair pass: close the opens the first signal-routing pass leaves.
python3 repair_routes.py
# Final verification reports.
kicad-cli sch erc --severity-all -o ../docs/erc.rpt "$project.kicad_sch"
kicad-cli pcb drc --refill-zones --save-board --schematic-parity --severity-all \
    -o ../docs/drc.rpt "$project.kicad_pcb"
