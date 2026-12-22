#!/usr/bin/env bash
# Generate the schematic, the board, routing repair, accordion length tuning,
# and final ERC/DRC verification reports.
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
# Length-tuning pass: insert 45-degree multi-lobe accordion serpentines (DRC-gated).
python3 tune_lengths.py "$project.kicad_pcb" | tee -a ../docs/routing-log.txt
# Lower the impedance of the clock chains between the DRAMs (far end amplitude).
python3 widen_clock.py "$project.kicad_pcb" | tee -a ../docs/routing-log.txt
# 45 degree pieces in place of the 90 degree corners, with the fills stored.
python3 chamfer.py "$project.kicad_pcb" | tee -a ../docs/routing-log.txt
# Doubled copper, tails past a via and steps left by the passes above.
python3 tidy_board.py "$project.kicad_pcb" | tee -a ../docs/routing-log.txt
# Copper areas and via groups for the supplies around the PMIC, then the module name.
python3 power_copper.py "$project.kicad_pcb" | tee -a ../docs/routing-log.txt
python3 module_label.py "$project.kicad_pcb"
# Deterministic UUIDs for every item so rebuilds are byte-stable.
python3 normalize_uuids.py "$project.kicad_pcb"
# Final verification reports.
kicad-cli sch erc --severity-all -o ../docs/erc.rpt "$project.kicad_sch"
kicad-cli pcb drc --refill-zones --save-board --schematic-parity --severity-all \
    -o ../docs/drc.rpt "$project.kicad_pcb"
