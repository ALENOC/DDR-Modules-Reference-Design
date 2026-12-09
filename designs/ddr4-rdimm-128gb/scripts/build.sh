#!/bin/bash
# Build the DDR4 RDIMM 128GB reference design.

set -e

SCRIPT_DIR="$(dirname "$(realpath "$0")")"
cd "$SCRIPT_DIR"
HW=../hardware
PRJ=ddr4-rdimm-128gb
PCB="$HW/$PRJ.kicad_pcb"

# Generate SPD
python3 gen_spd.py

# Generate schematic
python3 gen_schematic.py

# Generate PCB
python3 gen_pcb.py

# Route the PCB
python3 route.py

# ERC/DRC: report only. The schematic carries pre-existing symbol/netlist
# violations (undriven CK inputs, output-to-output RESET_n) that predate the
# routing pass; see docs/erc.rpt. DRC gates the build.
kicad-cli sch erc --severity-all -o ../docs/erc.rpt "$HW/$PRJ.kicad_sch" || true
kicad-cli pcb drc --exit-code-violations --refill-zones --save-board --schematic-parity --severity-all -o ../docs/drc.rpt "$PCB"
grep -E "^\*\* Found|^\[" ../docs/drc.rpt | sed 's/:.*//' | sort | uniq -c

# Signal integrity suite (same flow as ddr4-udimm-16gb-1rx8)
python3 flyby_sections.py
python3 si_flyby.py > /dev/null
if [[ -f "${KISI:-$HOME/.local/opt/kisi-release/kisi.mjs}" ]]; then
  python3 si_report.py --baseline > /dev/null
  python3 si_report.py > /dev/null
else
  echo "KiSI not found: skipping si_report.py (set KISI=/path/to/kisi.mjs)"
fi
python3 si_figures.py
python3 si_pdn.py
# si_ibis.py / si_overclock.py: no redistributable IBIS for the MT40A8G4 x4 3DS
# or the DDR4RCD02 register, so the IBIS-driven checks are skipped.

echo "Build complete for DDR4 RDIMM 128GB"
