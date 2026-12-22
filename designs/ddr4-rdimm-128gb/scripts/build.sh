#!/bin/bash
# Build the DDR4 RDIMM 128GB reference design.

set -e

# The board in hardware/ went through optimisation passes after the router (see
# docs/routing-flow.md). A full build starts again from the placement and overwrites
# it with a slower board, so it has to be asked for.
if [ "${REROUTE:-0}" != 1 ]; then
  echo "build.sh replaces the finished board. Use reports.sh for the reports, or REROUTE=1 $0" >&2
  exit 1
fi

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

# Route the PCB with length/phase tuning. RDIMM_GG=1 (default) adds the GND
# return cost of si_audit check 2 during negotiation; set RDIMM_GG=0 to route
# without it (fallback when the penalty stalls convergence).
export RDIMM_GG="${RDIMM_GG:-1}"
python3 route.py --tune

# ERC: report only. The schematic is clean (0 errors / 0 warnings under
# --severity-all); see docs/erc.rpt. DRC is gated by checks/drc_gate_v2.sh,
# the two-step run: refill+save first, then separate json/rpt/parity runs with
# .kicad_pro AND .kicad_dru next to the board copy -- kicad-cli silently
# reports 0 violations when --refill-zones shares the run with --format json,
# and falls back to builtin rules (phantom violations) without the project
# files beside the board.
kicad-cli sch erc --severity-all -o ../docs/erc.rpt "$HW/$PRJ.kicad_sch" || true
bash checks/drc_gate_v2.sh "$PCB"

# Signal integrity suite (same flow as ddr4-udimm-16gb-1rx8)
python3 flyby_sections.py
python3 si_flyby.py > /dev/null
if [[ -f "${KISI:-$HOME/.local/opt/kisi-release/kisi.mjs}" ]]; then
  python3 si_report.py > /dev/null
else
  echo "KiSI not found: skipping si_report.py (set KISI=/path/to/kisi.mjs)"
fi
python3 si_figures.py
python3 si_pdn.py
python3 si_crosstalk.py
python3 si_overclock.py

echo "Build complete for DDR4 RDIMM 128GB"
