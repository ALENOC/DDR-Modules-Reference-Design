#!/usr/bin/env bash
# Regenerate the whole design from scripts/design.py.
#   ./build.sh          libraries, schematic, board, routing, SPD, reports, SI, checks
#   ./build.sh fab      the above plus review plots in ../fab
set -euo pipefail
cd "$(dirname "$0")"
REPO="$(cd ../../.. && pwd)"
HW="../hardware"
PRJ="ddr4_udimm_32gb_2rx8"

python3 "$REPO/common/tools/ddrgen/symbols.py"
python3 "$REPO/common/tools/ddrgen/edge_footprint.py"
python3 "$REPO/common/tools/ddrgen/bga_footprint.py"
python3 "$REPO/common/tools/tests/test_spd_ddr4.py"
python3 gen_schematic.py
python3 gen_pcb.py
PF_FIELD="${PF_FIELD:-2.5}" PF_ITER="${PF_ITER:-100}" PF_SEED="${PF_SEED:-23}" python3 -u route.py
python3 gen_spd.py
python3 report.py > /dev/null
python3 si_flyby.py > /dev/null
if [[ -f "${KISI:-$HOME/.local/opt/kisi-release/kisi.mjs}" ]]; then
  python3 si_report.py > /dev/null
else
  echo "KiSI not found: skipping si_report.py (set KISI=/path/to/kisi.mjs)"
fi

kicad-cli sch erc --severity-all -o ../docs/erc.rpt "$HW/$PRJ.kicad_sch"
kicad-cli pcb drc --schematic-parity --severity-all -o ../docs/drc.rpt "$HW/$PRJ.kicad_pcb"
grep -E "^\*\* Found|^\[" ../docs/drc.rpt | sed 's/:.*//' | sort | uniq -c

if [[ "${1:-}" == "fab" ]]; then
  FAB=../fab
  rm -rf "$FAB/gerbers"; mkdir -p "$FAB/gerbers"
  kicad-cli pcb export gerbers --layers "F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,In5.Cu,In6.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,Edge.Cuts" \
    --subtract-soldermask -o "$FAB/gerbers/" "$HW/$PRJ.kicad_pcb"
  kicad-cli pcb export drill --format excellon --excellon-separate-th -o "$FAB/gerbers/" "$HW/$PRJ.kicad_pcb"
  kicad-cli pcb export pos --side both --smd-only --format csv --units mm -o "$FAB/$PRJ-pos.csv" "$HW/$PRJ.kicad_pcb"
  kicad-cli sch export pdf -o "$FAB/$PRJ-schematic.pdf" "$HW/$PRJ.kicad_sch"
  cp ../docs/bom.csv "$FAB/$PRJ-bom.csv"
  printf '%s\n' 'ENGINEERING REVIEW ONLY. DO NOT FABRICATE.' > "$FAB/gerbers/REVIEW.txt"
  (cd "$FAB/gerbers" && rm -f "../$PRJ-review-gerbers.zip" && zip -q "../$PRJ-review-gerbers.zip" ./*)
  echo "engineering review outputs in $FAB"
fi
