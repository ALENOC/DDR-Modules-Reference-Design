#!/usr/bin/env bash
# Every report, figure and fabrication file from the board in hardware/. The board and
# the schematic are only read.
set -euo pipefail
cd "$(dirname "$0")"
python3 gen_spd.py
python3 chain_order.py
python3 flyby_sections.py --chains <(python3 -c "import json; print(json.dumps(json.load(open('../hardware/routed_chains.json'))['chains']))")
python3 si_flyby.py
python3 si_pdn.py
python3 si_crosstalk.py
python3 si_overclock.py
python3 power_review.py
python3 si_report.py          # needs KiSI
python3 si_figures.py
python3 report.py
./render_images.sh
python3 export_fab.py
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
cp ../hardware/*.kicad_{pcb,pro,dru,sch} ../hardware/*lib-table "$T"/
kicad-cli sch erc --severity-all -o ../docs/erc.rpt ../hardware/ddr4-rdimm-128gb.kicad_sch
# the board is checked as stored, with the fills that go into the Gerbers
kicad-cli pcb drc --schematic-parity --severity-all -o ../docs/drc.rpt "$T/ddr4-rdimm-128gb.kicad_pcb"
