#!/usr/bin/env bash
# drc_gate_v2.sh : reliable 2-step headless DRC gate for ddr4-rdimm-128gb
# Fixes: (1) kicad-cli bug: --refill-zones + --format json in ONE run silently
#         reports 0 violations (empty list). Must refill+save first, then DRC.
#       (2) .kicad_pro AND .kicad_dru must sit next to the board copy, otherwise
#         kicad-cli falls back to builtin defaults (0.2/0.2/0.5/edge 0.5) and
#         reports ~1900 phantom violations.
set -euo pipefail
SRC="${1:?usage: drc_gate_v2.sh <board.kicad_pcb>}"
BASE="$(basename "$SRC")"; STEM="${BASE%.kicad_pcb}"
DIR="$(dirname "$SRC")"
WORK="$(mktemp -d /tmp/drc_gate.XXXXXX)"
trap 'rm -rf "$WORK"' EXIT
cp "$DIR/$STEM.kicad_pcb" "$DIR/$STEM.kicad_pro" "$WORK/" 2>/dev/null || true
cp "$DIR"/*.kicad_sch "$WORK/" 2>/dev/null || true
[ -f "$DIR/$STEM.kicad_dru" ] && cp "$DIR/$STEM.kicad_dru" "$WORK/"
cd "$WORK"
# step 1: refill zones and persist (this is what DRC must see)
kicad-cli pcb drc --refill-zones --save-board "$BASE" >/dev/null
# step 2: DRC on the refilled board, both formats, NO --refill-zones here
kicad-cli pcb drc --format json --output drc.json "$BASE" >/dev/null
kicad-cli pcb drc --schematic-parity --format json --output drc_parity.json "$BASE" >/dev/null
python3 - "$STEM" << 'PY'
import json, sys
stem = sys.argv[1]
d = json.load(open('drc.json'))
p = json.load(open('drc_parity.json'))
v = d['violations']; u = d['unconnected_items']
nv = len(v) if isinstance(v, list) else v
nu = len(u) if isinstance(u, list) else u
np = len(p['violations']) if isinstance(p['violations'], list) else p['violations']
print(f"{stem}: violations={nv} unconnected={nu} parity={np}")
sys.exit(0 if nv == 0 and nu == 0 and np == 0 else 1)
PY
