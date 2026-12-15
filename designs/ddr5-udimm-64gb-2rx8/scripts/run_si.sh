#!/usr/bin/env bash
# Screen the generated PCB with the KiSI field solver used in the RadioDesk review.
set -euo pipefail
cd "$(dirname "$0")"
kisi="${KISI:-$HOME/.local/opt/kisi-release/kisi.mjs}"
board=../hardware/ddr5_udimm_64gb_2rx8.kicad_pcb
out="${1:-../docs/si}"
mkdir -p "$out"
node "$kisi" config-check "$board" > "$out/config.json"
node "$kisi" overview "$board" > "$out/overview.json"
node "$kisi" check "$board" --all --max 400 > "$out/check.json"
node "$kisi" crosstalk "$board" --max 40 --rise-ps 40 > "$out/crosstalk.json"
