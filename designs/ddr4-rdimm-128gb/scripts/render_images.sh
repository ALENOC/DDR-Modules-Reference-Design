#!/usr/bin/env bash
# Board images for the README: 3D renders of both sides and an oblique view, and a
# plot of the six inner signal layers. ImageMagick trims and converts.
#   ./render_images.sh [BOARD] [OUT_DIR]
set -euo pipefail
cd "$(dirname "$0")"
PCB="${1:-../hardware/ddr4-rdimm-128gb.kicad_pcb}"
OUT="${2:-../docs/images}"
mkdir -p "$OUT"
render() { kicad-cli pcb render --quality high "$@" "$PCB" > /dev/null; }
render --side top --width 2400 --height 620 --zoom 3.35 -o "$OUT/board-top.png"
render --side bottom --width 2400 --height 620 --zoom 3.35 -o "$OUT/board-bottom.png"
render --width 2000 --height 1000 --zoom 1.45 --rotate '-55,0,-18' --perspective -o "$OUT/board-oblique.png"
magick "$OUT/board-oblique.png" -trim +repage -bordercolor none -border 20 -depth 8 "$OUT/board-oblique.png"
SVG=$(mktemp --suffix=.svg)
trap 'rm -f "$SVG"' EXIT
kicad-cli pcb export svg --mode-single --page-size-mode 2 --exclude-drawing-sheet \
  --drill-shape-opt 1 -l In2.Cu,In4.Cu,In6.Cu,In7.Cu,In9.Cu,In11.Cu,Edge.Cuts -o "$SVG" "$PCB" > /dev/null
magick -density 600 -background '#101418' "$SVG" -flatten -resize 2400x -depth 8 "$OUT/board-inner-signal.png"
