#!/usr/bin/env bash
# Board images for the README: 3D renders of both sides and an oblique view
# (kicad-cli), and a plot of the three inner signal layers (In2, In4, In5),
# which carry the command/address fly-by. ImageMagick trims the oblique view
# and turns the inner layer plot into a PNG; without it those steps are
# skipped.
#   ./render_images.sh [BOARD] [OUT_DIR]
set -euo pipefail
cd "$(dirname "$0")"
PCB="${1:-../hardware/ddr4_udimm_16gb_1rx8_wide.kicad_pcb}"
OUT="${2:-../docs/images}"
mkdir -p "$OUT"

render() {
  kicad-cli pcb render --quality high "$@" "$PCB" > /dev/null
}
render --side top --width 2400 --height 620 --zoom 3.35 -o "$OUT/board-top.png"
render --side bottom --width 2400 --height 620 --zoom 3.35 -o "$OUT/board-bottom.png"
render --width 2000 --height 1000 --zoom 1.45 --rotate '-55,0,-18' --perspective -o "$OUT/board-oblique.png"

if command -v magick > /dev/null; then
  magick "$OUT/board-oblique.png" -trim +repage -bordercolor none -border 20 \
    -depth 8 "$OUT/board-oblique.png"
  SVG=$(mktemp --suffix=.svg)
  trap 'rm -f "$SVG"' EXIT
  kicad-cli pcb export svg --mode-single --page-size-mode 2 --exclude-drawing-sheet \
    --drill-shape-opt 1 -l In2.Cu,In4.Cu,In5.Cu,Edge.Cuts -o "$SVG" "$PCB" > /dev/null
  magick -density 600 -background '#101418' "$SVG" -flatten -resize 2400x -depth 8 \
    "$OUT/board-inner-signal.png"
else
  echo "ImageMagick not found: skipping the trimmed oblique view and the inner layer plot"
fi
