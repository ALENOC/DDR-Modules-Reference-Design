#!/usr/bin/env bash
set -euo pipefail
export DDR4_16GB_WIDE_SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
exec "$DDR4_16GB_WIDE_SCRIPTS/../../ddr4-udimm-16gb-1rx8/scripts/build.sh" "$@"
