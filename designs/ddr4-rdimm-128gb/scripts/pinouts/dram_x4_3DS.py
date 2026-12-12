"""Design-local alias of the shared DDR4 x4 3DS 78-ball table.

The ballout lives in common/tools/ddrgen/pinouts/ddr4_x4_3DS.py (JEDEC 78-ball
x4 map, Micron MT40A8G4 4H 3DS, 8.0 mm x 12.0 mm); this module re-exports it so
design.py, the symbol library and the footprint generator share one table.
"""

from ddrgen.pinouts.ddr4_x4_3DS import (  # noqa: F401
    BALLS, BODY_HEIGHT, BODY_WIDTH, COLS, MPN, PITCH, ROWS, SIGNALS, ball_offset)
