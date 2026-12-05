"""DDR4 RDIMM 128GB reference design: Micron MTA72ASS16G72PSZ-3S2B1 topology.

36x MT40A8G4 (32Gb 2H 3DS x4), 2 package ranks x 2 logic ranks (C0), 4RCD0232K,
no data buffers.

Ballout: DDR4RCD02 253-ball FCBGA, 15x20 grid per JESD82-31A.01 Table 20.
"""

PROJECT = "ddr4-rdimm-128gb"
REPO = "/home/ale/Projects/DDR-Modules-Reference-Designs"

CARD_W = 133.35  # DDR4 RDIMM length (MO-307)
CARD_H = 31.25   # DDR4 RDIMM height
EDGE = 0.0       # no edge contact (RDIMM has no edge connector)

# Micron MTA72ASS16G72PSZ-3S2B1: 36x MT40A8G4 (32Gb 2H 3DS x4)
DRAM_COUNT = 36
DRAM_WIDTH = 4   # x4 data width
DRAM_HEIGHT = 2  # 2H 3DS
DRAM_CAPACITY = 32  # Gb per chip
BOARD_CAPACITY = DRAM_COUNT * DRAM_HEIGHT * DRAM_CAPACITY  # 128 Gb total

RANKS = 2        # package ranks
LOGIC_RANKS = 2  # logic ranks (C0)

# DDR4RCD02 253-ball FCBGA
RCD02_PINOUT = "ddr4_rcd02_253"  # pinout module name

SPD = "ddr4"  # SPD generator family

# No data buffers (standard DDR4 RDIMM)
DATA_BUFFERS = False

# Fly-by topology for CA (address/command) signals
FLYBY_CA = True
FLYBY_DQ = False  # RDIMM uses point-to-point or fly-by for DQ (register clock driver)
