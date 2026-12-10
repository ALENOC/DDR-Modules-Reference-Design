"""Single source of truth for the DDR4 RDIMM 128GB (36x x4, 2 logic ranks).

36x MT40A8G4 (32Gb 2H 3DS x4), 2 package ranks x 2 logic ranks (C0), 4RCD0232K,
no data buffers. Ballout: DDR4RCD02 253-ball FCBGA, MO-307A dual-pitch grid
(0.5 mm x 0.65 mm) per JESD82-31A.01 section 2.20 / Table 20. Layout: nine
columns by two rows of x4 3DS chips per package rank, spread to fill the board,
a single 4RCD0232K register (U1) in the central bay, 34AA04 SPD at the far
right column.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "common", "tools"))
sys.path.insert(0, HERE)

import pinouts.dram_x4_3DS as X4  # noqa: E402
from ddrgen.pinouts import ddr4_rcd02_253 as RCD02  # noqa: E402
from ddrgen.pinouts import ddr4_udimm_288 as EDGE  # noqa: E402

PROJECT = "ddr4-rdimm-128gb"
TITLE = "DDR4 RDIMM 128GB 2Rx8 (36x 32Gb x4)"
REVISION = "0.1"

CARD_W = 133.35
CARD_H = 31.25
CONTACT_TOP_Y = CARD_H - 2.60

# Micron MTA72ASS16G72PSZ-3S2B1: 36x MT40A8G4 (32Gb 2H 3DS x4)
DRAM_COUNT = 36
DRAM_WIDTH = 4   # x4 data width
DRAM_HEIGHT = 2  # 2H 3DS (2 die per chip)
DRAM_CAPACITY = 32  # Gb per chip (32Gb x4 device holds 16Gb per die)
# Raw chip total: 36 x 32Gb = 1152 Gb = 144 GB, of which 32 data chips
# (16 per package rank, 2 ECC chips per rank) give the 128 GB data capacity.
DATA_CHIPS = 32   # 16 data chips per package rank, x2 ranks
ECC_CHIPS = 4     # 2 ECC chips per package rank, x2 ranks
BOARD_CAPACITY = DATA_CHIPS * DRAM_CAPACITY  # 1024 Gb = 128 GB
RAW_CAPACITY = DRAM_COUNT * DRAM_CAPACITY   # 1152 Gb = 144 GB

# Multi-vendor DRAM mapping: the same 36x x4 3DS 32Gb topology is populated by
# any of the six suppliers below. MPNs flagged "to be verified" are placeholders
# pending the supplier datasheet; the ballout reference is JESD82-31A.01 Table 20.
VENDORS = {
    "micron": {"dram": "MT40A8G4", "module": "MTA72ASS16G72PSZ-3S2B1",
               "spd": "34AA04-I/ST", "ballout": "JESD82-31A.01 Table 20",
               "note": "to be verified"},
    "samsung": {"dram": "K4A8G4SDR-3DS2H-x4-32Gb", "module": "to be verified",
               "spd": "24AA04E-I/ST", "ballout": "JESD82-31A.01 Table 20",
               "note": "to be verified"},
    "sk_hynix": {"dram": "H5AN8G4NCJR-VLM", "module": "to be verified",
                "spd": "24AA04E-I/ST", "ballout": "JESD82-31A.01 Table 20",
                "note": "to be verified"},
    "intelligent_memory": {"dram": "IMMT40A8G4", "module": "to be verified",
                          "spd": "24AA04E-I/ST", "ballout": "JESD82-31A.01 Table 20",
                          "note": "to be verified"},
    "nanya": {"dram": "NT4A8G4SDR-3DS2H-x4-32Gb", "module": "to be verified",
             "spd": "24AA04E-I/ST", "ballout": "JESD82-31A.01 Table 20",
             "note": "to be verified"},
    "alliance_memory": {"dram": "AL40A8G4", "module": "to be verified",
                        "spd": "24AA04E-I/ST", "ballout": "JESD82-31A.01 Table 20",
                        "note": "to be verified"},
}
VENDOR = "micron"   # default supplier; any VENDORS key may be used


def vendor_of(name=VENDOR):
    """Vendor entry from the VENDORS table."""
    return VENDORS[name]


RANKS = 2        # package ranks
LOGIC_RANKS = 2  # logic ranks (C0)

RCD02_PINOUT = "ddr4_rcd02_253"
SPD = "ddr4"
DATA_BUFFERS = False
FLYBY_CA = True
FLYBY_DQ = False

POWER_NETS = ["GND", "VDD", "VTT", "VREFCA", "VDDSPD"]

# Chip -> index (0..35): 2 package ranks of 18 chips (16 data + 2 ECC each)
DRAMS = {"U16": 0, "U17": 1, "U18": 2, "U19": 3, "U20": 4, "U21": 5,
         "U22": 6, "U23": 7, "U24": 8, "U25": 9, "U26": 10, "U27": 11,
         "U28": 12, "U29": 13, "U30": 14, "U31": 15, "U32": 16, "U33": 17,
         "U34": 18, "U35": 19, "U36": 20, "U37": 21, "U38": 22, "U39": 23,
         "U40": 24, "U41": 25, "U42": 26, "U43": 27, "U44": 28, "U45": 29,
         "U46": 30, "U47": 31, "U48": 32, "U49": 33, "U50": 34, "U51": 35}

# Layout grid: nine byte-lane columns by two chip rows per package rank; each
# lane column holds the two x4 chips of one byte (DQ0..DQ3 and DQ4..DQ7), nine
# columns give 64 data + 8 parity bits. The front rank sits on F.Cu, the back
# rank is flipped onto B.Cu back to back at the same footprint positions. The
# single 4RCD0232K register (U1) sits in the central bay at the card mid-width,
# the 34AA04 SPD at the far right. The DRAMs are spread to occupy all useful
# board width and height, evenly pitched within each side of the central bay.
LANES = 9                 # byte-lane columns per package rank
ROWS = 2                  # chip rows per package rank
CHIPS_PER_RANK = LANES * ROWS   # 18 chips per package rank
CARD_MID_X = CARD_W / 2          # 66.675, card mid-width
CARD_MID_Y = CARD_H / 2          # 15.625, card mid-height
BAY_X = CARD_MID_X               # central bay centre (register U1)
CHIP_HALF_W = 3.25               # FBGA-82 body half-width (6.5 mm)
CHIP_HALF_H = 4.80               # FBGA-82 body half-height (9.6 mm)
RCD_HALF_W = 4.0                 # FBGA-253 body half-width (8.0 mm)
RCD_HALF_H = 6.75                # FBGA-253 body half-height (13.5 mm)
# Far right, at the card mid-height, rotated 90 deg on placement: the 34AA04
# pad span (5.7 mm) then runs vertically, reaching only 1.2 mm right of the
# centre. That keeps the pads 2.8 mm clear of the right-edge latch notch wall
# (CARD_W - 1.5 over the mid-height band) and the courtyard clear of the lane 7
# column, which an unrotated part could not do at any x between the two.
SPD_XY = (CARD_W - 5.5, CARD_MID_Y)
RCD_XY = (BAY_X, CARD_MID_Y)     # register in the central bay, on F.Cu

# Rows: symmetric about the card mid-height so the back rank, mirrored about the
# mid-height, lands on the front rank back to back (BACK_ROW_Y == FRONT_ROW_Y).
# Spread to fill the board vertically: the upper row clears the key notch (which
# reaches up to y = CARD_H - KEY_DEPTH) by 0.25 mm copper-to-edge, the lower row
# the chamfered top edge.
ROW_PITCH = 12.55
FRONT_ROW_Y = (round(CARD_MID_Y - ROW_PITCH / 2, 4), round(CARD_MID_Y + ROW_PITCH / 2, 4))  # 9.35, 21.9
BACK_ROW_Y = tuple(round(CARD_H - y, 4) for y in reversed(FRONT_ROW_Y))  # 9.35, 21.9 (stacked)

# Uniform horizontal pitch: every component column sits on one equidistant grid
# about the card centre, so the register U1, the ECC pair flanking it, and the
# eight data lanes are all the same distance apart horizontally. The pitch is
# capped by the rightmost data lane clearing the SPD courtyard.
_CLR = 0.10
_CRT_HW = 3.5                                     # FBGA-82 courtyard half-width
_SPD_CRT_HW = 3.85                                # TSSOP-8 courtyard half-width (leads)
LANE_PITCH = 10.8                                 # uniform column pitch, mm
ECC_LANE = LANES - 1                              # lane 8 carries the two ECC chips

# ECC chips (lane 8) flank the register at the register's own height, one pitch
# left and right of U1, equidistant from it and from the neighbouring data lanes.
ECC_L_X = BAY_X - LANE_PITCH                      # 55.875, left of the register
ECC_R_X = BAY_X + LANE_PITCH                      # 77.475, right of the register

# Data lane columns: lanes 0..3 step left of the left ECC chip, lanes 4..7 step
# right of the right ECC chip, all on the same pitch, so the whole field is
# equidistant about the card centre.
LANE_X = ([BAY_X - (5 - lane) * LANE_PITCH for lane in range(4)]
          + [BAY_X + (lane - 2) * LANE_PITCH for lane in range(4, 8)])


# VDD decoupling: one row of MLCCs along the lower spine of the board. The
# band below the DRAM fan-out (y < 4 mm) carries no signal copper (the lowest
# fan-out via sits at y = 4.15 mm), so neither the caps nor the GND/VDD
# stitching vias placed there block a routing corridor. 22x 100 nF + 22x 1 uF
# 0402 and 4x 10 uF 0603 bring the lumped PDN model peak from 244 mOhm to
# about 11 mOhm over 100 kHz - 100 MHz (scripts/si_pdn.py).
CAP_Y = 2.2
CAP_PITCH = 2.6          # 0402 row pitch; the courtyards clear at 2.6 mm
CAP_PITCH_10U = 3.2      # 0603 courtyards are wider, so the 10 uF group steps
CAP_SEQ = (["100n", "1u"] * 22) + ["10u"] * 4
_n0402 = sum(1 for v in CAP_SEQ if v != "10u")
_x0_10u = 6.0 + _n0402 * CAP_PITCH + 0.6
CAP_XY = []
for _i, _v in enumerate(CAP_SEQ):
    if _v == "10u":
        _j = sum(1 for u in CAP_SEQ[:_i] if u == "10u")
        CAP_XY.append((round(_x0_10u + _j * CAP_PITCH_10U, 3), CAP_Y))
    else:
        _j = sum(1 for u in CAP_SEQ[:_i] if u != "10u")
        CAP_XY.append((round(6.0 + _j * CAP_PITCH, 3), CAP_Y))
CAP_FPS = {"100n": "Capacitor_SMD:C_0402_1005Metric",
           "1u": "Capacitor_SMD:C_0402_1005Metric",
           "10u": "Capacitor_SMD:C_0603_1608Metric"}


def lane_x(lane, row=0):
    """Centre x of a byte-lane column: uniform pitch about the register. Lane 8
    (ECC) sits one pitch left (row 0) or right (row 1) of the register."""
    if lane <= 7:
        return LANE_X[lane]
    return ECC_L_X if row == 0 else ECC_R_X


def lane_y(rank, row):
    """Centre y of a chip: front rank rows on the card, back rank mirrored."""
    rows = FRONT_ROW_Y if rank == 0 else BACK_ROW_Y
    return rows[row]


def chip_center(ref):
    """Board position of a chip centre, from its reference designator."""
    i = DRAMS.get(ref)
    if i is None:
        raise KeyError(ref)
    b = i % CHIPS_PER_RANK          # chip index within the package rank
    lane, row = b // ROWS, b % ROWS
    if lane == ECC_LANE:
        # the ECC pair sits at the register's own height, one pitch either side
        return (round(ECC_L_X if row == 0 else ECC_R_X, 4), CARD_MID_Y)
    # no x shift between the ranks: the back rank mirrors the front one about
    # the card centre lines, and front/back balls of one net at the same spot
    # share a single fan-out via (ddrgen.viasites groups them as one demand)
    return (round(lane_x(lane, row), 4), round(lane_y(rank_of(ref), row), 4))


def rcd_center():
    """Board position of the register centre (single U1 in the central bay)."""
    return RCD_XY


NC_NAMES = {"NU", "RFU0", "RFU1", "RFU2/LCKE", "RFU3/LCOM2",
             "DODT0, NC", "DODT1, NC", "DC2, NC"}

# Canonical net names for plain RCD02 balls (JESD82-31A.01 Table 20).
NAME_MAP = {
    "CS0_n": "CS0", "CS1_n": "CS1",
    "BC0/CS2_n": "CS2", "BC1/CS3_n": "CS3",
    "DC0/CS2_n": "CS2", "DC1/CS3_n": "CS3",
    "DCS0_n": "CS0", "DCS1_n": "CS1",
    "CKE0": "CKE0", "CKE1": "CKE1",
    "BCKE0": "CKE0", "BCKE1": "CKE1",
    "DCKE0": "CKE0", "DCKE1": "CKE1",
    "BCKE": "CKE", "DCKE": "CKE",
    "ACT_n": "ACT_n", "DACT_n": "ACT_n", "BACT_n": "ACT_n",
    "ODT0": "ODT0", "ODT1": "ODT1",
    "BODT0": "ODT0", "BODT1": "ODT1", "BODT": "ODT",
    "ALERT_n": "ALERT_n", "RST_n": "RESET_n",
    "DRST_n": "RESET_n", "ERR_IN_n": "ERR_IN",
    "BFUNC": "BFUNC",
    "ZQ/CA_L": "ZQ",
    "SA0": "SA0", "SA1": "SA1", "SA2": "SA2",
    "SCL": "SCL", "SDA": "SDA",
    "BPA/RA": "BPA",
}

# Power rails -> shared nets.
POWER_MAP = {
    "VDD": "VDD", "VDDQ": "VDD", "VPP": "VPP",
    "AVDD": "VDD", "PVDD": "VDD",
    "VSS": "GND", "AVSS": "GND", "PVSS": "GND",
    "VREFCA": "VREFCA", "VrefCA": "VREFCA",
    "VDDSPD": "VDDSPD",
}


def rcd_pin_net(ball):
    """Net for a 4RCD0232K ball. Dual-function balls resolve to the DRAM-side
    name when the base is a DRAM signal (DA/DB prefix), else to the base."""
    name, _ = RCD02.BALLS[ball]
    if name in NC_NAMES:
        return None
    if name in POWER_MAP:
        return POWER_MAP[name]
    # Resolve dual-function balls: DA/DB/AC prefixes are DRAM-side signals, so
    # they take the second (DRAM) name; controller-side balls keep the base.
    if "/" in name:
        base, alt = name.split("/")
        name = alt if base.startswith(("DA", "DB", "AC")) else base
    # Differential pairs: _t -> _P, _c -> _N (COORDINATION.md net naming).
    if name.endswith("_t"):
        return name[:-2] + "_P"
    if name.endswith("_c"):
        return name[:-2] + "_N"
    return NAME_MAP.get(name, name)


def lane_of(ref):
    """Byte-lane index for a DRAM chip (0..8 within its package rank; the two
    ranks share the DQ/DQS/DM bus, so both ranks map onto the same nine
    lanes and the same net names)."""
    i = DRAMS.get(ref, 0)
    return (i % CHIPS_PER_RANK) // ROWS


def rank_of(ref):
    """Package-rank index (0 or 1) for a DRAM chip."""
    i = DRAMS.get(ref, 0)
    return i // CHIPS_PER_RANK


def dram_pin_net(ref, ball):
    """Net for an MT40A8G4 x4-3DS ball. Data is lane-based; die-address C0..C10
    and RFU are not connected on this reference board."""
    name, _ = X4.BALLS[ball]
    b = lane_of(ref)
    if name in {"RFU0", "RFU1", "RFU2", "RFU3", "RFU4", "RFU5", "RFU6", "RFU7"}:
        return None
    if name in {"C0", "C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8", "C9", "C10"}:
        return None
    if name in ("VDD", "VDDQ"):
        return "VDD"
    if name in ("VSS", "VSSQ"):
        return "GND"
    if name in ("VREFCA", "VREFCA2"):
        return "VREFCA"
    if name.startswith("DQ") and name[2:].isdigit():
        # x4 lane topology: the two chips of one byte lane each carry a nibble
        # (row 0 drives DQ0..DQ3, row 1 DQ4..DQ7), so the bit index carries
        # the chip row offset and the lane nets run DQ{lane}_0..DQ{lane}_7,
        # matching the edge connector DQ numbering one to one.
        row = (DRAMS[ref] % CHIPS_PER_RANK) % ROWS
        bit = int(name[2:]) + 4 * row
        return f"DQ{b}_{bit}"
    if name == "DQS_t":
        return f"DQS{b}_P"
    if name == "DQS_c":
        return f"DQS{b}_N"
    if name == "DQS2_t":
        return f"DQS{b}_P2"
    if name == "DQS2_c":
        return f"DQS{b}_N2"
    if name == "DM_n":
        return f"DM{b}_n"
    if name == "DM2_n":
        return f"DM{b}_n2"
    if name == "ZQ":
        return f"ZQ_{ref}"
    if name == "ZQ2":
        return f"ZQ2_{ref}"
    if name == "CK_t":
        return f"CK{rank_of(ref)}_P"
    if name == "CK_c":
        return f"CK{rank_of(ref)}_N"
    if name in ("CKE0", "CKE1"):
        return name
    if name in ("CS0", "CS1"):
        return f"{name}_{rank_of(ref)}"
    if name == "ACT_n":
        return "ACT_n"
    if name == "ODT":
        return f"ODT_{ref}"
    if name == "ALERT_n":
        return "ALERT_n"
    if name == "RESET_n":
        return "RESET_n"
    if name == "TEN":
        return "TEN"
    if name.startswith("A") and name[1:].isdigit():
        return f"DA{name[1:]}"   # fly-by CA bus, matches the RCD DA balls
    if name.startswith("BA") and name[2:].isdigit():
        return f"DBA{name[2:]}"  # bank bits, shared with the RCD DBA balls
    if name.startswith("BG") and name[2:].isdigit():
        return f"DBG{name[2:]}"  # bank-group bits, shared with the RCD DBG balls
    raise KeyError(name)


def dram_center(ref):
    """Chip centre on the board; back rank mirrors the ball offsets in y."""
    return chip_center(ref)


# The back rank sits back to back on the front rank at the same footprint
# positions (no x shift); its ball offsets are flipped in y (ball_xy), since the
# x4 ballout is not y-symmetric and the part is seen through the board.


def ball_xy(ref, ball):
    """Board position of a ball: chip centre + ballout offset, footprint
    unrotated so the position matches the footprint pad directly."""
    cx, cy = chip_center(ref)
    dx, dy = X4.ball_offset(ball)
    if rank_of(ref) == 1:
        dy = -dy   # back rank flipped: seen through the board
    return (round(cx + dx, 4), round(cy + dy, 4))


def rcd_ball_xy(ball):
    """Board position of a register ball, single U1 in the central bay."""
    cx, cy = rcd_center()
    dx, dy = RCD02.ball_offset(ball)
    return (round(cx + dx, 4), round(cy + dy, 4))


FP_EDGE = "ddr_modules:DDR4_UDIMM_288_CardEdge"


def edge_net(name):
    """Net for one of the 288 edge contacts of this RDIMM, or None when the
    contact carries no signal on the module. The edge brings the controller
    side to the register (CA bus) and the data bus straight to the DRAMs;
    contact names follow the 288-pin table and are mapped onto the design
    net names (RA/BA bank bits, DQ lane bits, CK_P/CK_N pairs)."""
    n = name.split("/")[0]           # DM0_n/DBI0_n -> DM0_n, A10/AP -> A10
    if n == "NC":
        return None
    if n == "VSS":
        return "GND"
    if n in ("VDD", "VPP", "VTT", "VREFCA", "VDDSPD"):
        return n
    if n in ("RESET_n", "ALERT_n", "ACT_n", "CKE0", "CKE1",
             "ODT0", "ODT1", "SA0", "SA1", "SA2", "SCL", "SDA",
             "WE_n", "CAS_n", "RAS_n", "BA0", "BA1"):
        return n
    if n == "CS0_n":
        return "CS0"
    if n == "CS1_n":
        return "CS1"
    if n == "EVENT_n":
        return "ERR_IN"
    if n == "PARITY":
        return "DPAR"
    if n in ("CK0_t", "CK1_t"):
        return n[:-2] + "_P"
    if n in ("CK0_c", "CK1_c"):
        return n[:-2] + "_N"
    if n in ("BG0", "BG1"):
        return None                  # no controller-side bank-group net here
    if n.startswith("CB"):
        return None                  # parity check bits not wired on this board
    if n.startswith("DQ") and n[2:].isdigit():
        i = int(n[2:])
        return f"DQ{i // 8}_{i % 8}"
    if n.startswith("DQS") and n[3].isdigit():
        return f"DQS{int(n[3])}_P" if n.endswith("_t") else f"DQS{int(n[3])}_N"
    if n.startswith("DM") and n.endswith("_n"):
        return f"DM{int(n[2:-2])}_n"
    if n.startswith("A") and n[1:].isdigit():
        return f"RA{n[1:]}"
    raise KeyError(name)


class Part:
    def __init__(self, ref, lib_id, value, footprint, pins, sheet, mpn="", note="", dnp=False):
        self.ref, self.lib_id, self.value, self.footprint = ref, lib_id, value, footprint
        self.pins = pins
        self.sheet, self.mpn, self.note, self.dnp = sheet, mpn, note, dnp


def build_parts():
    parts = []
    # Single register clock driver (4RCD0232K) in the central bay
    pins = {ball: rcd_pin_net(ball) for ball in RCD02.BALLS}
    parts.append(Part("U1", "ddr_modules:DDR4RCD02", "4RCD0232K",
                      "ddr_modules:FBGA-253_8x13.5mm_P0.5x0.65mm", pins, "rcd",
                      mpn="4RCD0232K", note="RCD U1"))
    # DRAMs (36x x4)
    for i, ref in enumerate([f"U{16 + i}" for i in range(36)]):
        rank = i // 18   # package rank 0 (U16..U33) or 1 (U34..U51)
        b = i % 18       # chip index within the package rank (0..17)
        pins = {ball: dram_pin_net(ref, ball) for ball in X4.BALLS}
        parts.append(Part(ref, "ddr_modules:DDR4_SDRAM_x4_3DS", "MT40A8G4",
                          "ddr_modules:FBGA-82_6.5x9.6mm_P0.8mm", pins,
                          "dram_0_17" if rank == 0 else "dram_18_35",
                          mpn="MT40A8G4", note=f"rank {rank} chip {b}"))
    # SPD EEPROM
    parts.append(Part("U15", "ddr_modules:34AA04-ST", "34AA04-I/ST",
                      "Package_SO:TSSOP-8_4.4x3mm_P0.65mm",
                      {"1": "SA0", "2": "SA1", "3": "SA2", "4": "GND",
                       "5": "SDA", "6": "SCL", "7": None, "8": "VDDSPD"},
                      "spd_power", mpn="34AA04-I/ST"))
    # VDD decoupling row along the lower spine, one part per CAP_SEQ entry
    for i, (val, _xy) in enumerate(zip(CAP_SEQ, CAP_XY)):
        parts.append(Part(f"C{i + 1}", "Device:C", val, CAP_FPS[val],
                          {"1": "VDD", "2": "GND"}, "spd_power",
                          note=f"VDD decoupling {val}"))
    # edge connector: the 288 gold-finger contacts, front pins 1-144 on F.Cu,
    # back pins 145-288 on B.Cu, pin 145 behind pin 1
    pins = {str(p): edge_net(n) for p, n in EDGE.PINS.items()}
    parts.append(Part("J1", "ddr_modules:DDR4_UDIMM_288", "DDR4_UDIMM_288",
                      FP_EDGE, pins, "connector",
                      note="288-pin card edge, 0.85 mm pitch"))
    return parts


PARTS = build_parts()
BY_REF = {p.ref: p for p in PARTS}


def all_nets():
    nets = set()
    for p in PARTS:
        nets.update(n for n in p.pins.values() if n)
    return sorted(nets)


def net_pins():
    out = {}
    for p in PARTS:
        for pin, n in p.pins.items():
            if n:
                out.setdefault(n, []).append((p.ref, pin))
    return out


def ca_flyby_nets():
    """Command/address nets the register drives: a ball on U1 and at least one
    DRAM, data, SPD, references and supplies excluded. Each one is a pair of
    symmetric 19 node branches (U1 plus the 18 chips on each side of the bay)
    under the dual-branch RDIMM fan-out topology."""
    out = []
    for net, pins in sorted(net_pins().items()):
        refs = {r for r, _ in pins}
        if ("U1" in refs and (refs & set(DRAMS))
                and not net.startswith(("DQ", "DQS", "DM"))
                and net not in POWER_NETS and net != "VPP"):
            out.append(net)
    return out


CA_FLYBY = ca_flyby_nets()


def branch_of(ref):
    """CA fan-out branch of a chip: "L" or "R" side of the register bay. The
    register U1 drives two symmetric fly-by branches, one through the chip
    columns left of the central bay (lanes 0..3 plus the left ECC chip) and
    one through the columns right of it (lanes 4..7 plus the right ECC chip);
    both branches have the same column distances from the register."""
    return "L" if chip_center(ref)[0] < BAY_X else "R"


def ca_branches(net):
    """Dual-branch fly-by order of a register-driven net (the RDIMM topology):
    {"L": chain, "R": chain}, each starting at the U1 fan-out site and running
    fly-by outward from the register -- nearest column first, front rank before
    back rank at equal distance. The two branches are mirror symmetric about
    the central bay, so no chain crosses the field any more. J1 is the
    controller lead-in to U1 and is not a branch node."""
    by_ref = {}
    for ref, pin in net_pins()[net]:
        by_ref.setdefault(ref, (ref, pin))
    head = [by_ref["U1"]]
    sides = {"L": [], "R": []}
    for ref in by_ref:
        if ref == "U1" or ref not in DRAMS:
            continue
        sides[branch_of(ref)].append(by_ref[ref])

    def site_proxy(rp):
        """Board y the fan-out via of the chip's ball lands at: the ball row
        escapes toward the near board edge on the front rank and toward the
        mirrored edge on the back rank, so the site sits below the chip centre
        on rank 0 and above it on rank 1. Used only to order the branch: the
        column-first fly-by sweeps each column as a short serpentine over its
        four stacked fan-out sites instead of crossing the field between the
        mirrored front and back ranks."""
        ref, ball = rp
        cx, cy = chip_center(ref)
        dy = X4.ball_offset(ball)[1]
        if rank_of(ref) == 1:
            dy = -dy
        return cy + dy

    for side in sides:
        # column distance from the bay, nearest first; within each column the
        # fan-out sites are swept as a serpentine (alternating direction per
        # column), so consecutive columns meet at the same board edge and no
        # hop crosses the field between the mirrored front and back ranks
        cols = sorted({abs(chip_center(rp[0])[0] - BAY_X) for rp in sides[side]})
        col_idx = {c: i for i, c in enumerate(cols)}
        def key(rp):
            i = col_idx[abs(chip_center(rp[0])[0] - BAY_X)]
            y = site_proxy(rp)
            return (i, y if i % 2 == 0 else -y, rank_of(rp[0]), rp[0])
        sides[side].sort(key=key)
    return {side: head + refs for side, refs in sides.items()}


def ca_chain_order(net):
    """Fly-by node order of a register-driven net as one sequence: U1, then the
    left branch, then the right branch. The branch boundary is where the chain
    restarts at U1's site; tools that need the branches separately use
    ca_branches()."""
    br = ca_branches(net)
    return br["L"] + br["R"][1:]


def ca_chain_refs(net):
    """Reference labels of the chain in ca_chain_order, U1 first."""
    return [ref for ref, _ in ca_chain_order(net)]

if __name__ == "__main__":
    np_ = net_pins()
    print(len(PARTS), "parts,", len(np_), "nets")
    print("data capacity:", BOARD_CAPACITY, "Gb =", BOARD_CAPACITY // 8, "GB")
    print("raw chip capacity:", RAW_CAPACITY, "Gb =", RAW_CAPACITY // 8, "GB")
