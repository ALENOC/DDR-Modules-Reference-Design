"""Single source of truth for the DDR4 RDIMM 128GB (36x x4 4H 3DS, 2S4Rx4).

36x MT40A8G4 (32Gb 4H 3DS x4, JEDEC 78-ball FBGA 8.0 x 12.0 mm) in 2 package
ranks of 18 chips, each with 4 logic ranks (chip IDs C0/C1), one 4RCD0232K
register (U1) and no data buffers. Register ballout: DDR4RCD02 253-ball FCBGA,
MO-307A dual-pitch grid (0.5 mm x 0.65 mm) per JESD82-31A.01 Table 20. The host
command bus (D* balls) enters the register; the register drives the left
(QA* outputs) and the right (QB* outputs) side DRAMs with one fly-by chain per
side and per net. Layout: nine columns by two rows of x4 3DS chips per package
rank, spread to fill the board, U1 in the central bay, 34AA04 SPD at the far
right column.
"""

import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "common", "tools"))
sys.path.insert(0, HERE)

import pinouts.dram_x4_3DS as X4  # noqa: E402
from ddrgen.pinouts import ddr4_rdimm_288 as EDGE  # noqa: E402
from ddrgen.pinouts import ddr4_rcd02_253 as RCD02  # noqa: E402

PROJECT = "ddr4-rdimm-128gb"
TITLE = "DDR4 RDIMM 128GB 2S4Rx4 (36x 32Gb 4H 3DS x4)"
REVISION = "0.1"

CARD_W = 133.35
CARD_H = 31.25
CONTACT_TOP_Y = CARD_H - 2.60

# Micron MTA72ASS16G72PSZ-3S2B1: 36x MT40A8G4 (32Gb 4H 3DS x4)
DRAM_COUNT = 36
DRAM_WIDTH = 4   # x4 data width
DRAM_HEIGHT = 4  # 4H 3DS (4 die per chip)
DRAM_CAPACITY = 32  # Gb per chip (32Gb x4 device holds 8Gb per die)
# Raw chip total: 36 x 32Gb = 1152 Gb = 144 GB, of which 32 data chips
# (16 per package rank, 2 ECC chips per rank) give the 128 GB data capacity.
DATA_CHIPS = 32   # 16 data chips per package rank, x2 ranks
ECC_CHIPS = 4     # 2 ECC chips per package rank, x2 ranks
BOARD_CAPACITY = DATA_CHIPS * DRAM_CAPACITY  # 1024 Gb = 128 GB
RAW_CAPACITY = DRAM_COUNT * DRAM_CAPACITY   # 1152 Gb = 144 GB

VENDORS = {
    "micron": {"dram": "MT40A8G4", "module": "MTA72ASS16G72PSZ-3S2B1",
               "spd": "34AA04-I/ST", "ballout": "JESD82-31A.01 Table 20",
               "note": "to be verified"},
}
VENDOR = "micron"   # default supplier; any VENDORS key may be used


def vendor_of(name=VENDOR):
    """Vendor entry from the VENDORS table."""
    return VENDORS[name]


RANKS = 2        # package ranks
LOGIC_RANKS = 4  # logic ranks (4H 3DS, chip IDs C0/C1)

RCD02_PINOUT = "ddr4_rcd02_253"
SPD = "ddr4"
DATA_BUFFERS = False
FLYBY_CA = True
FLYBY_DQ = False

POWER_NETS = ["GND", "VDD", "VPP", "VTT", "VREFCA", "QVREFCA", "VDDSPD"]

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
CHIP_HALF_W = 4.0                # FBGA-78 body half-width (8.0 mm)
CHIP_HALF_H = 6.0                # FBGA-78 body half-height (12.0 mm)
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
_CRT_HW = 4.25                                    # FBGA-78 courtyard half-width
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
    # (the back rank is mirrored in x, so the shared spot is the mirrored ball)
    return (round(lane_x(lane, row), 4), round(lane_y(rank_of(ref), row), 4))


def rcd_center():
    """Board position of the register centre (single U1 in the central bay)."""
    return RCD_XY


def branch_of(ref):
    """Side of a chip: "L" if its centre is left of the central bay (driven by
    the register QA outputs), else "R" (QB outputs). Each side holds 9 chip
    positions x 2 package ranks = 18 chips."""
    return "L" if chip_center(ref)[0] < BAY_X else "R"


SIDE_PREFIX = {"L": "QA", "R": "QB"}

# Register balls that stay unconnected: reserved, LRDIMM data buffer control
# (BCOM/BCK/BODT/BCKE/BVrefCA) and the chip ID output C2 of both sides.
RCD_NC = {"NU", "RFU0", "RFU1", "RFU2/LCKE", "RFU3/LCOM2",
          "BCOM0", "BCOM1", "BCOM2", "BCOM3", "BCK_t", "BCK_c", "BODT",
          "BCKE", "BVrefCA", "QAC2", "QBC2"}

# Host side input balls whose net name is the ball name (first function only).
_RCD_HOST_SAME = {"DBA0", "DBA1", "DBG0", "DBG1", "DACT_n", "DPAR", "DCS0_n",
                  "DCS1_n", "DCKE0", "DCKE1", "DODT0", "DODT1", "DC2",
                  "SA0", "SA1", "SA2", "SCL", "SDA", "VDDSPD", "ALERT_n",
                  "QRST_n"}


def rcd_pin_net(ball):
    """Net for a 4RCD0232K ball (JESD82-31A.01 Table 20 names). Host inputs
    D* keep their name, the QA* / QB* outputs become {QA|QB}_<signal>, the DRAM
    clocks Y{k}_t/_c become Y{k}_P/_N."""
    name, _ = RCD02.BALLS[ball]
    if name in RCD_NC:
        return None
    first = name.split("/")[0]
    if name in ("VDD", "AVDD", "PVDD"):
        return "VDD"
    if name in ("VSS", "AVSS", "PVSS", "BFUNC"):
        return "GND"
    if name == "VrefCA":
        return "VREFCA"
    if name == "QVrefCA":
        return "QVREFCA"
    if name == "ZQCAL":
        return "ZQ_U1"
    if name in _RCD_HOST_SAME:
        return name
    if name == "DRST_n":
        return "RESET_n"
    if name == "ERROR_IN_n":
        return "DRAM_ALERT_n"
    if name == "CK_t":
        return "CK0_P"
    if name == "CK_c":
        return "CK0_N"
    if re.fullmatch(r"D(A\d+|C[01])", first):
        return first                      # DA0..DA17, DA14/DWE_n -> DA14, DC0/DCS2_n -> DC0
    if re.fullmatch(r"Y\d_[tc]", first):
        return f"Y{first[1]}_{'P' if first[3] == 't' else 'N'}"
    m = re.fullmatch(r"(QA|QB)(.+)", first)
    if m:
        return f"{m.group(1)}_{m.group(2)}"   # QAA8 -> QA_A8, QBBA0 -> QB_BA0
    raise KeyError(name)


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


CLOCK_OF = {("L", 0): 1, ("L", 1): 3, ("R", 0): 0, ("R", 1): 2}

_DRAM_CA = {"WE_n/A14": "A14", "CAS_n/A15": "A15", "RAS_n/A16": "A16",
            "A10/AP": "A10", "A12/BC_n": "A12"}

# JEDEC DDR4 address mirroring of the back package rank (rank 1): the back
# DRAMs are flipped left to right, so the ball names below swap with their
# partner. The x mirror maps ballout column c to 10 - c, which is exactly the
# pairing below (A3 at K7 sits under A4 at K3), and the DQ2/DQ3 swap is the
# bit swap inside the nibble. Every other pin keeps its own name.
MIRROR_RANK1 = {"A3": "A4", "A5": "A6", "A7": "A8", "A11": "A13",
                "BA0": "BA1", "BG0": "BG1", "DQ2": "DQ3"}
MIRROR_RANK1.update({v: k for k, v in list(MIRROR_RANK1.items())})


def clock_of(ref):
    """Register clock output index k (Y{k}) that drives a chip."""
    return CLOCK_OF[(branch_of(ref), rank_of(ref))]


def dram_pin_net(ref, ball):
    """Net for an MT40A8G4 x4 3DS ball (78-ball JEDEC map). Data is lane based
    (row 0 carries DQ0..3, row 1 DQ4..7 of its byte lane); command, address
    and clock nets are the register outputs of the chip's side. On the back
    package rank (rank 1) the ball name is replaced by its mirror partner
    before the net is computed (JEDEC address mirroring)."""
    name, _ = X4.BALLS[ball]
    if rank_of(ref) == 1:
        name = MIRROR_RANK1.get(name, name)
    side = SIDE_PREFIX[branch_of(ref)]
    r = rank_of(ref)
    lane = lane_of(ref)
    row = (DRAMS[ref] % CHIPS_PER_RANK) % ROWS
    if name in ("NF", "NC", "C2"):
        return None
    if name in ("VDD", "VDDQ"):
        return "VDD"
    if name in ("VSS", "VSSQ", "TEN"):
        return "GND"
    if name == "VPP":
        return "VPP"
    if name == "VREFCA":
        return "QVREFCA"
    if name == "ZQ":
        return f"ZQ_{ref}"
    if re.fullmatch(r"DQ\d", name):
        return f"DQ{lane}_{int(name[2:]) + 4 * row}"
    if name == "DQS_t":
        return f"DQS{lane + 9 * row}_P"
    if name == "DQS_c":
        return f"DQS{lane + 9 * row}_N"
    if name == "CS_n":
        return f"{side}_CS{r}_n"
    if name == "CKE":
        return f"{side}_CKE{r}"
    if name == "ODT":
        return f"{side}_ODT{r}"
    if name == "CK_t":
        return f"Y{clock_of(ref)}_P"
    if name == "CK_c":
        return f"Y{clock_of(ref)}_N"
    if name == "RESET_n":
        return "QRST_n"
    if name == "ALERT_n":
        return "DRAM_ALERT_n"
    if name in _DRAM_CA:
        return f"{side}_{_DRAM_CA[name]}"
    if name in ("ACT_n", "PAR", "C0", "C1") or re.fullmatch(r"A\d+|BA\d|BG\d", name):
        return f"{side}_{name}"
    raise KeyError(name)


def dram_center(ref):
    """Chip centre on the board; back rank mirrors the ball offsets in x."""
    return chip_center(ref)


# The back rank sits back to back on the front rank at the same footprint
# positions (no y shift); its ball offsets are flipped in x (ball_xy), since the
# x4 ballout is not x-symmetric and the part is seen through the board.


def ball_xy(ref, ball):
    """Board position of a ball: chip centre + ballout offset, footprint
    unrotated so the position matches the footprint pad directly."""
    cx, cy = chip_center(ref)
    dx, dy = X4.ball_offset(ball)
    if rank_of(ref) == 1:
        dx = -dx   # back rank flipped left to right: seen through the board
    return (round(cx + dx, 4), round(cy + dy, 4))


def rcd_ball_xy(ball):
    """Board position of a register ball, single U1 in the central bay."""
    cx, cy = rcd_center()
    dx, dy = RCD02.ball_offset(ball)
    return (round(cx + dx, 4), round(cy + dy, 4))


FP_EDGE = "ddr_modules:DDR4_UDIMM_288_CardEdge"


def edge_net(name):
    """Net for one of the 288 edge contacts of this RDIMM, or None when the
    contact carries no signal on the module. The host command bus goes to the
    register inputs (D* nets) and the data bus straight to the DRAMs; contact
    names follow ddr4_rdimm_288.PINS."""
    n = name.split("/")[0]
    if name == "NC/C2":
        return "DC2"
    if name == "CS2_n/C0":
        return "DC0"
    if name == "CS3_n/C1":
        return "DC1"
    if name in ("WE_n/A14", "CAS_n/A15", "RAS_n/A16"):
        return "DA" + name.split("/")[1][1:]
    if n in ("NC", "CK1_t", "CK1_c", "EVENT_n"):
        return None
    if n == "VSS":
        return "GND"
    if n in ("VDD", "VPP", "VTT", "VREFCA", "VDDSPD", "RESET_n", "ALERT_n",
             "SA0", "SA1", "SA2", "SCL", "SDA"):
        return n
    m = re.fullmatch(r"DQ(\d+)", n)
    if m:
        i = int(m.group(1))
        return f"DQ{i // 8}_{i % 8}"
    m = re.fullmatch(r"CB(\d)", n)
    if m:
        return f"DQ8_{m.group(1)}"
    m = re.fullmatch(r"DQS(\d+)_([tc])", n)
    if m:
        return f"DQS{m.group(1)}_{'P' if m.group(2) == 't' else 'N'}"
    if re.fullmatch(r"A\d+", n):
        return "D" + n
    if re.fullmatch(r"BA\d|BG\d", n):
        return "D" + n
    simple = {"ACT_n": "DACT_n", "PARITY": "DPAR", "CS0_n": "DCS0_n",
              "CS1_n": "DCS1_n", "CKE0": "DCKE0", "CKE1": "DCKE1",
              "ODT0": "DODT0", "ODT1": "DODT1", "CK0_t": "CK0_P",
              "CK0_c": "CK0_N"}
    if n in simple:
        return simple[n]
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
                          "ddr_modules:FBGA-78_8x12mm_P0.8mm", pins,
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
    parts.append(Part("J1", "ddr_modules:DDR4_RDIMM_288", "DDR4_RDIMM_288",
                      FP_EDGE, pins, "connector",
                      note="288-pin card edge, 0.85 mm pitch"))
    return parts


PARTS = build_parts()   # base parts; terminations, ZQ resistors and the extra
                        # capacitors are appended below, once the chains exist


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


_BASE_NET_PINS = net_pins()   # base parts only: the added passives never join a chain


def ca_flyby_nets():
    """Register-driven nets with DRAM loads: a U1 ball and at least one DRAM
    ball, data, supplies, QVREFCA and the clocks Y* excluded. The 64 side nets
    plus QRST_n and DRAM_ALERT_n."""
    out = []
    for net, pins in sorted(_BASE_NET_PINS.items()):
        refs = {r for r, _ in pins}
        if ("U1" in refs and (refs & set(DRAMS))
                and not net.startswith(("DQ", "DQS", "DM", "Y"))
                and net not in POWER_NETS):
            out.append(net)
    return out


CA_FLYBY = ca_flyby_nets()


def _site_proxy(rp):
    """Board y the fan-out via of the chip's ball lands at: the ball row escapes
    toward the near board edge on both ranks (the back rank is mirrored in x,
    not in y), so the site sits at the ball's own y offset from the chip centre.
    Used only to order a chain."""
    ref, ball = rp
    cx, cy = chip_center(ref)
    dy = X4.ball_offset(ball)[1]
    if rank_of(ref) == 1:
        dy = -dy
    return cy + dy


def _order_side(chips):
    """Fly-by order of the chips (ref, ball) of one side: column nearest the
    register first, serpentine within each column (alternating direction per
    column), front rank before back rank at equal key."""
    cols = sorted({abs(chip_center(rp[0])[0] - BAY_X) for rp in chips})
    col_idx = {c: i for i, c in enumerate(cols)}

    def key(rp):
        i = col_idx[abs(chip_center(rp[0])[0] - BAY_X)]
        y = _site_proxy(rp)
        return (i, y if i % 2 == 0 else -y, rank_of(rp[0]), rp[0])
    return sorted(chips, key=key)


def ca_branches(net):
    """Fly-by chains of a register-driven net, only the populated sides:
    {"L": [("U1", ball), (chip, ball), ...]} for QA_* nets, {"R": ...} for QB_*
    nets, both for QRST_n and DRAM_ALERT_n. J1 is the host lead-in to U1 and is
    not a chain node."""
    by_ref = {}
    for ref, pin in _BASE_NET_PINS[net]:
        by_ref.setdefault(ref, (ref, pin))
    head = [by_ref["U1"]]
    sides = {"L": [], "R": []}
    for ref in by_ref:
        if ref == "U1" or ref not in DRAMS:
            continue
        sides[branch_of(ref)].append(by_ref[ref])
    return {side: head + _order_side(chips)
            for side, chips in sides.items() if chips}


def clock_branches(k):
    """Chain of DRAM clock Y{k}: (side, chain_P, chain_N), each chain
    [("U1", ball), (chip, ball), ...] over the 9 chips the clock drives."""
    nets = (f"Y{k}_P", f"Y{k}_N")
    chains = []
    for net in nets:
        by_ref = {}
        for ref, pin in _BASE_NET_PINS[net]:
            by_ref.setdefault(ref, (ref, pin))
        chains.append(by_ref)
    side = branch_of(next(r for r in chains[0] if r in DRAMS))
    order = [rp[0] for rp in _order_side([rp for r, rp in chains[0].items() if r in DRAMS])]
    out = [[chains[i]["U1"]] + [chains[i][r] for r in order] for i in range(2)]
    return side, out[0], out[1]


def ca_chain_order(net):
    """Fly-by node order of a register-driven net as one sequence: U1, then the
    populated sides (L before R), U1 once."""
    br = ca_branches(net)
    out = []
    for side in ("L", "R"):
        if side in br:
            out += br[side] if not out else br[side][1:]
    return out


def ca_chain_refs(net):
    """Reference labels of the chain in ca_chain_order, U1 first."""
    return [ref for ref, _ in ca_chain_order(net)]


# ---- added passives ------------------------------------------------------
_R0402 = "Resistor_SMD:R_0402_1005Metric"
_C0402 = "Capacitor_SMD:C_0402_1005Metric"
_SIDE_NETS = ([f"A{i}" for i in range(18)]
              + ["BA0", "BA1", "BG0", "BG1", "ACT_n", "PAR", "C0", "C1",
                 "CS0_n", "CS1_n", "CKE0", "CKE1", "ODT0", "ODT1"])


def _add_r(ref, value, pin1, pin2, sheet, note):
    PARTS.append(Part(ref, "Device:R", value, _R0402,
                      {"1": pin1, "2": pin2}, sheet, note=note))


# 1. CA far-end terminations: (ref, net, side, end_ref, end_ball)
TERMINATIONS = []
for _side in ("L", "R"):
    for _sig in _SIDE_NETS:
        _net = f"{SIDE_PREFIX[_side]}_{_sig}"
        _end_ref, _end_ball = ca_branches(_net)[_side][-1]
        TERMINATIONS.append((f"R{len(TERMINATIONS) + 1}", _net, _side, _end_ref, _end_ball))
assert len(TERMINATIONS) == 64
# QRST_n and DRAM_ALERT_n are never terminated
assert not {t[1] for t in TERMINATIONS} & {"QRST_n", "DRAM_ALERT_n"}
for _ref, _net, _side, _end, _ball in TERMINATIONS:
    _add_r(_ref, "28R7", _net, "VTT", "rcd", f"CA far-end 28R7 {_net} at {_end}")

# 2. clock terminations: (ref, k, side, end_ref), 82R across each pair
CLOCK_TERMINATIONS = []
for _k in range(4):
    _side, _cp, _cn = clock_branches(_k)
    CLOCK_TERMINATIONS.append((f"R{len(TERMINATIONS) + _k + 1}", _k, _side, _cp[-1][0]))
for _ref, _k, _side, _end in CLOCK_TERMINATIONS:
    _add_r(_ref, "82R", f"Y{_k}_P", f"Y{_k}_N", "rcd", f"clock far-end 82R Y{_k} at {_end}")

# 3. ZQ resistors: 240R 1 %, one per DRAM and one for U1 (last)
ZQ_RESISTORS = []
for _ref in list(DRAMS) + ["U1"]:
    ZQ_RESISTORS.append((f"R{len(TERMINATIONS) + len(CLOCK_TERMINATIONS) + len(ZQ_RESISTORS) + 1}", _ref))
for _rr, _ref in ZQ_RESISTORS:
    _sheet = "rcd" if _ref == "U1" else ("dram_0_17" if rank_of(_ref) == 0 else "dram_18_35")
    _add_r(_rr, "240R", f"ZQ_{_ref}", "GND", _sheet, f"ZQ 240R 1% for {_ref}")

# 4. DRAM_ALERT_n pull-up to VDD (JESD82-31A Table 21: ERROR_IN_n external pull-up)
ALERT_PULLUP = f"R{len(TERMINATIONS) + len(CLOCK_TERMINATIONS) + len(ZQ_RESISTORS) + 1}"
_add_r(ALERT_PULLUP, "1k", "DRAM_ALERT_n", "VDD", "rcd", "DRAM_ALERT_n pull-up")

# 5. capacitors on "spd_power", numbered after C1..C48
_cn = len(CAP_SEQ)
VTT_CAPS = []      # (ref, value, intended card end "L"/"R")
VPP_CAPS = []      # (ref, value)
QVREFCA_CAPS = []  # (ref, value)
VREFCA_CAPS = []   # (ref, value)
VDDSPD_CAPS = []   # (ref, value) -- 2x 100n at U15 pin 8 / U1 ball N12 + 1x 1u bulk


def _add_c(group, value, net, end=None):
    global _cn
    _cn += 1
    ref = f"C{_cn}"
    PARTS.append(Part(ref, "Device:C", value, _C0402, {"1": net, "2": "GND"},
                      "spd_power", note=f"{net} decoupling {value}"))
    group.append((ref, value, end) if end else (ref, value))


for _end in ("L", "R"):
    for _v in ("100n",) * 4 + ("1u",):
        _add_c(VTT_CAPS, _v, "VTT", _end)
for _v in ("1u",) * 4:
    _add_c(VPP_CAPS, _v, "VPP")
for _v in ("100n",) * 2:
    _add_c(QVREFCA_CAPS, _v, "QVREFCA")
_add_c(VREFCA_CAPS, "100n", "VREFCA")
# VDDSPD (the SPD/register 3.3 V rail): one 100 n at the EEPROM (U15 pin 8),
# one 100 n at the register ball N12, one 1 u bulk -- gen_pcb places them at
# those anchors before routing, the router ties the pads into the VDDSPD tree.
for _v in ("100n", "100n", "1u"):
    _add_c(VDDSPD_CAPS, _v, "VDDSPD")

BY_REF = {p.ref: p for p in PARTS}

if __name__ == "__main__":
    np_ = net_pins()
    print(len(PARTS), "parts,", len(np_), "nets")
    print("data capacity:", BOARD_CAPACITY, "Gb =", BOARD_CAPACITY // 8, "GB")
    print("raw chip capacity:", RAW_CAPACITY, "Gb =", RAW_CAPACITY // 8, "GB")
    print("CA_FLYBY", len(CA_FLYBY), "TERMINATIONS", len(TERMINATIONS))
