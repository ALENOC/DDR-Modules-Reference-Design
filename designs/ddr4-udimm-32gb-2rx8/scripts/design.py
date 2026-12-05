"""Single source of truth for the DDR4 UDIMM 32 GB 2Rx8 design.

Both the schematic and the board are generated from this module, so they cannot
drift apart. Coordinates are in mm, card frame: x from the left card edge (front
view, pin 1 side), y from the top card edge downwards. The lowest point of the
contact edge is at y = CARD_HEIGHT.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "common", "tools"))

from ddrgen.pinouts import ddr4_udimm_288 as EDGE  # noqa: E402
from ddrgen.pinouts import ddr4_x8_fbga78 as X8  # noqa: E402

PROJECT = "ddr4_udimm_32gb_2rx8"
TITLE = "DDR4 UDIMM 32 GB 2Rx8 (16x 16 Gb x8)"
REVISION = "0.1"

# ------------------------------------------------------------------ parts
DRAM_MPN = "MT40A2G8SA-062E:F"
DRAM_ALT = "Samsung K4AAG085WB-MCWE / SK hynix H5ANAG8NCJR-XNC (78-ball 16 Gb x8)"
SPD_MPN = "34AA04-I/ST"

FP_DRAM = "ddr_modules:FBGA-78_7.5x11mm_P0.8mm_DIMM"
FP_EDGE = "ddr_modules:DDR4_UDIMM_288_CardEdge"
FP_SPD = "Package_SO:TSSOP-8_4.4x3mm_P0.65mm"
FP_R0402 = "Resistor_SMD:R_0402_1005Metric"
FP_C0402 = "Capacitor_SMD:C_0402_1005Metric"
FP_C0603 = "Capacitor_SMD:C_0603_1608Metric"

# reference designator -> byte lane (U5 is the SPD EEPROM)
# rank 0 on the front, rank 1 on the back, each rank 1 package right behind the
# rank 0 package of the same lane and mirrored with it (DDR4 address mirroring)
RANK0 = {"U1": 0, "U2": 1, "U3": 2, "U4": 3, "U6": 4, "U7": 5, "U8": 6, "U9": 7}
RANK1 = {"U10": 0, "U11": 1, "U12": 2, "U13": 3, "U14": 4, "U15": 5, "U16": 6, "U17": 7}
DRAMS = {**RANK0, **RANK1}
RANK = {**{r: 0 for r in RANK0}, **{r: 1 for r in RANK1}}
BACK = set(RANK1)
PARTNER = {**{r1: r0 for r0, r1 in zip(RANK0, RANK1)}, **{r0: r1 for r0, r1 in zip(RANK0, RANK1)}}
FLYBY_ORDER = ["U1", "U2", "U3", "U4", "U6", "U7", "U8", "U9"]   # positions, front refs

# ------------------------------------------------------------------ geometry
CARD_W = EDGE.CARD_LENGTH
CARD_H = EDGE.CARD_HEIGHT
CONTACT_TOP_Y = CARD_H - 2.60
DRAM_Y = 14.0
DRAM_ROT = 180  # ball row A (data) faces the contacts


def _byte_pins(b):
    names = [f"DQ{8 * b + i}" for i in range(8)] + [f"DQS{b}_t", f"DQS{b}_c", f"DM{b}_n/DBI{b}_n"]
    return [p for p, n in EDGE.PINS.items() if n in names]


def dram_center(ref):
    """Package centre; a rank 1 package sits behind its rank 0 partner."""
    b = DRAMS[ref]
    xs = [EDGE.contact_x(p) for p in _byte_pins(b)]
    return (round((min(xs) + max(xs)) / 2, 1), DRAM_Y)


def ball_xy(ref, ball):
    """Board position of a DRAM ball. Front: footprint rotated by DRAM_ROT.
    Back: the same placement seen through the board, so x is mirrored."""
    cx, cy = dram_center(ref)
    dx, dy = X8.ball_offset(ball)
    if DRAM_ROT == 180:
        dx, dy = -dx, -dy
    if ref in BACK:
        dx = -dx
    return (round(cx + dx, 4), round(cy + dy, 4))


# ------------------------------------------------------------------ nets
POWER_NETS = ["GND", "VDD", "VPP", "VTT", "VREFCA", "VDDSPD"]


def edge_net(pin_name):
    """Net for a module contact name, or None when not connected on this module."""
    n = pin_name
    simple = {"VSS": "GND", "VDD": "VDD", "VPP": "VPP", "VTT": "VTT", "VREFCA": "VREFCA",
              "VDDSPD": "VDDSPD", "RESET_n": "RESET_N", "CKE0": "CKE0", "ACT_n": "ACT_N",
              "CKE1": "CKE1", "CS1_n": "CS1_N", "ODT1": "ODT1", "CK1_t": "CK1_P", "CK1_c": "CK1_N",
              "BG0": "BG0", "BG1": "BG1", "BA0": "BA0", "BA1": "BA1", "CK0_t": "CK0_P",
              "CK0_c": "CK0_N", "CS0_n": "CS0_N", "ODT0": "ODT0", "PARITY": "PAR",
              "ALERT_n": "ALERT_N", "A10/AP": "A10", "A12/BC_n": "A12",
              "WE_n/A14": "A14_WE_N", "CAS_n/A15": "A15_CAS_N", "RAS_n/A16": "A16_RAS_N",
              "SA0": "SA0", "SA1": "SA1", "SA2": "SA2", "SCL": "SCL", "SDA": "SDA"}
    if n in simple:
        return simple[n]
    if n.startswith("DQS"):
        return None if n.startswith("DQS8") else n.replace("_t", "_P").replace("_c", "_N")
    if n.startswith("DQ"):
        return n
    if n.startswith("DM") and not n.startswith("DM8"):
        return n.split("_")[0] + "_N"
    if n.startswith("A") and n[1:].isdigit():
        return n
    return None  # NC, ECC byte, EVENT_n


# CA nets terminated to VTT at the end of the fly-by chain
CA_TERMINATED = ([f"A{i}" for i in range(14)] +
                 ["A14_WE_N", "A15_CAS_N", "A16_RAS_N", "BA0", "BA1", "BG0", "BG1",
                  "ACT_N", "CS0_N", "CKE0", "ODT0", "CS1_N", "CKE1", "ODT1", "PAR"])
CA_FLYBY = CA_TERMINATED + ["CK0_P", "CK0_N", "CK1_P", "CK1_N", "RESET_N", "ALERT_N"]
RANK_NETS = {0: {"CS0_N", "CKE0", "ODT0", "CK0_P", "CK0_N"}, 1: {"CS1_N", "CKE1", "ODT1", "CK1_P", "CK1_N"}}

# JESD21-C DDR4 address mirroring on odd ranks: the swapped pins sit at mirror
# image ball positions, so a front ball and the back ball of the same net share a via
MIRROR = {"A3": "A4", "A4": "A3", "A5": "A6", "A6": "A5", "A7": "A8", "A8": "A7",
          "A11": "A13", "A13": "A11", "BA0": "BA1", "BA1": "BA0", "BG0": "BG1", "BG1": "BG0"}

_DRAM_CA = {"CK_t": "CK0_P", "CK_c": "CK0_N", "CKE": "CKE0", "CS_n": "CS0_N", "ODT": "ODT0",
            "ACT_n": "ACT_N", "BG0": "BG0", "BG1": "BG1", "BA0": "BA0", "BA1": "BA1",
            "A10/AP": "A10", "A12/BC_n": "A12", "WE_n/A14": "A14_WE_N",
            "CAS_n/A15": "A15_CAS_N", "RAS_n/A16": "A16_RAS_N", "PAR": "PAR",
            "ALERT_n": "ALERT_N", "RESET_n": "RESET_N", "VREFCA": "VREFCA",
            "TEN": "GND", "VDD": "VDD", "VDDQ": "VDD", "VSS": "GND", "VSSQ": "GND",
            "VPP": "VPP"}
_DRAM_NC = {"A17", "C0/CKE1", "C1/CS1_n", "C2/ODT1", "TDQS_c"}
_RANK1_CA = {"CK_t": "CK1_P", "CK_c": "CK1_N", "CKE": "CKE1", "CS_n": "CS1_N", "ODT": "ODT1"}


def dq_swizzle(ref):
    """Match ball and contact order within each DDR4 SPD nibble. Both ranks use
    the same DRAM bit to contact mapping (SPD bytes 60-77 describe one map)."""
    if ref in BACK:
        return dq_swizzle(PARTNER[ref])
    b = DRAMS[ref]
    contacts = {net: pin for pin, net in EDGE.PINS.items()}
    balls = {name: ball for ball, (name, _) in X8.BALLS.items()}
    mapping = {}
    for nibble in (0, 4):
        names = [f"DQ{i}" for i in range(nibble, nibble + 4)]
        nets = [f"DQ{8 * b + i}" for i in range(nibble, nibble + 4)]
        names.sort(key=lambda name: ball_xy(ref, balls[name]))
        nets.sort(key=lambda net: EDGE.contact_x(contacts[net]))
        mapping.update(zip(names, nets, strict=True))
    return mapping


def dram_pin_net(ref, ball):
    name, _ = X8.BALLS[ball]
    b = DRAMS[ref]
    if name in _DRAM_NC:
        return None
    if RANK[ref] == 1:
        if name in _RANK1_CA:
            return _RANK1_CA[name]
        name = MIRROR.get(name, name)
    if name in _DRAM_CA:
        return _DRAM_CA[name]
    if name[0] == "A" and name[1:].isdigit():
        return name
    if name.startswith("DQ") and name[2:].isdigit():
        return dq_swizzle(ref)[name]
    if name == "DQS_t":
        return f"DQS{b}_P"
    if name == "DQS_c":
        return f"DQS{b}_N"
    if name == "DM_n/DBI_n/TDQS_t":
        return f"DM{b}_N"
    if name == "ZQ":
        return f"ZQ_{ref}"
    raise KeyError(name)


def dram_sheet(ref):
    lane = DRAMS[ref]
    return f"dram_r{RANK[ref]}_{'0_3' if lane < 4 else '4_7'}"


# ------------------------------------------------------------------ components
class Part:
    def __init__(self, ref, lib_id, value, footprint, pins, sheet, mpn="", note="", dnp=False):
        self.ref, self.lib_id, self.value, self.footprint = ref, lib_id, value, footprint
        self.pins = pins          # pin number -> net name or None
        self.sheet, self.mpn, self.note, self.dnp = sheet, mpn, note, dnp


def build_parts():
    parts = []
    # edge connector
    parts.append(Part("J1", "ddr_modules:DDR4_UDIMM_288", "DDR4_UDIMM_288", FP_EDGE,
                      {str(p): edge_net(n) for p, n in EDGE.PINS.items()}, "connector"))
    # DRAMs
    for ref, b in DRAMS.items():
        pins = {ball: dram_pin_net(ref, ball) for ball in X8.BALLS}
        parts.append(Part(ref, "ddr_modules:DDR4_SDRAM_x8_FBGA78", DRAM_MPN, FP_DRAM, pins,
                          dram_sheet(ref), mpn=DRAM_MPN, note=f"rank {RANK[ref]} byte lane {b}"))
    # SPD EEPROM, A0..A2 from SA0..SA2
    parts.append(Part("U5", "ddr_modules:34AA04-ST", SPD_MPN, FP_SPD,
                      {"1": "SA0", "2": "SA1", "3": "SA2", "4": "GND", "5": "SDA", "6": "SCL",
                       "7": None, "8": "VDDSPD"}, "spd_power", mpn=SPD_MPN))

    rn = [0]
    cn = [0]

    def R(value, a, b, sheet, fp=FP_R0402, mpn="", note=""):
        rn[0] += 1
        parts.append(Part(f"R{rn[0]}", "Device:R", value, fp, {"1": a, "2": b}, sheet,
                          mpn=mpn, note=note))
        return parts[-1]

    def C(value, a, b, sheet, fp=FP_C0402, note=""):
        cn[0] += 1
        parts.append(Part(f"C{cn[0]}", "Device:C", value, fp, {"1": a, "2": b}, sheet, note=note))
        return parts[-1]

    # ZQ calibration resistors, one per DRAM
    for ref, b in DRAMS.items():
        R("240 1%", f"ZQ_{ref}", "GND", dram_sheet(ref), note=f"ZQ {ref}")
    # VTT termination at the end of the fly-by chain
    for net in CA_TERMINATED:
        R("39 1%", net, "VTT", "termination", note=f"VTT term {net}")
    # differential clock termination: 2x 36R to a common node, AC coupled to VDD
    for k in (0, 1):
        R("36 1%", f"CK{k}_P", f"CK{k}_TERM", "termination", note=f"CK{k} term")
        R("36 1%", f"CK{k}_N", f"CK{k}_TERM", "termination", note=f"CK{k} term")
        C("100n", f"CK{k}_TERM", "VDD", "termination", note=f"CK{k} term")
    # VTT decoupling near the resistors
    for _ in range(8):
        C("100n", "VTT", "GND", "termination", note="VTT decoupling")
    for _ in range(2):
        C("1u", "VTT", "GND", "termination", note="VTT decoupling")
    # decoupling in the gaps next to each package pair: VDD and VPP per position
    # (front and back packages share the supply vias), VREFCA per device
    for ref in RANK0:
        sh = dram_sheet(ref)
        C("100n", "VDD", "GND", sh, note=f"VDD {ref}")
        C("100n", "VDD", "GND", sh, note=f"VDD {ref}")
        C("1u", "VDD", "GND", sh, note=f"VDD {ref}")
        C("1u", "VPP", "GND", sh, note=f"VPP {ref}")
    for ref in DRAMS:
        C("100n", "VREFCA", "GND", dram_sheet(ref), note=f"VREFCA {ref}")
    # bulk and SPD
    for _ in range(6):
        C("10u", "VDD", "GND", "spd_power", fp=FP_C0603, note="VDD bulk")
    C("10u", "VPP", "GND", "spd_power", fp=FP_C0603, note="VPP bulk")
    C("100n", "VDDSPD", "GND", "spd_power", note="SPD")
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


if __name__ == "__main__":
    np_ = net_pins()
    print(len(PARTS), "parts,", len(np_), "nets")
    single = [n for n, v in np_.items() if len(v) < 2]
    print("single-pin nets:", single)
    for ref in ("U1", "U10", "U6"):
        print(ref, dram_center(ref), dq_swizzle(ref))
    print("CA nets", len(CA_FLYBY))
