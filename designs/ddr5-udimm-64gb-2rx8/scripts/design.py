"""Electrical source of truth for the 64 GB dual-rank DDR5 UDIMM."""

from dataclasses import dataclass
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "common" / "tools"))

from ddrgen.pinouts import ddr5_udimm_288 as EDGE
from ddrgen.pinouts import ddr5_x8_fbga82 as X8
from power import PLACEMENT as POWER_PLACEMENT, add_parts

PROJECT = "ddr5_udimm_64gb_2rx8"
TITLE = "DDR5 UDIMM 64 GB 2Rx8"
REVISION = "0.1"
CARD_W, CARD_H = EDGE.CARD_LENGTH, EDGE.CARD_HEIGHT
FP_DRAM = "ddr5_modules:DDR5_FBGA-82_9x11.3mm_P0.8mm"
FP_EDGE = "ddr5_modules:DDR5_UDIMM_288_CardEdge"
FP_R = "Resistor_SMD:R_0402_1005Metric"
FP_C = "Capacitor_SMD:C_0402_1005Metric"
POWER_NETS = ("VIN_BULK", "GND", "VDD", "VDDQ", "VPP")
LANE_X = {"A": (9.0, 20.0, 31.0, 42.0), "B": (88.0, 99.0, 110.0, 121.0)}
# byte lane at the far end of each CA, CK and CS fly-by chain (card edge centre outward)
CHAIN_END = {"A": 0, "B": 3}
DRAM_Y = 11.6
CAP_Y = round(DRAM_Y - 7.4, 2)   # 4.2 mm (outer via @ 2.97 mm)
ZQ_Y = round(DRAM_Y + 6.8, 2)    # 18.4 mm (opens 9.5 mm DQ/DM tuning bay)


@dataclass
class Part:
    ref: str
    lib_id: str
    value: str
    footprint: str
    pins: dict
    sheet: str
    mpn: str = ""
    note: str = ""
    dnp: bool = False


def edge_net(name):
    if name in {"RFU", "NC/VIN_BULK"} or name.startswith(("CB", "DQS4")):
        return None
    if name == "VSS":
        return "GND"
    if name.endswith(("_t", "_c")):
        return name[:-2] + ("_P" if name.endswith("_t") else "_N")
    return name.upper()


def dram_net(name, channel, lane, rank):
    if name in {"DNU", "TDQS_c", "LBDQ", "LBDQS"}:
        return None
    if name in {"VDD", "VDDQ", "VPP"}:
        return name
    if name in {"VSS", "CAI", "TEN"}:
        return "GND"
    if name == "MIR":
        return "VDDQ" if rank else "GND"
    if name == "CA_ODT":
        return "VDDQ" if lane == CHAIN_END[channel] else "GND"
    if name == "ZQ":
        return f"ZQ_{channel}{lane}_R{rank}"
    if name == "DM_n":
        return f"DM{lane}_{channel}_N"
    if name.startswith("DQ"):
        if name.startswith("DQS"):
            return f"DQS{lane}_{channel}_{'P' if name.endswith('_t') else 'N'}"
        return f"DQ{lane * 8 + int(name[2:])}_{channel}"
    if name.startswith("CK_"):
        return f"CK{rank}_{channel}_{'P' if name.endswith('_t') else 'N'}"
    if name == "CS_n":
        return f"CS{rank}_{channel}_N"
    if name in {"RESET_n", "ALERT_n"}:
        return name.upper()
    if re.fullmatch(r"CA\d+", name):
        logical_ca = int(name[2:]) ^ rank
        return "VDDQ" if logical_ca == 13 else f"CA{logical_ca}_{channel}"
    raise ValueError(f"unmapped DRAM signal {name}")


def build_parts():
    parts = []
    place = {"J1": (0, CARD_H, 0, False)}

    def add(ref, lib_id, value, footprint, pins, sheet, mpn="", note=""):
        parts.append(Part(ref, lib_id, value, footprint, pins, sheet, mpn, note))

    add("J1", "ddr5_modules:DDR5_UDIMM_288", "DDR5 UDIMM", FP_EDGE,
        {str(pin): edge_net(name) for pin, name in EDGE.PINS.items()}, "connector")
    for ch_idx, channel in enumerate(("A", "B")):
        for rank in range(2):
            sheet = f"dram_{channel.lower()}{rank}"
            for lane, x in enumerate(LANE_X[channel]):
                idx = rank * 8 + ch_idx * 4 + lane + 1
                ref = f"U{idx}"
                pins = {ball: dram_net(name, channel, lane, rank)
                        for ball, (name, _) in X8.BALLS.items()}
                add(ref, "ddr5_modules:DDR5_SDRAM_x8_FBGA82", X8.MPN, FP_DRAM,
                    pins, sheet, X8.MPN, f"Channel {channel}, byte {lane}, rank {rank}")
                place[ref] = (x, DRAM_Y, 180, bool(rank))
                r_ref = f"R{idx}"
                add(r_ref, "Device:R", "240 1%", FP_R,
                    {"1": f"ZQ_{channel}{lane}_R{rank}", "2": "GND"}, sheet)
                place[r_ref] = (x - 3.8, ZQ_Y, 0, bool(rank))
                for i, (rail, value) in enumerate((
                        ("VDD", "10u 6.3V"), ("VDD", "22u 6.3V"), ("VDDQ", "10u 6.3V"),
                        ("VDDQ", "22u 6.3V"), ("VPP", "10u 6.3V"))):
                    c_ref = f"C{(idx - 1) * 5 + i + 1}"
                    add(c_ref, "Device:C", value, FP_C, {"1": rail, "2": "GND"}, sheet)
                    place[c_ref] = (x - 3.5 + 1.75 * i, CAP_Y, 90, bool(rank))
    add_parts(add)
    place.update(POWER_PLACEMENT)
    return parts, place


PARTS, PLACEMENT = build_parts()
BY_REF = {p.ref: p for p in PARTS}
