"""DDR4 RDIMM SPD builder for 3DS x4 configuration with RCD02.

Builds the 512-byte EE1004 image for registered DIMMs with 3DS x4 memory
(JEDEC DDR4 SPD, Annex L: base block bytes 0-125, RDIMM module section bytes
128-191).
"""

import datetime
import math

from .ddr4 import Ddr4Timings

MTB = 125  # ps
DENSITY_CODE = {0.25: 0, 0.5: 1, 1: 2, 2: 3, 4: 4, 8: 5, 16: 6, 32: 7, 12: 8, 24: 9}
ROW_BITS = {12: 0, 13: 1, 14: 2, 15: 3, 16: 4, 17: 5, 18: 6}
COL_BITS = {9: 0, 10: 1, 11: 2, 12: 3}
WIDTH_CODE = {4: 0, 8: 1, 16: 2, 32: 3}
MODULE_WIDTH_CODE = {8: 0, 16: 1, 32: 2, 64: 3}
# A 72-bit module (64 data bits + 8 parity bits) has no width code of its own in the
# SPD: the data width code stays 64 (3) and the ECC bit at byte 13 bit 3 marks the
# eight parity lanes that sit next to the data bus.
MODULE_WIDTH_72 = MODULE_WIDTH_CODE[64]
ECC_BIT = 0x08
# Micron module and DRAM manufacturer ID codes used by the 3DS x4 reference design.
MODULE_MFR_ID = (0x00, 0x00)
DRAM_MFR_ID = (0x80, 0x2C)


def crc16(data: bytes) -> int:
    """CRC-16 used by DDR4 SPD (polynomial 0x1021, initial value 0)."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def mtb_ftb(ps: float):
    """Split a time in ps into (MTB count, signed FTB correction byte)."""
    m = int(math.ceil(ps / MTB))
    f = int(round(ps - m * MTB))
    assert -128 <= f <= 0
    return m, f & 0xFF


# Byte 4: bits 3:0 SDRAM density per die, bits 5:4 bank address bits (0 = 4 banks),
# bits 7:6 bank group bits (2 = 4 bank groups).
BANKS_CODE = 0
BANK_GROUPS_CODE = 2
# Byte 6: bit 7 non-monolithic, bits 6:4 die count - 1, bits 1:0 signal loading
# (2 = 3DS single load stack).
SIG_LOAD_3DS = 2
# Module section (RDIMM) fixed codes for this module
HEIGHT_31_32_MM = 0x11      # byte 128: nominal height 31 < h <= 32 mm
THICKNESS_1_2_MM = 0x11     # byte 129: max thickness 1-2 mm front and back
RAW_CARD_NONE = 0x1F        # byte 130: no JEDEC reference raw card
REGISTER_RCD02 = 0x19       # byte 131: DDR4RCD02, 2 rows of DRAMs, 1 register
REGISTER_MFR = (0x80, 0xB3)  # bytes 133/134: JEP106, Renesas/IDT, bank 1


# Speed grade -3S2 of the MT40A8G4 (32 Gb 4H 3DS x4): DDR4-3200 at CL 26, from the Micron
# MTA144ASQ16G72PSZ module data sheet, Table 1. Refresh, activate and write recovery
# times are the JESD79-4 values of the 8 Gb die (same logic rank, x4 page size).
MT40A8G4_3S2 = Ddr4Timings(
    tck_min_ps=625, tck_max_ps=1600, cas_latencies=(14, 16, 18, 20, 22, 24, 26, 28),
    taa_ps=16250, trcd_ps=13750, trp_ps=13750, tras_ps=32000, trc_ps=45750,
    trfc1_ps=350000, trfc2_ps=260000, trfc4_ps=160000, tfaw_ps=10000,
    trrd_s_ps=2500, trrd_l_ps=4900, tccd_l_ps=5000)


def put_timings(s, t):
    """Timing fields of the base block (bytes 17-45 and the fine corrections)."""
    def put(idx, ftb_idx, ps):
        m, f = mtb_ftb(ps)
        assert m <= 0xFF
        s[idx], s[ftb_idx] = m, f

    put(18, 125, t.tck_min_ps)
    put(19, 124, t.tck_max_ps)
    cl = sum(1 << (c - 7) for c in t.cas_latencies)
    s[20:24] = cl.to_bytes(4, "little")
    put(24, 123, t.taa_ps)
    put(25, 122, t.trcd_ps)
    put(26, 121, t.trp_ps)
    tras = math.ceil(t.tras_ps / MTB)
    trc, s[120] = mtb_ftb(t.trc_ps)
    s[27] = ((trc >> 8) << 4) | (tras >> 8)
    s[28], s[29] = tras & 0xFF, trc & 0xFF
    for idx, ps in ((30, t.trfc1_ps), (32, t.trfc2_ps), (34, t.trfc4_ps)):
        s[idx:idx + 2] = math.ceil(ps / MTB).to_bytes(2, "little")
    s[36:38] = math.ceil(t.tfaw_ps / MTB).to_bytes(2, "big")
    put(38, 119, t.trrd_s_ps)
    put(39, 118, t.trrd_l_ps)
    put(40, 117, t.tccd_l_ps)
    s[41:43] = math.ceil(t.twr_ps / MTB).to_bytes(2, "big")
    ws, wl = math.ceil(t.twtr_s_ps / MTB), math.ceil(t.twtr_l_ps / MTB)
    s[43] = ((wl >> 8) << 4) | (ws >> 8)
    s[44], s[45] = ws & 0xFF, wl & 0xFF


def encode_rcd02_spd(die_gbit: int, width: int, package_ranks: int,
                     dies_per_package: int, row_bits: int, col_bits: int,
                     bus_width: int, ecc: bool = False,
                     module_date: datetime.date | None = None,
                     module_serial: int = 1,
                     module_part: str = "MTA72ASS16G72PSZ-3S2B1",
                     module_rev: int = 0,
                     rank1_mirrored: bool = False,
                     timings: Ddr4Timings | None = None) -> bytes:
    """Encode SPD bytes for a DDR4 RDIMM with a DDR4RCD02 register and x4 3DS
    packages. die_gbit is the density of one die (8 for a 32 Gb 4H stack)."""
    s = bytearray(512)

    # Base configuration (bytes 0-125)
    s[0] = 0x23  # 384 bytes used, 512 total
    s[1] = 0x11  # SPD revision 1.1
    s[2] = 0x0C  # DDR4 SDRAM
    s[3] = 0x01  # RDIMM (registered DIMM)
    s[4] = (BANK_GROUPS_CODE << 6) | (BANKS_CODE << 4) | DENSITY_CODE[die_gbit]
    s[5] = (ROW_BITS[row_bits] << 3) | COL_BITS[col_bits]
    # Byte 6: non-monolithic package, die count, 3DS single load stack
    assert 2 <= dies_per_package <= 8
    s[6] = 0x80 | ((dies_per_package - 1) << 4) | SIG_LOAD_3DS

    # Width and ranks encoding: package ranks in bits 5:3, device width in 2:0
    s[12] = ((package_ranks - 1) << 3) | WIDTH_CODE[width]
    # The module data bus width is reported as data bits only: a 72-bit module is
    # 64 data bits plus 8 parity bits, so the width code is 3 (64) and the ECC bit
    # is set. Byte 13 bit 3 (0x08) carries the parity lanes.
    assert bus_width in MODULE_WIDTH_CODE or bus_width == 72, "module bus width is not a DDR4 DIMM width"
    data_bits = bus_width - 8 if bus_width == 72 and ecc else bus_width
    assert data_bits in MODULE_WIDTH_CODE, "module data bus width has no SPD code"
    s[13] = (ECC_BIT if ecc else 0x00) | MODULE_WIDTH_CODE[data_bits]

    s[7] = 0x08   # unlimited MAC
    s[11] = 0x03  # 1.2 V operable and endurant
    if timings is not None:
        put_timings(s, timings)

    # RDIMM module section (bytes 128-191)
    s[128] = HEIGHT_31_32_MM
    s[129] = THICKNESS_1_2_MM
    s[130] = RAW_CARD_NONE
    s[131] = REGISTER_RCD02
    s[132] = 0x00
    s[133], s[134] = REGISTER_MFR
    s[135] = 0x00   # register revision, not assigned by this design
    # byte 136 bit 0: address mapping from register to DRAM, rank 1 mirrored
    s[136] = 0x01 if rank1_mirrored else 0x00

    # Manufacturing information (bytes 320-383, not CRC protected)
    d = module_date or datetime.date.today()
    s[320], s[321] = MODULE_MFR_ID
    s[322] = 0x00
    yy = d.year % 100
    ww = int(d.strftime("%V"))
    s[323] = ((yy // 10) << 4) | (yy % 10)
    s[324] = ((ww // 10) << 4) | (ww % 10)
    s[325:329] = module_serial.to_bytes(4, "big")
    pn = module_part.encode("ascii")[:20].ljust(20, b" ")
    s[329:349] = pn
    s[349] = module_rev
    s[350], s[351] = DRAM_MFR_ID
    s[352] = 0x00

    # CRC protection
    c = crc16(bytes(s[0:126]))
    s[126], s[127] = c & 0xFF, c >> 8

    c2 = crc16(bytes(s[128:254]))
    s[254], s[255] = c2 & 0xFF, c2 >> 8

    return bytes(s)


# Every byte of the module image that carries a fixed code for this design
EXPECTED_RCD02 = {
    2: 0x0C, 3: 0x01, 4: 0x85, 5: 0x29, 6: 0xB2, 12: 0x08, 13: 0x0B,
    128: HEIGHT_31_32_MM, 129: THICKNESS_1_2_MM, 130: RAW_CARD_NONE,
    131: REGISTER_RCD02, 132: 0x00, 133: REGISTER_MFR[0], 134: REGISTER_MFR[1],
}
# byte 136 bit 0: address mapping from register to DRAM, rank 1 mirrored
# (0x00 standard, 0x01 mirrored); the other bits are reserved zero
BYTE136_OK = (0x00, 0x01)


def check_rcd02(img: bytes):
    """Validate the RDIMM SPD image: sizes, CRCs and every coded byte."""
    errs = []
    if len(img) != 512:
        errs.append("image is not 512 bytes")
        return errs
    if crc16(img[0:126]) != img[126] | (img[127] << 8):
        errs.append("base CRC mismatch (bytes 126/127)")
    if crc16(img[128:254]) != img[254] | (img[255] << 8):
        errs.append("module CRC mismatch (bytes 254/255)")
    names = {2: "DDR4 SDRAM", 3: "RDIMM", 4: "8Gb die, 4 bank groups x 4 banks",
             5: "17 row / 10 column bits", 6: "non monolithic, 4 dies, 3DS single load",
             12: "2 package ranks, x4", 13: "64-bit bus + 8-bit ECC",
             128: "height 31 < h <= 32 mm", 129: "thickness 1-2 mm front and back",
             130: "no JEDEC raw card", 131: "DDR4RCD02, 2 rows, 1 register",
             132: "reserved 0", 133: "register JEP106 low", 134: "register JEP106 bank 1"}
    for b, v in EXPECTED_RCD02.items():
        if img[b] != v:
            errs.append(f"byte {b} is 0x{img[b]:02X}, expected 0x{v:02X} ({names[b]})")
    if not (img[18] and any(img[20:24]) and img[24] and img[25] and img[26] and img[30] | img[31]):
        errs.append("timing fields missing (bytes 18-45)")
    if img[136] not in BYTE136_OK:
        errs.append(f"byte 136 is 0x{img[136]:02X}, expected 0x00 or 0x01 (address mapping)")
    return errs


def describe_rcd02(img: bytes) -> str:
    """Decode the image back into words: module type, ranks, width, die density,
    3DS stack height, logical ranks, address bits, bus width, capacity."""
    mtype = {1: "RDIMM", 2: "UDIMM", 4: "LRDIMM"}.get(img[3] & 0x0F, f"type 0x{img[3]:02X}")
    dens = {v: k for k, v in DENSITY_CODE.items()}[img[4] & 0x0F]
    bgroups = 1 << ((img[4] >> 6) & 3)
    banks = 4 << ((img[4] >> 4) & 3)
    rows = {v: k for k, v in ROW_BITS.items()}[(img[5] >> 3) & 7]
    cols = {v: k for k, v in COL_BITS.items()}[img[5] & 7]
    width = {v: k for k, v in WIDTH_CODE.items()}[img[12] & 7]
    pranks = ((img[12] >> 3) & 7) + 1
    mono = not (img[6] & 0x80)
    dies = 1 if mono else ((img[6] >> 4) & 7) + 1
    load = {0: "unspecified", 1: "multi load stack", 2: "3DS single load stack"}.get(img[6] & 3, "reserved")
    lranks = pranks * dies
    bus = {0: 8, 1: 16, 2: 32, 3: 64}[img[13] & 7]
    parity = 8 if img[13] & ECC_BIT else 0
    pkgs_per_rank = bus // width
    cap_gb = pkgs_per_rank * pranks * dens * dies / 8
    hgt = img[128] & 0x1F
    reg = "DDR4RCD02" if img[131] & 0x0F == 0x09 else f"register type 0x{img[131] & 0x0F:X}"
    rows_dram = {0: 1, 1: 2, 2: 4}.get((img[131] >> 4) & 3, "?")
    n_reg = {0: 1, 1: 2}.get((img[131] >> 6) & 3, "?")
    tck = img[18] * MTB + ((img[125] ^ 0x80) - 0x80)
    taa = (img[24] * MTB + ((img[123] ^ 0x80) - 0x80)) / 1000
    part = img[329:349].decode("ascii", "replace").strip()
    mir = "rank 1 mirrored" if img[136] & 1 else "standard address mapping"
    return (f"{mtype}, {pranks} package ranks x{width}, {dens} Gb dies, "
            f"{dies}H 3DS ({dens * dies} Gb per package, {load}), {lranks} logical ranks, "
            f"{bgroups} bank groups x {banks} banks, "
            f"{rows} row / {cols} column bits, {bus + parity}-bit module "
            f"({bus} data + {parity} ECC), {cap_gb:g} GB data capacity, "
            f"height {14 + hgt} < h <= {15 + hgt} mm, {n_reg} x {reg} with "
            f"{rows_dram} rows of DRAMs, {mir}, "
            f"tCKmin {tck} ps, tAA {taa:g} ns, part '{part}'")
