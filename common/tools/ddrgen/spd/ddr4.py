"""DDR4 SPD image builder (JEDEC SPD Annex L, revision 1.1 layout).

Builds the 512-byte EE1004 image for unbuffered DIMMs: base configuration
(bytes 0-127, CRC in 126-127), UDIMM module block (128-255, CRC in 254-255) and
manufacturing information (320-383). Bytes 384-511 stay 0x00.

Timing values are stored in the medium time base (125 ps) plus a signed fine
correction (1 ps), as required by the standard.
"""

import datetime
import math
from dataclasses import dataclass, field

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


@dataclass
class Ddr4Timings:
    tck_min_ps: float = 750          # DDR4-2666
    tck_max_ps: float = 1600
    cas_latencies: tuple = tuple(range(10, 21))
    taa_ps: float = 13750
    trcd_ps: float = 13750
    trp_ps: float = 13750
    tras_ps: float = 32000
    trc_ps: float = 45750
    trfc1_ps: float = 550000         # 16 Gb die
    trfc2_ps: float = 350000
    trfc4_ps: float = 260000
    tfaw_ps: float = 21000           # 1 KB page (x8)
    trrd_s_ps: float = 3000
    trrd_l_ps: float = 4900
    tccd_l_ps: float = 5000
    twr_ps: float = 15000
    twtr_s_ps: float = 2500
    twtr_l_ps: float = 7500


@dataclass
class Ddr4Udimm:
    die_density_gbit: int = 16
    bank_groups: int = 4
    banks_per_group: int = 4
    row_bits: int = 17
    col_bits: int = 10
    device_width: int = 8
    package_ranks: int = 1
    bus_width: int = 64
    ecc: bool = False
    timings: Ddr4Timings = field(default_factory=Ddr4Timings)
    module_height_mm: float = 31.25
    front_thickness_mm: float = 1.5
    back_thickness_mm: float = 1.5
    raw_card: int = 0                # 0 = A
    raw_card_rev: int = 0
    module_mfr_id: tuple = (0x00, 0x00)
    dram_mfr_id: tuple = (0x80, 0x2C)  # Micron
    part_number: str = "DMRD-U16G1R8"
    module_rev: int = 0x00
    serial: int = 0
    date: datetime.date = None
    bit_map: bytes = bytes(18)       # bytes 60-77, 0x00 = not described
    rank1_mirrored: bool = False     # byte 131 bit 0: odd ranks use DDR4 address mirroring

    def capacity_bytes(self):
        # Capacity counts data bits only: parity lanes carry no user data.
        data_bits = self.bus_width - 8 if self.bus_width == 72 and self.ecc else self.bus_width
        dies = data_bits // self.device_width * self.package_ranks
        return dies * self.die_density_gbit * (1 << 30) // 8


def build(m: Ddr4Udimm) -> bytes:
    s = bytearray(512)
    t = m.timings
    s[0] = 0x23            # 384 bytes used, 512 total
    s[1] = 0x11            # SPD revision 1.1
    s[2] = 0x0C            # DDR4 SDRAM
    s[3] = 0x02            # UDIMM
    bg = {1: 0, 2: 1, 4: 2}[m.bank_groups]
    ba = {4: 0, 8: 1}[m.banks_per_group]
    s[4] = (bg << 6) | (ba << 4) | DENSITY_CODE[m.die_density_gbit]
    s[5] = (ROW_BITS[m.row_bits] << 3) | COL_BITS[m.col_bits]
    s[6] = 0x00            # monolithic, single die
    s[7] = 0x08            # unlimited MAC
    s[8] = 0x00
    s[9] = 0x00            # no post package repair claimed
    s[10] = 0x00
    s[11] = 0x03           # 1.2 V operable and endurant
    s[12] = ((m.package_ranks - 1) << 3) | WIDTH_CODE[m.device_width]
    # The module data bus width is reported as data bits only: a 72-bit module is
    # 64 data bits plus 8 parity bits, so the width code is 3 (64) and the ECC bit
    # is set. Byte 13 bit 3 (0x08) carries the parity lanes.
    assert m.bus_width in MODULE_WIDTH_CODE or m.bus_width == 72, "module bus width is not a DDR4 DIMM width"
    data_bits = m.bus_width - 8 if m.bus_width == 72 and m.ecc else m.bus_width
    assert data_bits in MODULE_WIDTH_CODE, "module data bus width has no SPD code"
    s[13] = (ECC_BIT if m.ecc else 0x00) | MODULE_WIDTH_CODE[data_bits]
    s[14] = 0x00           # no thermal sensor
    s[15] = 0x00
    s[16] = 0x00
    s[17] = 0x00           # MTB 125 ps, FTB 1 ps

    def put(idx, ftb_idx, ps):
        mm, ff = mtb_ftb(ps)
        assert mm <= 0xFF
        s[idx] = mm
        s[ftb_idx] = ff

    put(18, 125, t.tck_min_ps)
    put(19, 124, t.tck_max_ps)
    cl = 0
    for c in t.cas_latencies:
        assert 7 <= c <= 36
        cl |= 1 << (c - 7)
    for i in range(4):
        s[20 + i] = (cl >> (8 * i)) & 0xFF
    put(24, 123, t.taa_ps)
    put(25, 122, t.trcd_ps)
    put(26, 121, t.trp_ps)
    tras = int(math.ceil(t.tras_ps / MTB))
    trc, trc_f = mtb_ftb(t.trc_ps)
    s[27] = ((trc >> 8) << 4) | (tras >> 8)
    s[28] = tras & 0xFF
    s[29] = trc & 0xFF
    s[120] = trc_f
    for idx, ps in ((30, t.trfc1_ps), (32, t.trfc2_ps), (34, t.trfc4_ps)):
        v = int(math.ceil(ps / MTB))
        s[idx], s[idx + 1] = v & 0xFF, v >> 8
    faw = int(math.ceil(t.tfaw_ps / MTB))
    s[36], s[37] = faw >> 8, faw & 0xFF
    put(38, 119, t.trrd_s_ps)
    put(39, 118, t.trrd_l_ps)
    put(40, 117, t.tccd_l_ps)
    wr = int(math.ceil(t.twr_ps / MTB))
    s[41], s[42] = wr >> 8, wr & 0xFF
    ws = int(math.ceil(t.twtr_s_ps / MTB))
    wl = int(math.ceil(t.twtr_l_ps / MTB))
    s[43] = ((wl >> 8) << 4) | (ws >> 8)
    s[44], s[45] = ws & 0xFF, wl & 0xFF
    s[60:78] = m.bit_map
    c = crc16(bytes(s[0:126]))
    s[126], s[127] = c & 0xFF, c >> 8

    # UDIMM module specific block
    h = int(math.ceil(m.module_height_mm)) - 15
    s[128] = max(0, min(31, h))
    s[129] = ((int(math.ceil(m.back_thickness_mm)) - 1) << 4) | (int(math.ceil(m.front_thickness_mm)) - 1)
    s[130] = (m.raw_card_rev << 5) | m.raw_card
    s[131] = 0x01 if m.rank1_mirrored else 0x00   # rank 1 address mapping
    c = crc16(bytes(s[128:254]))
    s[254], s[255] = c & 0xFF, c >> 8

    # manufacturing information (not CRC protected)
    d = m.date or datetime.date.today()
    s[320], s[321] = m.module_mfr_id
    s[322] = 0x00
    yy = d.year % 100
    ww = int(d.strftime("%V"))
    s[323] = ((yy // 10) << 4) | (yy % 10)
    s[324] = ((ww // 10) << 4) | (ww % 10)
    s[325:329] = m.serial.to_bytes(4, "big")
    pn = m.part_number.encode("ascii")[:20].ljust(20, b" ")
    s[329:349] = pn
    s[349] = m.module_rev
    s[350], s[351] = m.dram_mfr_id
    s[352] = 0x00
    return bytes(s)


def check(img: bytes):
    """Return a list of problems found in an image (empty when consistent)."""
    errs = []
    if len(img) != 512:
        errs.append("image is not 512 bytes")
    if crc16(img[0:126]) != img[126] | (img[127] << 8):
        errs.append("base CRC (bytes 126-127) mismatch")
    if crc16(img[128:254]) != img[254] | (img[255] << 8):
        errs.append("module CRC (bytes 254-255) mismatch")
    if img[2] != 0x0C:
        errs.append("byte 2 is not DDR4")
    if img[13] & 0x07 > 3:
        errs.append("byte 13 module data bus width code is reserved")
    if img[13] & ECC_BIT and (img[13] & 0x07) != MODULE_WIDTH_72:
        errs.append("ECC bit set but module data width is not 64 bits")
    return errs


def describe(img: bytes) -> str:
    dens = {v: k for k, v in DENSITY_CODE.items()}[img[4] & 0x0F]
    rows = {v: k for k, v in ROW_BITS.items()}[(img[5] >> 3) & 7]
    cols = {v: k for k, v in COL_BITS.items()}[img[5] & 7]
    width = {v: k for k, v in WIDTH_CODE.items()}[img[12] & 7]
    ranks = ((img[12] >> 3) & 7) + 1
    bus = {0: 8, 1: 16, 2: 32, 3: 64}[img[13] & 7]
    # Byte 13 bit 3 marks eight parity lanes next to the data bus, so a module
    # carrying the ECC bit is 64 data bits + 8 parity bits = 72 bits wide.
    parity = 8 if img[13] & ECC_BIT else 0
    data_bits = bus

    def ps(i, fi):
        f = img[fi] - 256 if img[fi] > 127 else img[fi]
        return img[i] * MTB + f

    tck = ps(18, 125)
    cls = [c for c in range(7, 37) if (int.from_bytes(img[20:24], "little") >> (c - 7)) & 1]
    cap = data_bits // width * ranks * dens / 8
    bus_str = f"{bus + parity}-bit module" if parity else f"{bus}-bit module"
    return (f"DDR4 UDIMM {cap:g} GB, {ranks}R x{width}, {dens} Gb dies, {rows} row / {cols} col bits, "
            f"{bus_str}, tCKmin {tck} ps (DDR4-{int(2e6 / tck)}), CL {cls[0]}-{cls[-1]}, "
            f"tAA {ps(24, 123) / 1000:.2f} ns, part '{img[329:349].decode().strip()}'")
