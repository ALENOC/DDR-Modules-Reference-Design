"""Checks for the DDR4 SPD builder.

The reference vector is the base block (bytes 0-127) of a commercial
DDR4-2400 8 GB 1Rx8 UDIMM (8 Gb x8 dies, Micron DRAM). Rebuilding it from its
parameters must give the identical bytes, CRC included.
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from ddrgen.spd import ddr4  # noqa: E402

REF_8GB_1RX8_2400 = bytes.fromhex(
    "23110c028521000800000003010300000000070dfc2b00006b6b6b11006bf00a"
    "2008000500a81b2828007800143c000000000000000000000000000016361636"
    "1636163600202b0c2b0c2b0c2b0c000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000009db5cacacacae7d6fff5")


def test_crc_check_value():
    assert ddr4.crc16(b"123456789") == 0x31C3


def test_reference_module_rebuilds_bit_exact():
    t = ddr4.Ddr4Timings(tck_min_ps=833, tck_max_ps=1600,
                         cas_latencies=(9, 10, 11, 12, 13, 14, 15, 16, 18, 20),
                         taa_ps=13321, trcd_ps=13321, trp_ps=13321, tras_ps=32000, trc_ps=45321,
                         trfc1_ps=350000, trfc2_ps=260000, trfc4_ps=160000, tfaw_ps=21000,
                         trrd_s_ps=3300, trrd_l_ps=4901, tccd_l_ps=5000, twr_ps=15000,
                         twtr_s_ps=2500, twtr_l_ps=7500)
    m = ddr4.Ddr4Udimm(die_density_gbit=8, row_bits=16, timings=t, bit_map=REF_8GB_1RX8_2400[60:78])
    img = ddr4.build(m)
    assert img[:128] == REF_8GB_1RX8_2400, [
        (i, hex(a), hex(b)) for i, (a, b) in enumerate(zip(img[:128], REF_8GB_1RX8_2400)) if a != b]
    assert ddr4.check(img) == []


def test_16gb_module_decodes():
    img = ddr4.build(ddr4.Ddr4Udimm())
    assert ddr4.check(img) == []
    d = ddr4.describe(img)
    assert "16 GB" in d and "1R x8" in d and "DDR4-2666" in d, d


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
