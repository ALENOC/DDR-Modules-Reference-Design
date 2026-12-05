"""Generate the shared symbol library common/kicad/symbols/ddr_modules.kicad_sym."""

import os
import sys
from collections import OrderedDict

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ddrgen.kicad import block_symbol, write_symbol_lib  # noqa: E402
from ddrgen.pinouts import ddr4_udimm_288 as udimm  # noqa: E402
from ddrgen.pinouts import ddr4_x8_fbga78 as x8  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
OUT = os.path.join(ROOT, "common", "kicad", "symbols", "ddr_modules.kicad_sym")


def _stack(name_filter, balls):
    return [(n, b, t) for b, (n, t) in balls.items() if n == name_filter]


def dram_x8_symbol():
    B = x8.BALLS
    by_name = {n: (n, b, t) for b, (n, t) in B.items()}
    g = lambda n: by_name[n]  # noqa: E731
    left = [g(f"DQ{i}") for i in range(8)] + [None, g("DQS_t"), g("DQS_c"),
            g("DM_n/DBI_n/TDQS_t"), g("TDQS_c"), None, g("ZQ"), g("TEN"), None,
            _stack("VDD", B), _stack("VDDQ", B), _stack("VPP", B), g("VREFCA"), None,
            _stack("VSS", B), _stack("VSSQ", B)]
    right = [g("CK_t"), g("CK_c"), g("CKE"), g("CS_n"), g("ODT"), g("ACT_n"), None,
             g("BG0"), g("BG1"), g("BA0"), g("BA1"), None] + \
            [g(f"A{i}") for i in range(10)] + \
            [g("A10/AP"), g("A11"), g("A12/BC_n"), g("A13"), g("WE_n/A14"), g("CAS_n/A15"),
             g("RAS_n/A16"), g("A17"), None, g("PAR"), g("ALERT_n"), g("RESET_n"), None,
             g("C0/CKE1"), g("C1/CS1_n"), g("C2/ODT1")]
    return block_symbol(
        "DDR4_SDRAM_x8_FBGA78", [dict(left=left, right=right)], ref="U",
        value="MT40A2G8SA-062E",
        footprint="ddr_modules:FBGA-78_7.5x11mm_P0.8mm_DIMM",
        datasheet="https://www.micron.com/products/memory/dram-components/ddr4-sdram",
        description="DDR4 SDRAM, x8, JEDEC 78-ball FBGA (4/8/16 Gb, e.g. Micron MT40A2G8SA, "
                    "Samsung K4AAG085WB, SK hynix H5ANAG8NCJR)",
        keywords="DDR4 SDRAM DRAM memory x8 FBGA78",
        fp_filters="*FBGA*78*P0.8mm*")


def udimm_symbol():
    P = udimm.PINS

    def p(num, etype="passive"):
        return (P[num], str(num), etype)

    def by(name):
        return [n for n, v in P.items() if v == name]

    def find(name):
        r = by(name)
        assert len(r) == 1, name
        return p(r[0])

    def stack(name, etype="passive"):
        return [(name, str(n), etype) for n in by(name)]

    def byte_unit(b0, title):
        left, right = [], []
        for b in range(b0, b0 + 4):
            dq = [find(f"DQ{8 * b + i}") for i in range(8)]
            ctl = [find(f"DQS{b}_t"), find(f"DQS{b}_c"), find(f"DM{b}_n/DBI{b}_n")]
            side = left if b < b0 + 2 else right
            side.extend(dq + ctl + [None])
        return dict(left=left[:-1], right=right[:-1], title=title)

    ecc = dict(left=[find(f"CB{i}") for i in range(8)],
               right=[find("DQS8_t"), find("DQS8_c"), find("DM8_n/DBI8_n")],
               title="ECC byte (unused on x64 modules)")
    ca = dict(
        left=[find("RESET_n"), find("CKE0"), find("CKE1"), find("CS0_n"), find("CS1_n"),
              find("ODT0"), find("ODT1"), find("ACT_n"), None, find("CK0_t"), find("CK0_c"),
              find("CK1_t"), find("CK1_c"), None, find("PARITY"), find("ALERT_n"),
              find("EVENT_n"), None, find("SA0"), find("SA1"), find("SA2"), find("SCL"),
              find("SDA")],
        right=[find("BG0"), find("BG1"), find("BA0"), find("BA1"), None] +
              [find(f"A{i}") for i in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9)] +
              [find("A10/AP"), find("A11"), find("A12/BC_n"), find("A13"), find("WE_n/A14"),
               find("CAS_n/A15"), find("RAS_n/A16")],
        title="Command, address, clock, SPD")
    pwr = dict(left=[stack("VDD"), stack("VPP"), stack("VTT"), [p(146)], [p(284)]],
               right=[stack("VSS"), None, None, None, stack("NC", "no_connect")],
               title="Power")
    units = [byte_unit(0, "Data bytes 0-3"), byte_unit(4, "Data bytes 4-7"), ecc, ca, pwr]
    return block_symbol(
        "DDR4_UDIMM_288", units, ref="J", value="DDR4_UDIMM_288",
        footprint="ddr_modules:DDR4_UDIMM_288_CardEdge",
        datasheet="JEDEC MO-309 / Micron DDR4 UDIMM pin assignment",
        description="DDR4 288-pin UDIMM card edge (gold fingers, the module itself)",
        keywords="DDR4 UDIMM DIMM card edge 288",
        fp_filters="DDR4_UDIMM_288*")


def spd_symbol():
    left = [("A0", "1", "input"), ("A1", "2", "input"), ("A2", "3", "input"), None,
            ("VSS", "4", "power_in")]
    right = [("VCC", "8", "power_in"), None, ("SDA", "5", "bidirectional"),
             ("SCL", "6", "input"), ("NC", "7", "no_connect")]
    return block_symbol(
        "34AA04-ST", [dict(left=left, right=right)], ref="U", value="34AA04-I/ST",
        footprint="Package_SO:TSSOP-8_4.4x3mm_P0.65mm",
        datasheet="https://www.microchip.com/34AA04",
        description="4 Kbit I2C EEPROM for DDR4 SPD, JEDEC EE1004-v compliant, TSSOP-8",
        keywords="SPD EEPROM DDR4 EE1004 I2C",
        fp_filters="TSSOP*4.4x3mm*P0.65mm*")


def main():
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    write_symbol_lib(OUT, [dram_x8_symbol(), udimm_symbol(), spd_symbol()])
    print("wrote", OUT)


if __name__ == "__main__":
    main()
