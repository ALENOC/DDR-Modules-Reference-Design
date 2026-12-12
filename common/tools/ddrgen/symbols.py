"""Generate the shared symbol library common/kicad/symbols/ddr_modules.kicad_sym."""

import os
import sys
from collections import OrderedDict

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ddrgen.kicad import block_symbol, write_symbol_lib  # noqa: E402
from ddrgen.pinouts import ddr4_rcd02_253 as rcd02  # noqa: E402
from ddrgen.pinouts import ddr4_udimm_288 as udimm  # noqa: E402
from ddrgen.pinouts import ddr4_x4_3DS as x4  # noqa: E402
from ddrgen.pinouts import ddr4_x8_fbga78 as x8  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
OUT = os.path.join(ROOT, "common", "kicad", "symbols", "ddr_modules.kicad_sym")


def _stack(name_filter, balls):
    return [(n, b, t) for b, (n, t) in balls.items() if n == name_filter]


def _coverage(units, balls):
    """Flatten the unit rows and verify every ball is used exactly once."""
    seen = []
    for u in units:
        for side in ("left", "right"):
            for e in u[side]:
                if e is None:
                    continue
                if isinstance(e, list):
                    seen.extend(e)
                else:
                    seen.append(e)
    ids = [p[1] for p in seen]
    assert len(ids) == len(balls), "pin count"
    assert set(ids) == set(balls), "ball coverage"
    assert len(set(ids)) == len(ids), "duplicate ball id"
    return seen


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


def _rdimm_pins():
    """RDIMM contact table: the UDIMM table plus the RDIMM overrides."""
    from ddrgen.pinouts import ddr4_rdimm_288
    return ddr4_rdimm_288.PINS


def rdimm_symbol():
    """DDR4 288-pin x4 RDIMM card edge. Unlike the UDIMM symbol, every contact
    that carries a signal on an RDIMM (DQS9..DQS17, C0..C2, A17) has its own
    visible pin; only the true NC contacts are stacked."""
    P = _rdimm_pins()

    def find(name):
        r = [n for n, v in P.items() if v == name]
        assert len(r) == 1, name
        return (P[r[0]], str(r[0]), "passive")

    def stack(name, etype="passive"):
        return [(name, str(n), etype) for n, v in sorted(P.items()) if v == name]

    def byte_unit(b0, title):
        left, right = [], []
        for b in range(b0, b0 + 4):
            side = left if b < b0 + 2 else right
            side.extend([find(f"DQ{8 * b + i}") for i in range(8)] +
                        [find(f"DQS{b}_t"), find(f"DQS{b}_c"),
                         find(f"DQS{b + 9}_t"), find(f"DQS{b + 9}_c"), None])
        return dict(left=left[:-1], right=right[:-1], title=title)

    ecc = dict(left=[find(f"CB{i}") for i in range(8)],
               right=[find("DQS8_t"), find("DQS8_c"), find("DQS17_t"), find("DQS17_c")],
               title="ECC byte")
    ca = dict(
        left=[find("RESET_n"), find("CKE0"), find("CKE1"), find("CS0_n"), find("CS1_n"),
              find("CS2_n/C0"), find("CS3_n/C1"), find("NC/C2"), find("ODT0"),
              find("ODT1"), find("ACT_n"), None, find("CK0_t"), find("CK0_c"),
              find("CK1_t"), find("CK1_c"), None, find("PARITY"), find("ALERT_n"),
              find("EVENT_n"), None, find("SA0"), find("SA1"), find("SA2"),
              find("SCL"), find("SDA")],
        right=[find("BG0"), find("BG1"), find("BA0"), find("BA1"), None] +
              [find(f"A{i}") for i in range(10)] +
              [find("A10/AP"), find("A11"), find("A12/BC_n"), find("A13"),
               find("WE_n/A14"), find("CAS_n/A15"), find("RAS_n/A16"), find("A17")],
        title="Command, address, clock, SPD")
    pwr = dict(left=[stack("VDD"), stack("VPP"), stack("VTT"), stack("VREFCA"),
                     stack("VDDSPD")],
               right=[stack("VSS"), None, stack("NC", "no_connect")],
               title="Power")
    units = [byte_unit(0, "Data bytes 0-3"), byte_unit(4, "Data bytes 4-7"), ecc, ca, pwr]
    placed = {p[1] for u in units for side in ("left", "right") for e in u[side] if e
              for p in (e if isinstance(e, list) else [e])}
    assert placed == {str(n) for n in P}, sorted({str(n) for n in P} - placed)
    return block_symbol(
        "DDR4_RDIMM_288", units, ref="J", value="DDR4_RDIMM_288",
        footprint="ddr_modules:DDR4_UDIMM_288_CardEdge",
        datasheet="JEDEC MO-309 / Micron 288-pin DDR4 RDIMM pin assignment",
        description="DDR4 288-pin x4 RDIMM card edge (gold fingers, the module itself)",
        keywords="DDR4 RDIMM DIMM card edge 288",
        fp_filters="DDR4_UDIMM_288*")


def dram_x4_symbol():
    """DDR4 SDRAM, x4, 3DS 4-high, JEDEC 78-ball FBGA (Micron MT40A8G4)."""
    B = x4.BALLS

    def stack(name):
        return [(n, b, t) for b, (n, t) in sorted(B.items()) if n == name]

    def g(name):
        r = stack(name)
        assert len(r) == 1, name
        return r[0]

    def nc(name):
        return [(n, b, "no_connect") for b, (n, t) in sorted(B.items()) if n == name]

    data = dict(
        left=[g(f"DQ{i}") for i in range(4)] + [None, g("ZQ"), g("TEN"), g("VREFCA"),
              None, g("RESET_n"), g("ALERT_n")],
        right=[g("DQS_t"), g("DQS_c")],
        title="Data, strobe, calibration")
    ca = dict(
        left=[g("CK_t"), g("CK_c"), None, g("CKE"), g("CS_n"), g("ODT"), g("ACT_n"),
              g("PAR"), None, g("C0"), g("C1"), g("C2"), None,
              g("BG0"), g("BG1"), g("BA0"), g("BA1")],
        right=[g(f"A{i}") for i in range(10)] +
              [g("A10/AP"), g("A11"), g("A12/BC_n"), g("A13"), g("WE_n/A14"),
               g("CAS_n/A15"), g("RAS_n/A16"), g("A17")],
        title="Command, address, clock, bank, chip ID")
    pwr = dict(
        left=[stack("VDD"), stack("VDDQ"), stack("VPP")],
        right=[stack("VSS"), stack("VSSQ"), None] + nc("NF") + nc("NC"),
        title="Power, not connected")
    assert len(_coverage([data, ca, pwr], B)) == len(x4.SIGNALS), "pin count"
    return block_symbol(
        "DDR4_SDRAM_x4_3DS", [data, ca, pwr], ref="U", value=x4.MPN,
        footprint="ddr_modules:FBGA-78_8x12mm_P0.8mm",
        datasheet="https://www.micron.com/products/memory/dram-components/ddr4-sdram",
        description="DDR4 SDRAM, x4, 3DS 4-high, 32Gb, JEDEC 78-ball FBGA "
                    "(Micron MT40A8G4)",
        keywords="DDR4 SDRAM DRAM memory x4 3DS FBGA78",
        fp_filters="*FBGA*78*P0.8mm*")


def rcd02_symbol():
    """DDR4RCD02 register clock driver, 253-ball FCBGA (4RCD0232K)."""
    B = rcd02.BALLS

    def stack(name):
        r = [(n, b, t) for b, (n, t) in sorted(B.items()) if n == name]
        assert r, name
        return r

    def side(p):
        """Outputs of side p ("QA" or "QB"): addresses left, control right."""
        addr = [stack(f"{p}A{i}") if f"{p}A{i}" in names else stack(
            next(n for n in names if n.split("/")[0] == f"{p}A{i}")) for i in range(18)]
        ctl = [stack(n) for n in (
            f"{p}BA0", f"{p}BA1", f"{p}BG0", f"{p}BG1", f"{p}ACT_n", f"{p}PAR")]
        ctl += [stack(next(n for n in names if n.split("/")[0] == f"{p}C{i}"))
                for i in range(3)]
        ctl += [stack(n) for n in (
            f"{p}CS0_n", f"{p}CS1_n", f"{p}CKE0", f"{p}CKE1", f"{p}ODT0", f"{p}ODT1")]
        title = "Side A outputs (left DRAMs)" if p == "QA" else "Side B outputs (right DRAMs)"
        return dict(left=addr, right=ctl, title=title)

    names = {n for n, _t in B.values()}

    def host(n):
        return stack(next(x for x in names if x.split("/")[0] == n))

    hostu = dict(
        left=[host(f"DA{i}") for i in range(18)],
        right=[stack(n) for n in ("DBA0", "DBA1", "DBG0", "DBG1", "DACT_n", "DPAR",
               "DCS0_n", "DCS1_n")] + [host("DC0"), host("DC1"), stack("DC2")] +
              [stack(n) for n in ("DCKE0", "DCKE1", "DODT0", "DODT1", "CK_t", "CK_c",
               "DRST_n", "ALERT_n", "ERROR_IN_n")],
        title="Host inputs from the edge connector")
    misc = dict(
        left=[host(f"Y{k}_t") for k in range(4)] + [None] +
             [host(f"Y{k}_c") for k in range(4)],
        right=[stack("QRST_n"), stack("QVrefCA"), stack("VrefCA"), stack("ZQCAL"),
               stack("BFUNC"), None, stack("SA0"), stack("SA1"), stack("SA2"),
               stack("SCL"), stack("SDA")],
        title="DRAM clocks, reset, references, SPD bus")
    unused = dict(
        left=[stack(f"BCOM{i}") for i in range(4)] +
             [stack(n) for n in ("BCK_t", "BCK_c", "BODT", "BCKE", "BVrefCA")],
        right=[stack(n) for n in ("NU", "RFU0", "RFU1", "RFU2/LCKE", "RFU3/LCOM2")],
        title="LRDIMM buffer control and reserved (unused)")
    pwr = dict(
        left=[stack("VDD"), stack("VDDSPD"), stack("AVDD"), stack("PVDD")],
        right=[stack("VSS"), stack("AVSS"), stack("PVSS")],
        title="Power")
    units = [hostu, side("QA"), side("QB"), misc, unused, pwr]
    assert len(_coverage(units, B)) == len(rcd02.BALLS), "pin count"
    return block_symbol(
        "DDR4RCD02", units, ref="U", value="4RCD0232K",
        footprint="ddr_modules:FBGA-253_8x13.5mm_P0.5x0.65mm",
        datasheet="JEDEC JESD82-31A.01 section 2.20 / Table 20 (DDR4RCD02 ballout)",
        description="DDR4RCD02 register clock driver, 253-ball FCBGA "
                    "(e.g. Micron 4RCD0232K, Renesas RCD02, Intelligent Memory)",
        keywords="DDR4 RCD register clock driver FCBGA253 RDIMM",
        fp_filters="*FBGA*253*P0.5x0.65mm*")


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
    write_symbol_lib(
        OUT,
        [dram_x8_symbol(), dram_x4_symbol(), rcd02_symbol(), udimm_symbol(), spd_symbol(),
         rdimm_symbol()],
    )
    print("wrote", OUT)


if __name__ == "__main__":
    main()
