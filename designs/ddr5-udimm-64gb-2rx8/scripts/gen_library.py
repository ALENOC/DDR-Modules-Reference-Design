"""Generate DDR5 symbols and footprints from the reviewed package data."""

import design as D
from ddrgen.ddr5_bga import write_footprint as write_dram
from ddrgen.ddr5_edge import write_footprint as write_edge
from ddrgen.kicad import block_symbol, write_symbol_lib
from power import POWER_IC_PINS

LIB_ROOT = D.REPO / "common" / "kicad"
FP = LIB_ROOT / "footprints" / "ddr5_modules.pretty"
SYMBOLS = LIB_ROOT / "symbols" / "ddr5_modules.kicad_sym"


def edge_symbol():
    contacts = {name: str(pin) for pin, name in D.EDGE.PINS.items()}

    def single(name):
        return name, contacts[name], "passive"

    def lane(byte, ch):
        return [single(f"DQ{byte * 8 + n}_{ch}") for n in range(8)] + [
            single(f"DQS{byte}_{ch}_t"), single(f"DQS{byte}_{ch}_c"), single(f"DM{byte}_{ch}_n")
        ]

    units = []
    for ch in ("A", "B"):
        units.append(dict(left=lane(0, ch) + [None] + lane(1, ch),
                          right=lane(2, ch) + [None] + lane(3, ch), title=f"Channel {ch} data"))
    for ch in ("A", "B"):
        left = [single(f"CA{i}_{ch}") for i in range(13)]
        right = [single(f"CK{rank}_{ch}_{leg}") for rank in range(2) for leg in ("t", "c")]
        right += [None] + [single(f"CS{rank}_{ch}_n") for rank in range(2)]
        units.append(dict(left=left, right=right, title=f"Channel {ch} command and clock"))
    aux = ["HSCL", "HSDA", "HSA", "PWR_EN", "PWR_GOOD", "RESET_n", "ALERT_n"]
    assigned = {pin for u in units for side in ("left", "right") for contact in u[side]
                if contact for pin in (contact[1],)} | {contacts[name] for name in aux}
    bulk = [(name, str(pin), "passive") for pin, name in D.EDGE.PINS.items() if name == "VIN_BULK"]
    grounds = [("VSS", str(pin), "passive") for pin, name in D.EDGE.PINS.items() if name == "VSS"]
    unused = [(name, str(pin), "no_connect") for pin, name in D.EDGE.PINS.items()
              if str(pin) not in assigned and name not in ("VIN_BULK", "VSS")]
    units.append(dict(left=[single(name) for name in aux], right=[bulk, grounds], title="Power and sideband"))
    units.append(dict(left=unused[:len(unused) // 2], right=unused[len(unused) // 2:],
                      title="Unused on 64-bit modules"))
    return block_symbol("DDR5_UDIMM_288", units, ref="J", footprint=D.FP_EDGE,
                        description="288-contact DDR5 UDIMM card edge")


def dram_symbol():
    balls = D.X8.BALLS
    groups = {name: [(name, ball, pin_type) for ball, (p, pin_type) in balls.items() if p == name]
              for name, _ in balls.values()}
    names_left = [f"DQ{i}" for i in range(8)] + ["DQS_t", "DQS_c", "DM_n", "TDQS_c",
                  None, "LBDQ", "LBDQS", "ZQ", None, "VDD", "VDDQ", "VPP", "VSS", "DNU"]
    names_right = [f"CA{i}" for i in range(14)] + [
        None, "CK_t", "CK_c", "CS_n", "CA_ODT", "MIR", "CAI", "TEN", "RESET_n", "ALERT_n"]

    def side(names):
        return [None if name is None else groups[name][0] if len(groups[name]) == 1
                else groups[name] for name in names]

    return block_symbol("DDR5_SDRAM_x8_FBGA82", [dict(left=side(names_left), right=side(names_right))],
                        ref="U", value=D.X8.MPN, footprint=D.FP_DRAM,
                        description="SK hynix 32 Gb DDR5 SDRAM x8 MO-210-AN")


def power_symbols():
    for name, pins in POWER_IC_PINS.items():
        part = next(p for p in D.PARTS if p.lib_id == f"ddr5_modules:{name}")
        rows = [(label, str(pin), pin_type) for pin, (label, pin_type) in pins.items()]
        split = (len(rows) + 1) // 2
        yield block_symbol(name, [dict(left=rows[:split], right=rows[split:])],
                           ref="U", value=part.value, footprint=part.footprint)


def main():
    write_edge(FP / (D.FP_EDGE.split(":")[1] + ".kicad_mod"))
    write_dram(FP / (D.FP_DRAM.split(":")[1] + ".kicad_mod"))
    write_symbol_lib(SYMBOLS, [edge_symbol(), dram_symbol(), *power_symbols()])


if __name__ == "__main__":
    main()
