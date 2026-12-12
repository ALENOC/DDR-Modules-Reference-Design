"""Write the SPD images for the 72-bit DDR4 RDIMM 128GB module.

The image encodes the module geometry, the 3DS x4 DRAM topology, the rank count,
and the eight parity lanes that sit next to the 64-bit data bus.
"""

import datetime
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
import project  # noqa: E402

sys.path.insert(0, project.DDRGEN)
from spd.ddr4_rcd import encode_rcd02_spd, check_rcd02, describe_rcd02  # noqa: E402

OUT = os.path.join(project.SPD)


def main():
    os.makedirs(OUT, exist_ok=True)
    date = datetime.date(2026, 12, 1)
    # DDR4 SPD encoding parameters for RDIMM 128GB: 8 Gb dies, 4 high 3DS stack
    # (32 Gb per package, D.DRAM_CAPACITY), x4, 2 package ranks, 72-bit bus
    die_gbit = 8
    dies = D.DRAM_HEIGHT                       # 4H stack
    assert die_gbit * dies == D.DRAM_CAPACITY
    width = D.DRAM_WIDTH
    ranks = D.RANKS
    row_bits = 17
    col_bits = 10
    # 64 data bits plus 8 parity bits: the ECC bit at byte 13 bit 3 marks the
    # eight parity lanes, and the data width code stays 64 (3).
    bus_width = 72
    img = encode_rcd02_spd(die_gbit, width, ranks, dies,
                           row_bits=row_bits, col_bits=col_bits, bus_width=bus_width,
                           ecc=True, module_date=date, module_serial=1,
                           module_part=D.VENDORS[D.VENDOR]["module"],
                           module_rev=int(D.REVISION.replace(".", "")) & 0xFF,
                           rank1_mirrored=True)
    errs = check_rcd02(img)
    if errs:
        raise SystemExit(errs)
    base = os.path.join(OUT, f"{D.PROJECT}_ddr4")
    with open(base + ".bin", "wb") as f:
        f.write(img)
    with open(base + ".hex.txt", "w") as f:
        f.write(f"# {describe_rcd02(img)}\n")
        for a in range(0, 512, 16):
            f.write(f"{a:03x}: " + " ".join(f"{b:02x}" for b in img[a:a + 16]) + "\n")
    print(D.PROJECT, describe_rcd02(img))
    print(f"Module capacity: {D.BOARD_CAPACITY} Gb ({D.BOARD_CAPACITY // 8} GB usable)")
    print(f"Rank count: {D.RANKS} package ranks, {ranks * dies} logical ranks ({dies} dies per package)")


if __name__ == "__main__":
    main()
