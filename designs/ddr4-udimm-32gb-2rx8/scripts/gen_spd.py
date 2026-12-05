"""Write the SPD images for this module (spd/*.bin and a hex dump next to them)."""

import datetime
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
from ddrgen.spd import ddr4  # noqa: E402

OUT = os.path.join(os.path.dirname(D.HERE), "spd")

PROFILES = {
    # DDR4-2666 CL19: what a Z370 / Coffee Lake desktop runs at stock
    "2666": ddr4.Ddr4Timings(tck_min_ps=750, cas_latencies=tuple(range(10, 21)), trrd_s_ps=3000),
    # DDR4-3200 CL22: full speed of -062E dies, for platforms that support it
    "3200": ddr4.Ddr4Timings(tck_min_ps=625, cas_latencies=tuple(range(10, 23)), trrd_s_ps=2500),
}


def main():
    os.makedirs(OUT, exist_ok=True)
    date = datetime.date(2026, 12, 1)
    for name, t in PROFILES.items():
        # two ranks, rank 1 on the back with DDR4 address mirroring, raw card B
        m = ddr4.Ddr4Udimm(timings=t, part_number=f"DMRD-U32G2R8-{name}", date=date,
                           package_ranks=2, rank1_mirrored=True, raw_card=1,
                           module_rev=int(D.REVISION.replace(".", "")) & 0xFF)
        img = ddr4.build(m)
        errs = ddr4.check(img)
        if errs:
            raise SystemExit(errs)
        base = os.path.join(OUT, f"{D.PROJECT}_ddr4-{name}")
        with open(base + ".bin", "wb") as f:
            f.write(img)
        with open(base + ".hex.txt", "w") as f:
            f.write(f"# {ddr4.describe(img)}\n")
            for a in range(0, 512, 16):
                f.write(f"{a:03x}: " + " ".join(f"{b:02x}" for b in img[a:a + 16]) + "\n")
        print(name, ddr4.describe(img))


if __name__ == "__main__":
    main()
