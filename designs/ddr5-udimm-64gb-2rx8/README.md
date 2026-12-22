# DDR5 UDIMM 64 GB 2Rx8

Unbuffered, non-ECC 288-contact module with sixteen SK hynix 32 Gb x8 DRAMs (H5CG58MGBDX051) in two ranks, a
Richtek RTQ5132 power management IC and a Renesas SPD5118 hub. The two 32-bit subchannels have their own clocks,
chip selects and command/address buses. The base rate is DDR5-5600 at 1.10 V.

The board is fully routed and passes the KiCad checks. No module has been built yet: every signal and overclocking
figure below comes from simulation of the routed copper. See the [bring-up procedure](docs/bring-up.md).

## Board views

![Routed DDR5 UDIMM](docs/images/board-oblique.png)

[Front](docs/images/board-top.png) · [Back](docs/images/board-bottom.png) ·
[Inner signal layers](docs/images/board-inner-signal.png)

## Main parts

| Part | Reference | Notes |
| --- | --- | --- |
| DRAM | U1 to U16, SK hynix H5CG58MGBDX051 | 32 Gb x8, 82 balls, DDR5-5600. Rank 1 is on the back with the MIR strap set |
| PMIC | U17, Richtek RTQ5132GQWF-310 | VDD 1.1 V, VDDQ 1.1 V, VPP 1.8 V, LDOs for the hub. Check the order code and MTP settings |
| SPD hub | U18, Renesas SPD5118-Y1B000NCG8 | 1024 bytes, programmed per module |

A replacement DRAM needs the same 82-ball pinout and a 32 Gb x8 die. Check its capacitance and package delay
against the limits in [the eye report](docs/si-eye.md): the clock margin depends on both.
[Design notes and data sheets](docs/design-notes.md).

## KiCad and regeneration

Open the [KiCad project](hardware/ddr5_udimm_64gb_2rx8.kicad_pro) and keep the repository layout, so KiCad finds the
shared libraries. `./scripts/build.sh` regenerates library, schematic, board, routing and check reports. It needs
KiCad 10, Python with `pcbnew` and NumPy, and a C compiler. It overwrites manual edits. Two builds give the same copper.

| Step | Command in `scripts/` |
| --- | --- |
| Eyes and overclocking sweep | `si_eye.py`, `si_overclock.py` |
| Timing, supply impedance, lengths | `flyby_timing.py`, `pdn_analysis.py`, `report.py` |
| KiSI field solver screen | `run_si.sh`, then `si_report.py` and `si_figures.py` |
| Board images, fabrication package | `render_images.sh`, `export_fab.py` |

See [stackup and rules](docs/stackup-and-rules.md), [assembly](docs/assembly.md),
[SPD programming](docs/spd-programming.md) and [bring-up](docs/bring-up.md).

## Verification

KiCad DRC: 0 errors, 0 unconnected pads, 0 schematic parity issues. The 60 remaining DRC entries are warnings: 41
escape vias that serve one layer only and 19 library notes. ERC: 0 errors, 0 warnings.
[DRC](docs/drc.rpt) · [ERC](docs/erc.rpt) · [Routing log](docs/routing-log.txt) · [BOM](docs/bom.csv)

| Simulation at DDR5-5600, 1.10 V | Result | Limit |
| --- | ---: | ---: |
| Worst command/address eye, 2N | 305 mV | 110 mV |
| CA window common to all DRAMs of a subchannel, after the 0.2 tCK mask | +279 ps | 0 ps |
| Smallest clock amplitude, differential peak to peak | 741 mV | 120 mV |
| Clock P to N arrival difference | 6 ps | |
| Worst DQ write eye, all 64 bits and both ranks, no DFE | 344 mV | 60 mV |
| Worst DQ read eye, no DFE | 208 mV | 60 mV |
| VDD / VDDQ impedance up to 100 MHz | 14.9 / 15.0 mOhm | 55 mOhm |
| VPP impedance up to 100 MHz | 82.5 mOhm | 450 mOhm |

The limits come from the data sheet of the fitted DRAM. The module needs the 2N command rate, which is the DDR5
default: in 1N no common CA window is left. The eyes leave out jitter and crosstalk, and the host trace, the
drivers and the package lines are assumptions listed in [the eye report](docs/si-eye.md).

![Worst command/address eye at DDR5-5600](docs/images/si-eye-ca-5600.svg)

![Worst DQ write eye at DDR5-5600](docs/images/si-eye-dq-write-5600.svg)

![Worst DQ read eye at DDR5-5600](docs/images/si-eye-dq-read-5600.svg)

[Signal integrity overview](docs/signal-integrity.md) · [Fly-by timing](docs/si-flyby.md) ·
[KiSI report](docs/si-report.md) · [Supply impedance](docs/si-pdn.md) · [Routed lengths](docs/routing-report.md)

## Overclocking headroom

Simulated at 1.35 V, 2N, one DIMM per channel. Each rate is held against the data sheet limits of its own speed bin.

| Rate | Clock p-p (limit) | CA eye | Common CA window | DQ write | DQ read | Outlook |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| **DDR5-6400** | 808 mV (100) | 369 mV | +209 ps | 483 mV | 311 mV | Wide margin |
| **DDR5-7200** | 442 mV (100) | 356 mV | +161 ps | 429 mV | 253 mV | Wide margin |
| **DDR5-8000** | 200 mV (100) | 323 mV | +108 ps | 389 mV | 214 mV | Passes, depends on the DRAM package |
| **DDR5-8400** | 156 mV (100) | 264 mV | +81 ps | 376 mV | 191 mV | Highest passing rate |
| **DDR5-8800** | 87 mV (100) | 279 mV | +70 ps | 351 mV | 186 mV | Clock too small, needs a clock driver (CUDIMM) |

![Signal levels against data rate](docs/images/si-oc-headroom.svg)

![CA window against data rate](docs/images/si-oc-timing.svg)

![Worst DQ read eye at DDR5-8400](docs/images/si-oc-eye-dq.svg)

For comparison, the fastest 2 x 64 GB kit found on sale is
[DDR5-8000](https://www.gskill.com/community/1502239313/1744105275/G.SKILL-Announces-Worlds-First-Large-Capacity-128GB-64GBx2-DDR5-Overclocked-Memory-Kit-at-DDR5-8000)
and the fastest one shown is
[DDR5-8400](https://www.gskill.com/community/1502239313/1746178905/G.SKILL-Showcases-DDR5-8400-CL44-128GB-2x64GB-High-Speed-Large-Capacity-Overclocked-Memory).
The routed channel leaves room for the same range. That is not a claim about a finished module: the DRAM fitted here
is a DDR5-5600 part, and above about 7200 MT/s the result depends on its package. With a slow package (28 ps instead
of the assumed 20 ps) the clock limit falls to DDR5-7600. The full sweep, with voltage, laminate and package
sensitivity and the setup steps, is in [docs/overclocking.md](docs/overclocking.md).

## Manufacturing package

Prototype outputs in [`fab/`](fab/), regenerated by `scripts/export_fab.py`:

- [Gerber and drill archive](fab/ddr5_udimm_64gb_2rx8-gerbers.zip) ([unpacked](fab/gerbers/)) · [Fabrication notes](fab/FAB-NOTES.txt)
- [Production BOM](fab/ddr5_udimm_64gb_2rx8-bom.csv) · [Placement list](fab/ddr5_udimm_64gb_2rx8-cpl.csv) · [KiCad centroid file](fab/ddr5_udimm_64gb_2rx8-pos.csv)
- [IPC-D-356 netlist](fab/ddr5_udimm_64gb_2rx8.d356) · [Plated drill map](fab/ddr5_udimm_64gb_2rx8-PTH-drl_map.pdf) · [Unplated drill map](fab/ddr5_udimm_64gb_2rx8-NPTH-drl_map.pdf)
- [Assembly top](fab/ddr5_udimm_64gb_2rx8-assembly-top.pdf) · [Assembly bottom](fab/ddr5_udimm_64gb_2rx8-assembly-bottom.pdf) · [Schematic](fab/ddr5_udimm_64gb_2rx8-schematic.pdf)

Before an order: fabricator approval of the stackup, a review of the PMIC settings, and a check of the outline against
the drawing of the target socket.
