# DDR5 UDIMM 64 GB 2Rx8

> [!WARNING]
> **No warranty and no liability.** This design is provided "as is" and has not been built or measured. Use it, and the files in
> `fab/`, at your own risk. See the [full notice](../../README.md) and section 6 of the [licence](../../LICENSE).

Unbuffered, non-ECC 288-contact module with sixteen SK hynix 32 Gb x8 DRAMs (H5CG58MGBDX051) in two ranks, a
Richtek RTQ5132 power management IC and a Renesas SPD5118 hub. The two 32-bit subchannels have their own clocks,
chip selects and command/address buses. The base rate is DDR5-5600 at 1.10 V.

The board is fully routed and passes the KiCad checks. No module has been built yet: every signal and overclocking
figure below comes from simulation of the routed copper. See the [bring-up procedure](docs/bring-up.md).

> [!IMPORTANT]
> **Use release v1.0 or later.** Files from before it must not be built: the 5 V input and the inductor outputs of the PMIC
> ran on 0.10 mm tracks with one via per rail. The input lost 1.8 V at full load. The supply copper is new since v1.0, and the
> decoupling now has more than the 350 uF per rail that the PMIC data sheet asks for.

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

Other DRAMs that fit the board are listed under [pin compatible DRAMs](#pin-compatible-drams).
[Design notes and data sheets](docs/design-notes.md).

## Pin compatible DRAMs

Any DDR5 x8 part in the JEDEC MO-210 pattern (6 columns, rows A to N, 0.8 mm pitch) drops in without a board change. The
78-ball version fits the same land pattern: the four extra balls of the 82-ball package are mechanical supports without a
signal. Bodies up to 10.1 x 11 mm or 9 x 11.3 mm leave at least 0.7 mm to the next part.

Fit sixteen parts of one type. The density of the DRAM sets the capacity of the module.

| Module | Vendor | Part number | Speed | CL-tRCD-tRP | Package | Source |
| --- | --- | --- | --- | --- | --- | --- |
| **64 GB** (32 Gb) | SK hynix | **H5CG58MGBDX051** (fitted) | DDR5-5600 | 46-45-45 | 82 balls, 9 x 11.3 mm | [1] data sheet |
| | SK hynix | H5CG58MHBDX051 | DDR5-6400 | 52-52-52 | 82 balls | [1] data sheet |
| | SK hynix | H5CG58MKBDX051 | DDR5-7200 | 58-58-58 | 82 balls | [1] data sheet |
| | SK hynix | H5CG58MMBDX051 | DDR5-8000 | 64-64-64 | 82 balls | [1] data sheet |
| | Micron | MT60B4G8AT-64B:B | DDR5-6400 | check | 78 balls, 7.5 x 11.5 mm | [2] vendor catalog |
| **48 GB** (24 Gb) | SK hynix | H5CGD8MGBDX021 | DDR5-5600 | check | 82 balls (part code) | [3] distributor |
| | SK hynix | H5CGD8MHBDX021 | check | check | 82 balls (part code) | [4] teardown |
| | Micron | MT60B3G8RW-56B:B | DDR5-5600 | check | 78 balls, 8 x 11 mm | [5] distributor, listed as obsolete |
| | Micron | MT60B3G8RW-64B:B | DDR5-6400 | check | 78 balls, 8 x 11 mm | [6] distributor, listed as obsolete |
| | Samsung | K4RHE086VB-BCWM | DDR5-5600 | check | 82 balls | [7] product list |
| **32 GB** (16 Gb) | SK hynix | H5CG48AGBDX018 | DDR5-5600 | check | 82 balls, 9.5 x 11 mm | [8] distributor |
| | Micron | MT60B2G8RZ-56B:D, also IT | DDR5-5600 | 46-45-45 | 78 balls, 7.5 x 11 mm | [9] data sheet |
| | Micron | MT60B2G8RZ-64B:D, also IT | DDR5-6400 | 52-52-52 | 78 balls, 7.5 x 11 mm | [9] data sheet |
| | Micron | MT60B2G8RZ-72B:D | DDR5-7200 | 58-58-58 | 78 balls, 7.5 x 11 mm | [9] data sheet, advance status |
| | Samsung | K4RAH086VB-BCWM, -BIWM | DDR5-5600 | check | 82 balls | [7] product list |
| | Samsung | K4RAH086VP-BCWM | DDR5-5600 | check | 82 balls | [7] product list |
| | Samsung | K4RAH086VB-BCQK, -BIQK | DDR5-4800 | check | 82 balls | [7] product list |
| | Nanya | NT5FF2048M8A3-Q5 | DDR5-5600 | check | 82 balls, 10.1 x 11 mm | [10] teardown |

The ball map was compared signal by signal for the SK hynix 32 Gb and the Micron 16 Gb Rev D data sheets, and it is the
same. For the other parts the match follows from the JEDEC package, so check the data sheet before an order. "check"
means that the source does not give the value. The list holds the parts found with a public source in December 2026. No
part number with such a source was found for a Samsung 32 Gb x8 die or for CXMT.

What changes with another part:

- **SPD:** the generator covers the 32 Gb SK hynix die at DDR5-5600. Another vendor or speed needs its own vendor ID, timings
  and tRFC, and 16 or 24 Gb dies also need their own density byte. See [SPD programming](docs/spd-programming.md).
- **Speed:** the eye and speed results below use the input capacitance and package delay of the fitted part. The clock margin
  depends on both, so run `scripts/si_overclock.py` again with the values of the new part.
- **Faster grades:** the module is laid out for DDR5-5600 and passes higher rates in simulation only.

[1]: https://uttc.com.tw/wp-content/uploads/2026/01/DDR5_SDRAM_32Gb_M-die_Rev.1.2-1_H5CG58MHBDX051N.pdf
[2]: https://www.micron.com/products/memory/dram-components/ddr5-sdram/part-catalog/part-detail/mt60b4g8at-64b-b
[3]: https://www.fusionww.com/shop/product/4294210/H5CGD8MGBDX021N
[4]: https://www.techinsights.com/blog/sk-hynix-h5cgd8mhbd-x021-d1a-euv-24gb-ddr5-dram-memory-floorplan-analysis
[5]: https://www.digikey.com/en/products/detail/micron-technology-inc/MT60B3G8RW-56B-B/22041490
[6]: https://www.digikey.ca/en/products/detail/micron-technology-inc/MT60B3G8RW-64B-B/22041429
[7]: http://www.samsung.glochip.com/pd.jsp?fromMid=352&id=23
[8]: https://www.lcsc.com/product-detail/C46552763.html
[9]: https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/7969/16gb-ddr5-sdram-dierevd.pdf
[10]: https://www.techinsights.com/ko/node/59834

## KiCad and regeneration

Open the [KiCad project](hardware/ddr5_udimm_64gb_2rx8.kicad_pro) and keep the repository layout, so KiCad finds the
shared libraries. `./scripts/build.sh` regenerates library, schematic, board, routing and check reports. It needs
KiCad 10, Python with `pcbnew` and NumPy, and a C compiler. It overwrites manual edits.

| Step | Command in `scripts/` |
| --- | --- |
| Eyes and overclocking sweep | `si_eye.py`, `si_overclock.py` |
| Timing, supply impedance and copper, lengths | `flyby_timing.py`, `pdn_analysis.py`, `power_dc.py`, `report.py` |
| KiSI field solver screen | `run_si.sh`, then `si_report.py` and `si_figures.py` |
| Board images, fabrication package | `render_images.sh`, `export_fab.py` |

See [stackup and rules](docs/stackup-and-rules.md), [assembly](docs/assembly.md),
[SPD programming](docs/spd-programming.md) and [bring-up](docs/bring-up.md).

## Verification

KiCad DRC: 0 errors, 0 unconnected pads, 0 schematic parity issues. The 4 remaining DRC entries are warnings for
escape vias that serve one layer only. ERC: 0 errors, 0 warnings.
[DRC](docs/drc.rpt) · [ERC](docs/erc.rpt) · [Routing log](docs/routing-log.txt) · [BOM](docs/bom.csv)

| Simulation at DDR5-5600, 1.10 V | Result | Limit |
| --- | ---: | ---: |
| Worst command/address eye, 2N | 351 mV | 110 mV |
| CA window common to all DRAMs of a subchannel, after the 0.2 tCK mask | +296 ps | 0 ps |
| Smallest clock amplitude, differential peak to peak | 742 mV | 120 mV |
| Clock P to N arrival difference | 6 ps | |
| Worst DQ write eye, all 64 bits and both ranks, no DFE | 344 mV | 60 mV |
| Worst DQ read eye, no DFE | 209 mV | 60 mV |
| VDD / VDDQ impedance at the worst DRAM, 2 to 10 MHz | 2.9 / 2.4 mOhm | 10 mOhm |
| VDD / VDDQ impedance at the worst DRAM, 10 to 20 MHz | 6.1 / 5.1 mOhm | 20 mOhm |
| Lowest VDD at a DRAM, 4 A and a 2 A load step | 1.076 V | 1.067 V |
| 5 V input, DC drop from the contacts to the PMIC at 2.4 A | 36 mV | 100 mV |
| VDD / VDDQ, DC drop from the inductor to the farthest DRAM at 4 A | 7 / 7 mV | 22 mV |
| Most loaded supply via at 5.0 V input, share of the 10 kelvin current | 88 % | 100 % |

The limits come from the data sheet of the fitted DRAM. The module needs the 2N command rate, which is the DDR5
default: in 1N no common CA window is left. The eyes leave out jitter and crosstalk, and the host trace, the
drivers and the package lines are assumptions listed in [the eye report](docs/si-eye.md). KiSI finds at most 5.2 % crosstalk
on a net, near and far end added up. At DDR5-5600 that takes no more than 115 mV off an eye.

![Worst command/address eye at DDR5-5600](docs/images/si-eye-ca-5600.svg)

![Worst DQ write eye at DDR5-5600](docs/images/si-eye-dq-write-5600.svg)

![Worst DQ read eye at DDR5-5600](docs/images/si-eye-dq-read-5600.svg)

[Signal integrity overview](docs/signal-integrity.md) · [Fly-by timing](docs/si-flyby.md) ·
[KiSI report](docs/si-report.md) · [Supply impedance](docs/si-pdn.md) · [Supply copper](docs/power-dc.md) · [Power integrity review](docs/power-integrity.md) · [Routed lengths](docs/routing-report.md)

## Overclocking headroom

Simulated at 1.35 V, 2N, one DIMM per channel. Each rate is held against the data sheet limits of its own speed bin.

| Rate | Clock p-p (limit) | CA eye | Common CA window | DQ write | DQ read | Outlook |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| **DDR5-6400** | 808 mV (100) | 366 mV | +239 ps | 483 mV | 311 mV | Wide margin |
| **DDR5-7200** | 443 mV (100) | 367 mV | +181 ps | 425 mV | 253 mV | Wide margin |
| **DDR5-8000** | 200 mV (100) | 348 mV | +130 ps | 389 mV | 214 mV | Passes, depends on the DRAM package |
| **DDR5-8400** | 157 mV (100) | 345 mV | +113 ps | 376 mV | 190 mV | Highest passing rate, no margin left with crosstalk |
| **DDR5-8800** | 87 mV (100) | 323 mV | +98 ps | 347 mV | 186 mV | Clock too small, needs a clock driver (CUDIMM) |

![Signal levels against data rate](docs/images/si-oc-headroom.svg)

![CA window against data rate](docs/images/si-oc-timing.svg)

![Worst DQ read eye at DDR5-8400](docs/images/si-oc-eye-dq.svg)

Crosstalk is not part of these eyes. Near and far end added up and taken off at the peak on both sides, it is 141 mV at 1.35 V.
At DDR5-8000 that leaves 73 mV of the DQ read eye against a limit of 50 mV. At DDR5-8400 it leaves 49 mV against 47.5 mV, so
that rate has nothing to spare. The CA eye keeps 204 mV against 85 mV.

More voltage does not move this limit: at 1.40 V, the absolute maximum of the DRAM, the clock at the last DRAM grows from 87 to 91 mV at
DDR5-8800 and still misses its 100 mV. **Never set VDD or VDDQ above 1.40 V**, although the PMIC accepts 1.435 V.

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
