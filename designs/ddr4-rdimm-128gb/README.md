# DDR4 RDIMM 128 GB 2S4Rx4

> [!WARNING]
> **No warranty and no liability.** This design is provided "as is" and has not been built or measured. Use it, and the files in
> `fab/`, at your own risk. See the [full notice](../../README.md) and section 6 of the [licence](../../LICENSE).

Registered ECC module with 36 Micron MT40A8G4 DRAMs (32 Gb, four-high 3DS stack, x4) in two package ranks of four logic
ranks each, and one 4RCD0232K register. The data bus is 72 bits wide. The base rate is DDR4-3200 at 1.20 V, CL 26.

> **Correction.** An earlier revision of this page claimed that every rate up to DDR4-3600 passes in simulation. That was wrong.
> Tracks that lay on top of each other were counted as a way in and a way out of a DRAM, although such copper is one stub.
> The figures below come from the cleaned copper. They show a safe margin at DDR4-2133 only.

The board has 14 copper layers, is fully routed and passes the KiCad checks without a single entry. **It is not ready to build**
for its rated speed: at DDR4-3200 the command margin is too small to cover clock jitter, and DDR4-2666 and DDR4-2933 fail. No
module has been built: every signal figure below comes from simulation of the routed copper. See the [bring-up procedure](docs/bring-up.md).

## Board views

![Routed DDR4 RDIMM](docs/images/board-oblique.png)

[Front](docs/images/board-top.png) · [Back](docs/images/board-bottom.png) ·
[Six inner signal layers](docs/images/board-inner-signal.png)

## Main parts

| Part | Reference | Notes |
| --- | --- | --- |
| DRAM | U16 to U51, Micron MT40A8G4, speed grade -3S2 | 32 Gb 4H 3DS x4, 78 balls, 8 x 12 mm. 18 per side, rank 1 on the back with address mirroring |
| Register | U1, 4RCD0232K | DDR4RCD02, 253 balls, 0.5 x 0.65 mm pitch, ball map from JESD82-31A.01 |
| SPD | U15, Microchip 34AA04 | 512 bytes, [image and fields](docs/spd-programming.md) |
| Terminations | 39 ohm to VTT per command/address net and side, 82 ohm per clock pair | at the end of each fly-by chain |

There are no data buffers. The register drives one fly-by chain to the left and one to the right of the card, nine columns
of DRAMs in all. A replacement DRAM needs the same 78-ball x4 pinout, a single-load 3DS stack and the same body size.

## KiCad and reports

Open the [KiCad project](hardware/ddr4-rdimm-128gb.kicad_pro) and keep the repository layout, so KiCad finds the shared
libraries. `./scripts/reports.sh` regenerates every report, figure and fabrication file from the board.

The board file is the source of the routing. `build.sh` can place and route the module again from the scripts, but the
result lacks the optimisation passes described in [the routing flow](docs/routing-flow.md), so it asks for `REROUTE=1` first.

See [stackup and rules](docs/stackup-and-rules.md), [assembly](docs/assembly.md),
[SPD programming](docs/spd-programming.md) and [bring-up](docs/bring-up.md).

## Verification

KiCad DRC and ERC: 0 errors, 0 warnings, 0 unconnected pads, 0 schematic parity issues, with the custom rules active.
[DRC](docs/drc.rpt) · [ERC](docs/erc.rpt) · [BOM](docs/bom.csv) · [Routed lengths](docs/routing-report.md)

| Simulation at DDR4-3200, 1.20 V, 2T commands | Result | Limit |
| --- | ---: | ---: |
| Margin on each side of the clock edge, after tIS and tIH, all 36 DRAMs | 12 ps | 0 ps, about 30 ps wanted for jitter and skew |
| Worst command/address eye | 363 mV | 180 mV |
| Smallest clock amplitude, differential peak to peak | 886 mV | 360 mV |
| Worst DQ write / read eye | 324 / 208 mV | 140 mV |
| VDD impedance up to 100 MHz | 10.5 mOhm | 16.6 mOhm |

The eyes and margins include the crosstalk of all neighbouring nets, on the same layer and on the facing layer.

![Worst command/address eye at DDR4-3200](docs/images/si-jedec-eye-ca.svg)

![Worst DQ read eye at DDR4-3200](docs/images/si-jedec-eye-dq.svg)

What a builder has to know:

- **2T commands:** the module needs the 2T command rate with the output delays of the register set per group. Gear-down mode
  does not pass at any rate, and one command per clock was not evaluated with crosstalk.
- **Data deskew:** the controller has to deskew every DQ bit. Inside a nibble, DQ and strobe copper differ by up to 159 ps.
- **Not in the margin:** clock jitter and the pin to pin skew of the register outputs.
- **Return paths:** 2 short stretches of inner track run over antipad gaps of a neighbouring plane. 514 of 866 layer
  changes between ground planes have no ground via within 1 mm, because the DRAM fields leave no room. That is a point for
  the EMC test of a prototype.
- **Clock pairs:** P and N have the same length within 4 mm per pair, but run apart from each other between the DRAMs.
- **Assumptions:** register edge, host line and data pad values are listed in the [speed study](docs/overclocking.md).

[Crosstalk per net](docs/si-crosstalk.md) · [Fly-by eyes and clocks](docs/si-flyby.md) ·
[Supply impedance](docs/si-pdn.md) · [KiSI field solver screen](docs/si-report.md)

## Overclocking headroom

Not usable on this route: only DDR4-2133 has a margin worth the name. The table shows the command margin after setup and hold, the
clock amplitude and the write and read eyes at the worst DRAM, with crosstalk.

| Rate, 2T, 1.20 V | Command margin | Same at 1.35 V | Worst CA eye (limit) | Clock p-p (limit) | DQ write / read (140 mV) | Outlook |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| **DDR4-2133** | +/- 90 ps | +/- 108 ps | 488 mV (200) | 1077 mV (400) | 452 / 463 mV | Works with margin in simulation |
| **DDR4-2400** | +/- 28 ps | +/- 56 ps | 439 mV (200) | 1063 mV (400) | 372 / 429 mV | Thin |
| **DDR4-2666** | closed | closed | 424 mV (200) | 1065 mV (400) | 359 / 299 mV | Command window closed |
| **DDR4-2933** | closed | closed | 424 mV (180) | 1018 mV (360) | 328 / 272 mV | Command window closed |
| **DDR4-3200** | +/- 12 ps | +/- 50 ps | 363 mV (180) | 886 mV (360) | 324 / 208 mV | Passes on paper, no room for jitter: not to be relied on |
| **DDR4-3600** | closed | closed | 215 mV (180) | 561 mV (360) | 324 / 179 mV | Command window closed |
| **DDR4-4000** | closed | closed | 258 mV (180) | 525 mV (360) | 206 / 140 mV | Command window closed |

![Command margin against data rate](docs/images/si-oc-timing.svg)

![Signal levels against data rate](docs/images/si-oc-headroom.svg)

![Worst command/address eye at DDR4-3600](docs/images/si-oc-eye-ca.svg)

The fastest 128 GB DDR4 RDIMMs found on sale are rated DDR4-3200, for example the
[Samsung M393AAG40M32-CAE](https://ampinc.store/product/samsung-m393aag40m32-cae-128gb-ddr4-3200-rdimm/). This route does not reach
that level with a safe margin. What limits it are branches of up to 7 mm at some DRAMs of a few nets (QA_PAR, QA_A17, QB_A14,
QB_C1) and the spread of the arrival times. Those nets have to be routed again.

All rates, both voltages and the method are in [docs/overclocking.md](docs/overclocking.md).

## Manufacturing package

Outputs of the current route in [`fab/`](fab/), for review only, regenerated by `scripts/export_fab.py`:

- [Gerber and drill archive](fab/ddr4-rdimm-128gb-gerbers.zip) ([unpacked](fab/gerbers/)) · [Fabrication notes](fab/FAB-NOTES.txt)
- [Production BOM](fab/ddr4-rdimm-128gb-bom.csv) · [Placement list](fab/ddr4-rdimm-128gb-cpl.csv) · [KiCad centroid file](fab/ddr4-rdimm-128gb-pos.csv)
- [IPC-D-356 netlist](fab/ddr4-rdimm-128gb.d356) · [Plated drill map](fab/ddr4-rdimm-128gb-PTH-drl_map.pdf) · [Unplated drill map](fab/ddr4-rdimm-128gb-NPTH-drl_map.pdf)
- [Assembly top](fab/ddr4-rdimm-128gb-assembly-top.pdf) · [Assembly bottom](fab/ddr4-rdimm-128gb-assembly-bottom.pdf) · [Schematic](fab/ddr4-rdimm-128gb-schematic.pdf)

Before an order: fabricator approval of the 14-layer stackup and of the 0.15 mm drills, and a check of the outline against
the drawing of the target socket.
