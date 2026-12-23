# DDR4 RDIMM 128 GB 2S4Rx4

> [!WARNING]
> **No warranty and no liability.** This design is provided "as is" and has not been built or measured. Use it, and the files in
> `fab/`, at your own risk. See the [full notice](../../README.md) and section 6 of the [licence](../../LICENSE).

Registered ECC module with 36 Micron MT40A8G4 DRAMs (32 Gb, four-high 3DS stack, x4) in two package ranks of four logic
ranks each, and one 4RCD0232K register. The data bus is 72 bits wide. The base rate is DDR4-3200 at 1.20 V, CL 26.

> [!CAUTION]
> **Simulated, not measured.** No module has been built. An earlier route of this board carried two wrong speed claims (DDR4-3600, then
> DDR4-2133). Files made before release `ddr4-rdimm-128gb-v1.0` must not be built.

| Result of the simulation, 2T commands, 1.20 V, crosstalk included | |
| --- | --- |
| Rates that meet every limit | **DDR4-2133, 2400, 2666, 2933 and 3200** |
| Command margin at DDR4-3200, after setup and hold | **58 ps on each side of the clock edge** |
| Overclock beyond DDR4-3200 | none claimed: at DDR4-3600 the command margin is 10 ps, about 30 ps are wanted |

The board has 14 copper layers, is fully routed and passes the KiCad checks without a single entry. Those checks do not cover signal
timing. Follow the [bring-up procedure](docs/bring-up.md) on a prototype.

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
| Terminations | 28.7 ohm, 1 %, to VTT per command/address net and side, 82 ohm per clock pair | at the end of each trunk |

There are no data buffers. The register drives one trunk to the left and one to the right of the card, nine positions of a
front and a back DRAM in all. At each position a command or address net has a short branch to both DRAMs. A replacement DRAM needs the same 78-ball x4 pinout, a single-load 3DS stack and the same body size.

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

Command margin on each side of the clock edge, worst DRAM and worst net, from the full copper of every net:

| 2T commands, 1.20 V | With crosstalk | Without | CA eye | Clock, peak to peak | DQ write / read eye |
| --- | ---: | ---: | ---: | ---: | ---: |
| DDR4-2133 | 164 ps | 171 ps | 565 mV | 1005 mV | 463 / 525 mV |
| DDR4-2400 | 124 ps | 142 ps | 518 mV | 1022 mV | 475 / 476 mV |
| DDR4-2666 | 98 ps | 114 ps | 507 mV | 822 mV | 447 / 496 mV |
| DDR4-2933 | 83 ps | 93 ps | 446 mV | 802 mV | 400 / 404 mV |
| DDR4-3200 | 58 ps | 72 ps | 484 mV | 797 mV | 337 / 336 mV |

At DDR4-3200 the margin stays between 53 and 60 ps when all terminations are off by up to 5 %. Limits: 180 mV for the command eye (200 mV
up to DDR4-2666), 360 mV for the clock (400 mV up to DDR4-2666), 140 mV for the data eyes. The supply copper is sized correctly: at 7.8 A the VDD plane loses 13 mV and VTT loses
27 mV with all 64 terminations at one level. See the [supply copper check](docs/power-dc.md) and the [power integrity review](docs/power-integrity.md).

![Command margin against data rate](docs/images/si-oc-timing.svg)

![Worst command eye at DDR4-3200](docs/images/si-jedec-eye-ca.svg)

![Worst read eye at DDR4-3200](docs/images/si-jedec-eye-dq.svg)

What a builder has to know:

- **2T commands and register settings:** use the 2T command rate, the strong output of the register (14 ohm) and an output delay per
  group. One command per clock does not work. Gear-down keeps 31 ps at DDR4-2933 and closes at DDR4-3200.
- **Data deskew:** the controller has to deskew every DQ bit. Inside a nibble, DQ and strobe differ by up to 101 ps.
- **Strobe pairs:** P and N of a strobe differ by up to 10.4 mm, about 70 ps, on DQS4, and by up to 7 mm on the others. The speed study
  does not include this. It lowers the strobe amplitude and takes part of the data margin on that byte.
- **Not in the margin:** clock jitter and the pin to pin skew of the register outputs. They come off the 58 ps.
- **Crosstalk:** In6 and In7 have no plane between them and 29 pairs of nets run over each other there for more than 3 mm. It is
  part of every margin above.
- **Return paths:** 4 stretches of inner track run for more than 1 mm over antipad gaps of a neighbouring plane. 605 of 981 layer
  changes between ground planes have no ground via within 1 mm, because the DRAM fields leave no room. That is a point for the
  EMC test of a prototype.
- **Clock pairs:** P and N have the same length within 5 mm per pair, up to 6.3 mm on a single hop, and run apart from each other
  between the DRAMs.
- **Assumptions:** register edge, host line and data pad values are listed in the [speed study](docs/overclocking.md).

[Crosstalk per net](docs/si-crosstalk.md) · [Fly-by eyes and clocks](docs/si-flyby.md) ·
[Supply impedance](docs/si-pdn.md) · [KiSI field solver screen](docs/si-report.md)

## Overclocking headroom

**None is claimed.** DDR4-3200 is the highest rate with a usable margin. At DDR4-3600 the command window stays open by only 10 ps on
each side, which the jitter of a real clock uses up. DDR4-4000 is closed. The voltage does not help: the register is specified for 1.14 to
1.26 V, and at 1.26 V the command margins are the same.

| Rate | Command margin, 1.20 V | Command margin, 1.26 V | DQ write / read eye, 1.20 V | Verdict |
| --- | ---: | ---: | ---: | --- |
| DDR4-3200 | 58 ps | 58 ps | 337 / 336 mV | usable |
| DDR4-3600 | 10 ps | 10 ps | 289 / 234 mV | too thin |
| DDR4-4000 | closed | closed | 259 / 140 mV | fails |

[Speed study with every eye and assumption](docs/overclocking.md) · [Command eye at DDR4-3600](docs/images/si-oc-eye-ca.svg)

## Manufacturing package

Outputs of the current route in [`fab/`](fab/), regenerated by `scripts/export_fab.py`:

- [Gerber and drill archive](fab/ddr4-rdimm-128gb-gerbers.zip) ([unpacked](fab/gerbers/)) · [Fabrication notes](fab/FAB-NOTES.txt)
- [Production BOM](fab/ddr4-rdimm-128gb-bom.csv) · [Placement list](fab/ddr4-rdimm-128gb-cpl.csv) · [KiCad centroid file](fab/ddr4-rdimm-128gb-pos.csv)
- [IPC-D-356 netlist](fab/ddr4-rdimm-128gb.d356) · [Plated drill map](fab/ddr4-rdimm-128gb-PTH-drl_map.pdf) · [Unplated drill map](fab/ddr4-rdimm-128gb-NPTH-drl_map.pdf)
- [Assembly top](fab/ddr4-rdimm-128gb-assembly-top.pdf) · [Assembly bottom](fab/ddr4-rdimm-128gb-assembly-bottom.pdf) · [Schematic](fab/ddr4-rdimm-128gb-schematic.pdf)

Before an order: fabricator approval of the 14-layer stackup and of the 0.15 mm drills, and a check of the outline against
the drawing of the target socket.
