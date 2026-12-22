# DDR4 RDIMM 128 GB 2S4Rx4

> [!WARNING]
> **No warranty and no liability.** This design is provided "as is" and has not been built or measured. Use it, and the files in
> `fab/`, at your own risk. See the [full notice](../../README.md) and section 6 of the [licence](../../LICENSE).

Registered ECC module with 36 Micron MT40A8G4 DRAMs (32 Gb, four-high 3DS stack, x4) in two package ranks of four logic
ranks each, and one 4RCD0232K register. The data bus is 72 bits wide. The base rate is DDR4-3200 at 1.20 V, CL 26.

> [!CAUTION]
> **Do not build this board. No data rate has a safe command margin.** Two earlier claims of this page were wrong and are withdrawn:
> first that every rate up to DDR4-3600 passes, then that DDR4-2133 has a margin of 90 ps. The second one came from a model that
> did not read the via and the copper branch of each DRAM from the board. Solved on the full copper, DDR4-2133 keeps 11 ps and every
> rate from DDR4-2400 up is closed. Ten nets also hold small closed rings of copper. The command nets are being routed again.

The board has 14 copper layers, is fully routed and passes the KiCad checks without a single entry. Those checks do not cover signal
timing. No module has been built: every signal figure comes from simulation. See the [bring-up procedure](docs/bring-up.md).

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

| 2T commands at 1.20 V, full copper of every net | Command margin after setup and hold | Without crosstalk |
| --- | ---: | ---: |
| DDR4-2133 | 11 ps, about 30 ps wanted for jitter and skew | 139 ps |
| DDR4-2400, 2666, 2933 and 3200 | closed | closed |

The clock and data results stand: 812 mV clock amplitude (limit 360 mV) and 324 / 208 mV write and read eyes (limit 140 mV) at
DDR4-3200. The supply copper is sized correctly: at 7.8 A the VDD plane loses 13 mV, and no via or track runs above 75 % of its 10 kelvin
current. See the [supply copper check](docs/power-dc.md) and the [power integrity review](docs/power-integrity.md).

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

None, and the voltage cannot be raised either: the register is specified for 1.14 to 1.26 V. The figures, charts and reports in `docs/` that show command margins for this board were made with the old model and are
withdrawn: [overclocking.md](docs/overclocking.md), [si-flyby.md](docs/si-flyby.md) and the charts in them. They are replaced when the
new route is finished.

The cause is the topology. On 14 of the 24 address and command nets the track runs through the front and the back DRAM of each position in series,
so these nets arrive much later than the others. In a study with ideal tracks and without crosstalk, a short branch to each side of the card
instead gives about 290 ps at DDR4-3200, against 125 ps for the present order. That is the plan for the new route, not a result.

## Manufacturing package

Outputs of the current route in [`fab/`](fab/), for review only, regenerated by `scripts/export_fab.py`:

- [Gerber and drill archive](fab/ddr4-rdimm-128gb-gerbers.zip) ([unpacked](fab/gerbers/)) · [Fabrication notes](fab/FAB-NOTES.txt)
- [Production BOM](fab/ddr4-rdimm-128gb-bom.csv) · [Placement list](fab/ddr4-rdimm-128gb-cpl.csv) · [KiCad centroid file](fab/ddr4-rdimm-128gb-pos.csv)
- [IPC-D-356 netlist](fab/ddr4-rdimm-128gb.d356) · [Plated drill map](fab/ddr4-rdimm-128gb-PTH-drl_map.pdf) · [Unplated drill map](fab/ddr4-rdimm-128gb-NPTH-drl_map.pdf)
- [Assembly top](fab/ddr4-rdimm-128gb-assembly-top.pdf) · [Assembly bottom](fab/ddr4-rdimm-128gb-assembly-bottom.pdf) · [Schematic](fab/ddr4-rdimm-128gb-schematic.pdf)

Before an order: fabricator approval of the 14-layer stackup and of the 0.15 mm drills, and a check of the outline against
the drawing of the target socket.
