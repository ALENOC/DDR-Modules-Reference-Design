# DDR4 UDIMM 16 GB 1Rx8

> [!WARNING]
> **No warranty and no liability.** This design is provided "as is" and has not been built or measured. Use it, and the files in
> `fab/`, at your own risk. See the [full notice](../../README.md) and section 6 of the [licence](../../LICENSE).

This 16 GB design uses a 288-contact, unbuffered non-ECC layout and
eight single-rank 16 Gb x8 DDR4 packages. Each group of four uses an
11.2 mm pitch and a maximum nominal body outline of 10.3 x 11 mm.
The FBGA-78 land pattern has a 0.8 mm ball pitch. The nominal gap between two 10.3 mm packages is 0.9 mm,
and the gap between the drawn courtyard lines is 0.4 mm. The KiCad
courtyard envelopes leave 0.31 mm between DRAMs and 0.28 mm from U9
to the closest termination courtyard.

The prototype plan targets the Gigabyte Z370P D3. Validate one 16 GB module
first, then two, then four for the 64 GB configuration. See the [bring-up
procedure](docs/bring-up.md).

## Board views

![Board with the reference DRAM fitted](docs/images/board-oblique.png)

The renders show the 7.5 x 11 mm Micron package used in the reference BOM.
The PCB courtyard accommodates the 10.3 x 11 mm alternate package.

[Front](docs/images/board-top.png) · [Back](docs/images/board-bottom.png) ·
[Inner signal layers](docs/images/board-inner-signal.png)

## DRAM fit

Use one verified part number across all eight sites. Check the package
drawing, solder-ball alloy, input loads and timing tables for that exact
order code.

| DRAM | Nominal body | Placement and operating limits |
| --- | --- | --- |
| Micron MT40A2G8SA-062E:F and MT40A2G8SA-062E IT:F | 7.5 x 11 mm | Fits. Commercial part remains the BOM reference |
| Alliance Memory AS4C2G8D4A-62BCN | 7.5 x 11 mm | Fits. Check refresh values and assembly process |
| SK hynix H5ANAG8NCJR-XNC | 8.0 x 11 mm | Fits. Confirm the 16 Gb refresh values |
| Intelligent Memory IMAG08D4GBBG-062 and IMAG08D4GBBG-062I | 10.3 x 11 mm | Fits. Verify the DDR4-3200 timing and SPD values for the chosen part |
| Intelligent Memory IMAG08D4GBBG-075 | 10.3 x 11 mm | Fits. Use DDR4-2666 with verified timings |
| Samsung, Nanya and CXMT candidates | Unverified | Requires a package drawing, pinout and AC timing data for the exact order code |
| ISSI IS43QR8K02S2A-083TBL and IS43QR8K02S2A-083TBLI | 10.0 x 14.0 mm | Incompatible with this PCB. Requires second-rank signals and uses a DDR4-2400 bin |

See the [DRAM comparison and datasheets](docs/dram-alternatives.md)
for part-specific sourcing and SPD information. Keep the 16 Gb refresh
recovery values unless the replacement's specifications call for larger
values or the manufacturer confirms a different setting.

## KiCad and regeneration

Open the [KiCad project](hardware/ddr4_udimm_16gb_1rx8.kicad_pro).
Keep the repository layout intact so KiCad resolves the shared libraries.
The [generator](scripts/design.py) defines the placement, schematic and
routing inputs.

Run `./scripts/build.sh` here with the KiCad CLI, Python 3, `pcbnew`, NumPy
and KiSI. The build regenerates the PCB, schematic, SPD images, reports and
board views. See [stackup](docs/stackup-and-rules.md),
[assembly](docs/assembly.md), [SPD programming](docs/spd-programming.md)
and [bring-up](docs/bring-up.md).

## Verification

KiCad ERC and DRC found zero errors, warnings, unconnected pads or
schematic-parity issues. The reference SPD images cover DDR4-2666 and
DDR4-3200. [ERC](docs/erc.rpt) · [DRC](docs/drc.rpt) · [BOM](docs/bom.csv)

| Routed-board simulation | DDR4-2666 | DDR4-3200 |
| --- | ---: | ---: |
| Worst CA eye height (lumped `1.2 pF` ref / IBIS Typ) | 346 mV / 423 mV | 336 mV / 399 mV |
| Minimum CA eye width above the AC threshold | 0.77 UI | 0.66 UI |
| Minimum CA margin relative to the loaded clock edge | 246 ps | 158 ps |
| Minimum CK0 differential amplitude | 348 mV | 301 mV |

The worst modelled CA-to-CK0 skew is 48 ps, on A13 at U4, and intra-pair CK0 skew
stays within 0.5 ps across U1 to U9 (-2.0 ps at the far-end termination). Both speed
bins keep positive timing margin in the routed-board model; total fly-by length
(`244 to 257 mm` across terminated CA/CK0 nets) is bounded by the JEDEC 288-pin
right-side contact positions and the 11.2 mm DRAM pitch required for 10.3 x 11 mm
packages. KiSI reports zero via return-path warnings, 8/8 green DQS pairs (76 to 78
ohm differential, 0.0 to 1.0 ps intra-pair skew, 26.6 to 32.1 dB return loss),
72/72 green DQ/DM lanes (36.4 to 43.8 ohm, zero yellow/red, intra-byte length
spread matched to 0.24 to 1.70 mm), and worst crosstalk of 14 % NEXT / 5 %
FEXT (command/address nets, 35 ps edge, all neighbours summed). The generic CA/CK profile shows failures with its receiver termination model;
the fly-by check represents the actual far-end termination. PDN screening passes
`100 kHz–100 MHz` targets (`13.5 mOhm` peak on `VDD` vs `50 mOhm`, `60.1 mOhm` peak
on `VTT` vs `85 mOhm`), and IBIS/corner screening passes DDR4-2666 and DDR4-3200
across Alliance Memory `AS4C2G8D4A-62BCN` (direct IBIS 5.0), Micron Rev. F, SK hynix,
and Intelligent Memory capacitance bounds. All checks remain pre-production
simulation models (without jitter or crosstalk in the eye plots) and require
fabricator stackup approval plus motherboard qualification.

![Worst command/address eye at DDR4-3200](docs/images/si-eye-3200.svg)

See the [fly-by eye and timing plots](docs/si-flyby.md), the
[KiSI channel checks and DQS plot](docs/si-report.md), the
[IBIS and multi-vendor DRAM screening](docs/si-ibis.md), the
[PDN impedance profile](docs/si-pdn.md), the
[overclocking headroom analysis](docs/overclocking.md), and the
[routing lengths](docs/routing-report.md). The design still requires
assembly and qualification on the intended platform.

## Overclocking headroom

The eyes below leave out crosstalk. Taking the 14 % peak off a command/address eye on both sides costs about 180 mV at
`1.20 V` and 200 mV at `1.35 V`. At `1.35 V` the IBIS eyes up to DDR4-4400 then stay only just above the 180 mV screen. At
`1.20 V` that holds for DDR4-3200, while the rates above it and the conservative `1.45 pF` eyes fall below.

Simulated PCB channel headroom above JEDEC DDR4-3200 (`AS4C2G8D4A-62BCN` IBIS 5.0 / Micron Rev. F
package + die corner, plus `1.45 pF` conservative lumped check; `2 x AC90 = 180 mV` screen):

| Target speed | CA IBIS `1.35 V` (FR-4) | CA IBIS `1.35 V` (Low-Loss) | `CK0` diff `1.35 V` | `DQ` Write `1.35 V` | `1T` / `2T` margin | Outlook (1DPC) |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| **DDR4-3600** | 406 mV (`0.73 UI`) | 416 mV (`0.73 UI`) | 385 mV | 578 mV (`0.82 UI`) | +154 / +432 ps | Sweet spot (`1T` or `2T`/GDM) |
| **DDR4-3800** | 412 mV (`0.71 UI`) | 422 mV (`0.71 UI`) | 359 mV | 576 mV (`0.81 UI`) | +140 / +403 ps | Sweet spot (`1T` or `2T`/GDM) |
| **DDR4-4000** | 410 mV (`0.70 UI`) | 421 mV (`0.70 UI`) | 353 mV | 574 mV (`0.80 UI`) | +127 / +377 ps | High OC (`2T`/GDM recommended) |
| **DDR4-4266** | 408 mV (`0.68 UI`) | 411 mV (`0.68 UI`) | 342 mV | 565 mV (`0.79 UI`) | +113 / +347 ps | Limit zone (low-loss PCB helps) |
| **DDR4-4400** | 385 mV (`0.67 UI`) | 390 mV (`0.67 UI`) | 318 mV | 563 mV (`0.78 UI`) | +104 / +331 ps | Limit zone (low-loss + `2T`) |

![Overclocking headroom sweep](docs/images/si-oc-headroom.svg)

![Worst-case DDR4-4000 CA eye at 1.35 V](docs/images/si-oc-eye-4000.svg)

See [docs/overclocking.md](docs/overclocking.md) for the full sweep (`1.20 V` vs `1.35 V`,
standard FR-4 vs low-loss laminate), the `1T` vs `2T`/GDM timing margin plot, and BIOS/hardware
notes (`>= 6.3 V / 10 V` MLCCs, cooling, 1DPC vs 2DPC).

## Manufacturing package

Production-ready fabrication and SMT assembly outputs live in [`fab/`](fab/)
(regenerated via `./scripts/build.sh fab` or `python3 scripts/export_fab.py`):

- [Production guide and PCB ordering checklist](fab/README.md) · [Fabrication notes](fab/FAB-NOTES.txt)
- [JLCPCB-ready RS-274X Gerber + Excellon ZIP](fab/ddr4_udimm_16gb_1rx8-jlcpcb-gerbers.zip) · [Upload-ready 8-layer Gerber + Excellon drill archive](fab/ddr4_udimm_16gb_1rx8-gerbers.zip) ([unpacked Gerbers](fab/gerbers/))
- [JLCPCB SMT BOM](fab/ddr4_udimm_16gb_1rx8-bom-jlcpcb.csv) · [Turn-key SMT CPL (JLCPCB format)](fab/ddr4_udimm_16gb_1rx8-cpl-jlcpcb.csv) · [Production BOM](fab/ddr4_udimm_16gb_1rx8-bom.csv) · [KiCad Centroid CSV](fab/ddr4_udimm_16gb_1rx8-pos.csv)
- [IPC-D-356 electrical test netlist](fab/ddr4_udimm_16gb_1rx8.d356) · [Drill report](fab/ddr4_udimm_16gb_1rx8-drill-report.txt) · [PTH drill map](fab/ddr4_udimm_16gb_1rx8-PTH-drill-map.pdf) · [NPTH drill map](fab/ddr4_udimm_16gb_1rx8-NPTH-drill-map.pdf)
- [Assembly drawing Top PDF](fab/ddr4_udimm_16gb_1rx8-assembly-top.pdf) · [Assembly drawing Bottom PDF](fab/ddr4_udimm_16gb_1rx8-assembly-bottom.pdf) · [Schematic PDF](fab/ddr4_udimm_16gb_1rx8-schematic.pdf)
- **2-Up Production Panel (`151.35 × 71.50 mm` H-frame, 30° gold-finger bevel compatible):**
  - [Panel JLCPCB RS-274X Gerber + Excellon ZIP](fab/panel/ddr4_udimm_16gb_1rx8-panel-jlcpcb-gerbers.zip) · [Panel General Gerber ZIP](fab/panel/ddr4_udimm_16gb_1rx8-panel-gerbers.zip)
  - [Panel JLCPCB SMT BOM](fab/panel/ddr4_udimm_16gb_1rx8-panel-bom-jlcpcb.csv) · [Panel JLCPCB SMT CPL](fab/panel/ddr4_udimm_16gb_1rx8-panel-cpl-jlcpcb.csv) · [Panel notes](fab/panel/PANEL-NOTES.txt) · [Panel KiCad PCB](hardware/ddr4_udimm_16gb_1rx8_panel.kicad_pcb)

![2-up DDR4 UDIMM production panel](fab/panel/panel-preview.png)
