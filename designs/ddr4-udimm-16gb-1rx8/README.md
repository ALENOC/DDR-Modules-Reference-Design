# DDR4 UDIMM 16 GB 1Rx8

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
| Worst CA eye height | 346 mV | 336 mV |
| Minimum CA eye width above the AC threshold | 0.68 UI | 0.66 UI |
| Minimum CA margin relative to the loaded clock edge | 209 ps | 152 ps |
| Minimum CK0 differential amplitude | 346 mV | 299 mV |

The worst modelled CA-to-CK0 skew is 54 ps, on A13 at U4, and intra-pair CK0 skew
stays within 1.4 ps across U1 to U9 (-21.6 ps at the far-end termination). Both speed
bins keep positive timing margin in the routed-board model. KiSI reports zero via
return-path warnings, 8/8 green DQS pairs (76 to 78 ohm differential, 0.0 to 1.0 ps
intra-pair skew, 26.6 to 32.1 dB return loss), 71/72 green DQ/DM lanes with zero red
results (sole yellow warning is DQ62 impedance at 46.8 ohm with green eye and return
loss), and worst crosstalk of 0.14 % NEXT / 0.05 % FEXT. The generic CA/CK profile
shows failures with its receiver termination model; the fly-by check represents the
actual far-end termination. Note that both checks are pre-production transmission-line
models without vendor IBIS models, jitter or crosstalk in the eye plots.

![Worst command/address eye at DDR4-3200](docs/images/si-eye-3200.svg)

See the [fly-by eye and timing plots](docs/si-flyby.md), the
[KiSI channel checks and DQS plot](docs/si-report.md) and the
[routing lengths](docs/routing-report.md). The design still requires
assembly and qualification on the intended platform.
