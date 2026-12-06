# DDR4 UDIMM 16 GB 1Rx8, wide-pitch PCB

The primary 16 GB design uses a 288-contact, unbuffered non-ECC layout and
eight single-rank 16 Gb x8 DDR4 packages. It increases the pitch within each
group of four from 9.3 to 11.2 mm and uses a 10.3 x 11 mm maximum nominal
body outline. The FBGA-78 land pattern and 0.8 mm ball pitch are shared with
the original board. The nominal gap between two 10.3 mm packages is 0.9 mm,
and the gap between the drawn courtyard lines is 0.4 mm. The KiCad
courtyard envelopes leave 0.31 mm between DRAMs and 0.28 mm from U9
to the closest termination courtyard.

## Board views

![Wide-pitch board with the reference DRAM fitted](docs/images/board-oblique.png)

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

See the [DRAM comparison and datasheets](../ddr4-udimm-16gb-1rx8/docs/dram-alternatives.md)
for part-specific sourcing and SPD information. Keep the 16 Gb refresh
recovery values unless the replacement's specifications call for larger
values or the manufacturer confirms a different setting.

## KiCad and regeneration

Open the [KiCad project](hardware/ddr4_udimm_16gb_1rx8_wide.kicad_pro).
The original design and this variant share the
[generator](../ddr4-udimm-16gb-1rx8/scripts/design.py). The wider footprint
uses the original pad geometry with a larger fabrication outline and
courtyard. Select the stencil and reflow process for the chosen package.

Run `./scripts/build.sh` here with the original project's toolchain,
including KiSI. It rebuilds the variant's PCB, schematic, SPD images,
routing, checks and simulation reports. See the original design for
[stackup](../ddr4-udimm-16gb-1rx8/docs/stackup-and-rules.md),
[assembly](../ddr4-udimm-16gb-1rx8/docs/assembly.md) and
[bring-up](../ddr4-udimm-16gb-1rx8/docs/bring-up.md).

## Verification

KiCad ERC and DRC found zero errors, warnings, unconnected pads or
schematic-parity issues. The 78 copper, paste and mask lands use the
same geometry as the narrow board. Both generated reference SPD images
match the original board byte for byte.

| Routed-board simulation | DDR4-2666 | DDR4-3200 |
| --- | ---: | ---: |
| Worst CA eye height | 355 mV | 341 mV |
| Minimum CA eye width above the AC threshold | 0.68 UI | 0.66 UI |
| Minimum CA margin relative to the loaded clock edge | 209 ps | 159 ps |
| Minimum CK0 differential amplitude | 353 mV | 278 mV |

The worst modelled CA-to-CK0 skew is 60 ps, on A13 at U4. This is
larger than the narrow board's 9 ps. Both speed bins keep positive
timing margin in the routed-board model. KiSI reports zero red DQ, DM or
DQS results and 1.1 ps maximum intra-pair DQS skew. The generic CA/CK
profile shows failures with its receiver termination model. The fly-by
check represents the actual far-end termination.

See the [fly-by eye and timing
report](docs/si-flyby.md), the [KiSI channel checks](docs/si-report.md) and
the [routing lengths](docs/routing-report.md). The design still requires
assembly and qualification on the intended platform.
