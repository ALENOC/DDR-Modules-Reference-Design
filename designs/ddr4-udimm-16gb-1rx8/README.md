# DDR4 UDIMM 16 GB 1Rx8

This is the original 9.3 mm pitch design. The [wide-pitch PCB](../ddr4-udimm-16gb-1rx8-wide/) is the primary 16 GB design.

This 288-contact unbuffered, non-ECC module uses eight 16 Gb x8 Micron MT40A2G8SA-062E:F devices for one 64-bit rank. The board targets the Gigabyte Z370P D3 validation setup, with one module tested first and four 16 GB modules as the eventual 64 GB configuration. Platform compatibility and achievable speed remain to be tested. 16 Gb x8 parts of other vendors are compared in [DRAM alternatives](docs/dram-alternatives.md). [Micron part catalog](https://www.micron.com/products/memory/dram-components/ddr4-sdram/part-catalog), [Gigabyte motherboard specifications](https://www.gigabyte.com/Motherboard/Z370P-D3-rev-10/sp)

**Engineering draft.** The current routing, signal integrity, mechanics, assembly, and bring-up need validation before fabrication or use in a host.

![Oblique 3D render of the module, DRAM side](docs/images/board-oblique.png)

## Board

KiCad 3D renders of the current board. The DRAMs sit on the front in two groups of four
(U1 to U4 and U6 to U9), with the command/address terminations at the right end. The back
carries the decoupling capacitors, the SPD EEPROM (U5) and much of the data routing.

| Front | Back |
| --- | --- |
| ![Front](docs/images/board-top.png) | ![Back](docs/images/board-bottom.png) |

Inner signal layers In2, In4 and In5: the command/address fly-by from the contacts through
the eight DRAMs to the terminations, with the tuned lead-ins in the middle of the board.

![Inner signal layers In2, In4 and In5](docs/images/board-inner-signal.png)

`scripts/render_images.sh` regenerates these images (the build runs it).

## Signal integrity

Worst command/address eye at DDR4-3200 (fly-by model, capacitive DRAM inputs) and the loaded
command/address to CK0 skew at every DRAM. Method, results and open points are in the
[signal integrity report](docs/signal-integrity.md).

| Worst CA eye, DDR4-3200 | CA to CK0 skew, loaded |
| --- | --- |
| ![Worst CA eye at DDR4-3200](docs/images/si-eye-3200.svg) | ![Loaded CA to CK0 skew](docs/images/si-ca-skew.svg) |

## Status (rev 0.1)

- Schematic: ERC clean. The unused CK1 pair is terminated with 75 ohm across J1.218/219
  (R37), as on single rank reference modules.
- Board: eight layers (three stripline signal layers between ground and VDD planes, see
  [stackup](docs/stackup-and-rules.md)). KiCad reports zero DRC violations, unconnected items
  and schematic parity differences. No square corners remain on any net. The layout has no
  front or back silkscreen. See [routing closure](docs/routing-closure.md) and
  [DRC](docs/drc.rpt).
- Command/address bus: rebuilt as a matched fly-by. Every hop between neighbouring DRAMs is
  the same copper on one stripline layer per net. Hops are matched in loaded delay: the
  clock hop on In2 is 11.29 mm, the In4 and In5 hops are 0.968 of it because those
  striplines have a higher impedance. The contact to U1 lead-ins centre the CA to CK0 skew
  with the DRAM loading over U1 to U9. All 30 fly-by nets are clean chains with no stubs.
  VPP and VREFCA are trees routed around the bus.
- Signal integrity: the fly-by model passes at DDR4-2666 (narrowest eye 303 mV, 0.67 UI) and
  DDR4-3200 (288 mV, 0.62 UI) with capacitive DRAM inputs; the CK0 pair passes at both rates.
  With loading, the largest CA to CK0 arrival skew is +9 ps (BG0 at U9, 254 ps margin, the
  smallest margin of any net is 247 ps); the lead-ins are tuned against the same model.
  KiSI has no red data or strobe lanes; its command/address and clock rows assume a 39 ohm
  receiver at every DRAM and do not apply to DDR4 command/address. The two legs of every DQS pair
  are matched (0.1 to 1.5 ps in the KiSI lane check, down from 12 to 17 ps). See the
  [signal integrity report](docs/signal-integrity.md), with the [fly-by eyes](docs/si-flyby.md)
  and the [KiSI tables](docs/si-report.md).

## Open or regenerate

Open [the KiCad project](hardware/ddr4_udimm_16gb_1rx8.kicad_pro). Keep the repository layout intact so the project resolves the shared libraries. The generator uses Python 3 with KiCad's `pcbnew` bindings and NumPy, plus the KiCad CLI. The export path also uses `zip`.

```sh
./scripts/build.sh
```

The build rewrites the generated schematic and PCB. Keep manual layout work in a separate copy or branch before regenerating. Check the reports under `docs/`. ERC covers the schematic, DRC reports board rules and connectivity, and the routing log records the router's misses and the outcome of the command/address rebuild that replaces them. A full build takes about 25 minutes.

## Prototype preparation

- [Stackup, routing rules, and fabrication review](docs/stackup-and-rules.md)
- [Signal integrity report](docs/signal-integrity.md), with the [KiSI tables](docs/si-report.md)
  and the [fly-by command/address eyes](docs/si-flyby.md)
- [DRAM alternatives](docs/dram-alternatives.md): 16 Gb x8 part comparison, package fit,
  speed bins and datasheet links
- [Wide-pitch PCB variant](../ddr4-udimm-16gb-1rx8-wide/): 11.2 mm spacing for FBGA-78
  bodies up to 10.3 x 11 mm
- [SPD programming and readback](docs/spd-programming.md)
- [Hot-air BGA assembly](docs/assembly.md)
- [Mechanical checks and bring-up](docs/bring-up.md)
