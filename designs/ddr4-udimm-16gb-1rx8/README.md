# DDR4 UDIMM 16 GB 1Rx8

This 288-contact unbuffered, non-ECC module uses eight 16 Gb x8 Micron MT40A2G8SA-062E:F devices for one 64-bit rank. The board targets the Gigabyte Z370P D3 validation setup, with one module tested first and four 16 GB modules as the eventual 64 GB configuration. Platform compatibility and achievable speed remain to be tested. [Micron part catalog](https://www.micron.com/products/memory/dram-components/ddr4-sdram/part-catalog), [Gigabyte motherboard specifications](https://www.gigabyte.com/Motherboard/Z370P-D3-rev-10/sp)

**Engineering draft.** The current routing, signal integrity, mechanics, assembly, and bring-up need validation before fabrication or use in a host.

## Status (rev 0.1)

- Schematic: ERC clean. Board: generated placement, fan-out and routing with the negotiated
  grid router in `scripts/route.py`; 11 fly-by segments and one strobe leg (listed in
  [routing-log.txt](docs/routing-log.txt)) are still open and need manual routing before
  fabrication. Routed tracks also split the VTT strip on F.Cu, which leaves two VTT
  connections open in [drc.rpt](docs/drc.rpt); the router now keeps that strip clear for the
  next run. DRC otherwise reports only dangling fan-out vias.
- Signal integrity ([report](docs/si-report.md)): DQ and DQS eyes above 0.8 UI in KiSI, DQS
  pairs at 86 to 95 ohm differential, crosstalk below 0.6 %; the fly-by command/address
  model passes the DDR4-2666 screen with capacitive DRAM inputs
  ([fly-by eyes](docs/si-flyby.md)). Length matching has not been done yet.

## Open or regenerate

Open [the KiCad project](hardware/ddr4_udimm_16gb_1rx8.kicad_pro). Keep the repository layout intact so the project resolves the shared libraries. The generator uses Python 3 with KiCad's `pcbnew` bindings and NumPy, plus the KiCad CLI. The export path also uses `zip`.

```sh
./scripts/build.sh
```

The build rewrites the generated schematic and PCB. Keep manual layout work in a separate copy or branch before regenerating. Check the reports under `docs/`. ERC covers the schematic, DRC reports board rules and connectivity, and the routing log records generator misses.

## Prototype preparation

- [Stackup, routing rules, and fabrication review](docs/stackup-and-rules.md)
- [Signal integrity report](docs/si-report.md) and [fly-by command/address eyes](docs/si-flyby.md)
- [SPD programming and readback](docs/spd-programming.md)
- [Hot-air BGA assembly](docs/assembly.md)
- [Mechanical checks and bring-up](docs/bring-up.md)
