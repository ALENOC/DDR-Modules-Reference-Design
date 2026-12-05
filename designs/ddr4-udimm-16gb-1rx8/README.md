# DDR4 UDIMM 16 GB 1Rx8

This 288-contact unbuffered, non-ECC module uses eight 16 Gb x8 Micron MT40A2G8SA-062E:F devices for one 64-bit rank. The board targets the Gigabyte Z370P D3 validation setup, with one module tested first and four 16 GB modules as the eventual 64 GB configuration. Platform compatibility and achievable speed remain to be tested. [Micron part catalog](https://www.micron.com/products/memory/dram-components/ddr4-sdram/part-catalog), [Gigabyte motherboard specifications](https://www.gigabyte.com/Motherboard/Z370P-D3-rev-10/sp)

**Engineering draft.** The current routing, signal integrity, mechanics, assembly, and bring-up need validation before fabrication or use in a host.

## Status (rev 0.1)

- Schematic: ERC clean. The unused CK1 pair is terminated with 75 ohm across J1.218/219
  (R37), as on single rank reference modules.
- Board: all eight previously open connections are closed. KiCad reports zero DRC violations,
  unconnected items and schematic parity differences. The layout has no front or back
  silkscreen. Track cleanup consolidated 1,201 segments and removed 14 unused vias.
  See [routing closure](docs/routing-closure.md) and [DRC](docs/drc.rpt).
- Fly-by topology: the closure repairs give continuity, but five command/address nets are
  no longer clean fly-by chains. `scripts/flyby_sections.py` follows the copper of every
  fly-by net from the contact through each DRAM fan-out via to the termination and finds
  DRAMs that hang on a stub: A2 at U3 (10.7 mm), A6 at U6 (11.0 mm) and U1 (5.6 mm), A12 at
  U3 (7.7 mm). A4 has no path from U2 to U3 that avoids the other DRAM vias, and the A2 and
  A14_WE_N repairs take long detours (the A2 hop from U3 to U4 is 67.6 mm). BA0 (2.9 mm at
  U3), RESET_N and ALERT_N carry short stubs from the first routing pass. These repairs have
  to be redone so that they join only at the fan-out vias.
- Signal integrity: fails. With capacitive DRAM inputs the narrowest command/address eye at
  DDR4-2666 is 0.28 UI wide (A2), against the 0.5 UI screen; A12 and A6 are below 0.4 UI.
  The CA to CK0 arrival check in [fly-by eyes](docs/si-flyby.md) puts the CK0 edge outside
  the CA eye on A2, A12 and A14_WE_N (repairs) and on A9 and BA1 (first routing pass, no
  length matching), with A6 (+1 ps) and A16_RAS_N (+19 ps) at the edge. The CK0 pair passes
  (380 mV, 0.63 of the half period at 2666). The earlier DDR4-2666 pass covered only the
  nets that the first routing pass had closed and is withdrawn. Repairing the stubs and
  matching command/address lengths to CK0 are both needed before fabrication.

## Open or regenerate

Open [the KiCad project](hardware/ddr4_udimm_16gb_1rx8.kicad_pro). Keep the repository layout intact so the project resolves the shared libraries. The generator uses Python 3 with KiCad's `pcbnew` bindings and NumPy, plus the KiCad CLI. The export path also uses `zip`.

```sh
./scripts/build.sh
```

The build rewrites the generated schematic and PCB. Keep manual layout work in a separate copy or branch before regenerating. Check the reports under `docs/`. ERC covers the schematic, DRC reports board rules and connectivity, and the routing log records generator misses before the reference-board repairs.

## Prototype preparation

- [Stackup, routing rules, and fabrication review](docs/stackup-and-rules.md)
- [Signal integrity report](docs/si-report.md) and [fly-by command/address eyes](docs/si-flyby.md)
- [SPD programming and readback](docs/spd-programming.md)
- [Hot-air BGA assembly](docs/assembly.md)
- [Mechanical checks and bring-up](docs/bring-up.md)
