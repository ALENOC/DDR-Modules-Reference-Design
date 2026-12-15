# DDR5 UDIMM 64 GB 2Rx8

This engineering draft uses sixteen SK hynix H5CG58MGBDX051 32 Gb x8 devices in two ranks. The two 32-bit subchannels have separate clocks, chip selects, and command/address nets. The datapath is non-ECC and the target memory rate is DDR5-5600. The draft uses a Richtek RTQ5132 PMIC and Renesas SPD5118 hub.

## KiCad and regeneration

Open [the KiCad project](hardware/ddr5_udimm_64gb_2rx8.kicad_pro). From this directory, run `./scripts/build.sh` with KiCad 10, Python with the `pcbnew` bindings and NumPy, and a C compiler for the routing engine. This regenerates the schematic, board, and verification reports. It overwrites manual edits to the generated layout.

- [Electrical and mechanical references](docs/design-notes.md)
- [Routing log](docs/routing-log.txt)
- [KiCad DRC](docs/drc.rpt) and [ERC](docs/erc.rpt)
- [Preliminary signal integrity](docs/signal-integrity.md)

The PCB has FBGA escape routes, initial signal routes, GND reference planes, and VDD and VDDQ planes. The repair pass (`scripts/repair_routes.py`, chained in `build.sh`) closes the opens the first routing pass leaves: DRC is now 30 unconnected pads (was 99), 0 dangling tracks, 0 clearance or parity issues, ERC 0/0. The surgery stage soft-routes through the cheapest disruption (zero-rip corridors first), rips up the few foreign items it crosses, hard-routes the blocked net, and rewires the ripped items around the new copper; a candidate is kept only when a fresh KiCad DRC run shows no regression in opens, dangling tracks, or clearance, so the board never gets worse. CA8_B, CK0_B_N, and part of VIO_1V0 closed this way, plus direct links on ALERT_N, CS1_B_N, and VDDQ. The remaining opens are the CA5_A/CA5_B/CA7_B gaps between the DRAM escape rings, CK1_A_P/CK1_A_N/CK1_B_N, CS1_B_N, ALERT_N, HSA/HSDA walled in at the card-edge pin row, and the PMIC-rail links VIO_1V0/VIN_BULK/VDDSPD/VDDQ/VPP; 51 escape vias remain flagged dangling (electrically needed, kept). Pair coupling, length matching, SPD programming, and PMIC configuration verification are still pending. Fabrication and host testing require those steps and review of the final board.
