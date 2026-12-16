# DDR5 UDIMM 64 GB 2Rx8

This engineering draft uses sixteen SK hynix H5CG58MGBDX051 32 Gb x8 devices in two ranks. The two 32-bit subchannels have separate clocks, chip selects, and command/address nets. The datapath is non-ECC and the target memory rate is DDR5-5600. The draft uses a Richtek RTQ5132 PMIC and Renesas SPD5118 hub.

## KiCad and regeneration

Open [the KiCad project](hardware/ddr5_udimm_64gb_2rx8.kicad_pro). From this directory, run `./scripts/build.sh` with KiCad 10, Python with the `pcbnew` bindings and NumPy, and a C compiler for the routing engine. This regenerates the schematic, board, and verification reports. It overwrites manual edits to the generated layout.

- [Electrical and mechanical references](docs/design-notes.md)
- [Routing log](docs/routing-log.txt)
- [KiCad DRC](docs/drc.rpt) and [ERC](docs/erc.rpt)
- [Preliminary signal integrity](docs/signal-integrity.md)

The PCB has FBGA escape routes, initial signal routes, GND reference planes, and VDD and VDDQ planes. The first routing pass leaves 0 failed segments; the deterministic repair pass (`scripts/repair_routes.py`, chained in `build.sh`) confirms the closure: DRC is 0 unconnected pads, 0 dangling tracks, 0 clearance or short, 0 schematic parity, ERC 0/0, and no DQ, DM, or DQS net is open. The repair pass is deterministic: rerunning `build.sh` reproduces the same 0 opens across rebuilds, with the routing log and DRC item sets byte-identical. The CA/CK/CS inter-DRAM chains are routed on reserved In2.Cu lanes with column-paired risers, and the U17/U18 QFN pads get protected radial exits, so the PMIC and hub region closes without contending with the sideband buses. The repair stage soft-routes through the cheapest disruption, rips up the foreign items it crosses, hard-routes the blocked net, and rewires the ripped items around the new copper; a DRC-gated plane stitch connects isolated plane pads and a dangling-track trim removes stub fragments, and every candidate is kept only when a fresh KiCad DRC run shows no regression in opens, dangling tracks, or clearance, so the board never gets worse. 50 escape vias remain flagged dangling (via_dangling warnings, electrically needed stubs, kept; 19 on the DC/slow sideband signals RESET_N and ALERT_N, none on CK, DQS or CA) and 0 cavity via_warning remain in any net class. The CK and DQS pairs are routed coupled and length-matched (75 ohm, W=0.125 mm outer / 0.115 mm inner, GAP=0.135 mm); SPD programming and PMIC configuration verification are still pending. Fabrication and host testing require those steps and review of the final board.
