# DDR Modules Reference Design

KiCad projects for socketed DRAM modules, with reusable footprints, symbols, and generation tools. The first board is a 16 GB DDR4 UDIMM for assembly with eight new FBGA DRAM packages.

![DDR4 UDIMM 16 GB 1Rx8, 3D render of the current board](designs/ddr4-udimm-16gb-1rx8/docs/images/board-oblique.png)

| Module | Status |
| --- | --- |
| [DDR4 UDIMM 16 GB 1Rx8](designs/ddr4-udimm-16gb-1rx8/) | Engineering draft: all connections closed (zero DRC findings), matched command/address fly-by, fly-by eyes pass at 2666 and 3200 ([signal integrity report](designs/ddr4-udimm-16gb-1rx8/docs/signal-integrity.md)) |
| [DDR4 UDIMM 16 GB 1Rx8 wide-pitch](designs/ddr4-udimm-16gb-1rx8-wide/) | Engineering draft: 11.2 mm DRAM pitch, 10.3 x 11 mm package envelope, zero DRC findings and fly-by eyes pass at 2666 and 3200 |
| [DDR4 UDIMM 32 GB 2Rx8](designs/ddr4-udimm-32gb-2rx8/) | Routing draft on eight layers, command/address fly-by not yet complete |
| DDR4 RDIMM 128 GB | Planned, waiting for the DDR4RCD02 register clock driver ball map (JESD82-31 or a full vendor data sheet) |
| [DDR5 UDIMM 64 GB 2Rx8](designs/ddr5-udimm-64gb-2rx8/) | Engineering draft, first routing and signal integrity screening |

The planned modules require their own platform, component, and manufacturing reviews. Routing and signal integrity are checked per design.

`common/kicad/` contains the shared KiCad libraries. `common/tools/` contains Python generators and tests. Each project under `designs/` contains its own hardware, SPD images, scripts, and documentation.

Licensed under [CERN-OHL-S-2.0](LICENSE).
