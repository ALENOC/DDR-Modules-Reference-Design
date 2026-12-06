# DDR Modules Reference Design

KiCad projects for socketed DRAM modules, with reusable footprints, symbols, and generation tools. The wide-pitch DDR4 UDIMM 16 GB 1Rx8 is the primary 16 GB design.

![Wide-pitch DDR4 UDIMM 16 GB 1Rx8, assembled board render](designs/ddr4-udimm-16gb-1rx8-wide/docs/images/board-oblique.png)

| Module | Status |
| --- | --- |
| [DDR4 UDIMM 16 GB 1Rx8 wide-pitch](designs/ddr4-udimm-16gb-1rx8-wide/) | Primary 16 GB design. Engineering draft with 11.2 mm DRAM pitch, support for 10.3 x 11 mm packages, zero DRC findings and passing fly-by simulations at 2666 and 3200 MT/s |
| [DDR4 UDIMM 16 GB 1Rx8 original](designs/ddr4-udimm-16gb-1rx8/) | Original 9.3 mm pitch design, retained for reference |
| [DDR4 UDIMM 32 GB 2Rx8](designs/ddr4-udimm-32gb-2rx8/) | Routing draft on eight layers, command/address fly-by not yet complete |
| DDR4 RDIMM 128 GB | Planned, waiting for the DDR4RCD02 register clock driver ball map (JESD82-31 or a full vendor data sheet) |
| [DDR5 UDIMM 64 GB 2Rx8](designs/ddr5-udimm-64gb-2rx8/) | Engineering draft, first routing and signal integrity screening |

The planned modules require their own platform, component, and manufacturing reviews. Routing and signal integrity are checked per design.

`common/kicad/` contains the shared KiCad libraries. `common/tools/` contains Python generators and tests. Each project under `designs/` contains its own hardware, SPD images, scripts, and documentation.

Licensed under [CERN-OHL-S-2.0](LICENSE).
