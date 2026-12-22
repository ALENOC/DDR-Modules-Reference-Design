# DDR Modules Reference Design

KiCad projects for socketed DRAM modules, with reusable footprints, symbols, and generation tools.

![DDR4 UDIMM 16 GB 1Rx8, assembled board render](designs/ddr4-udimm-16gb-1rx8/docs/images/board-oblique.png)

| Module | Status |
| --- | --- |
| [DDR4 UDIMM 16 GB 1Rx8](designs/ddr4-udimm-16gb-1rx8/) | Engineering draft with 11.2 mm DRAM pitch, support for 10.3 x 11 mm packages, zero DRC/ERC/via warnings, 8/8 green DQS and 72/72 green intra-byte matched DQ/DM lanes (`<= 1.70 mm` spread), passing fly-by, PDN and IBIS checks at 2666/3200 MT/s, simulated [overclocking headroom up to DDR4-4000+](designs/ddr4-udimm-16gb-1rx8/docs/overclocking.md), and exported [manufacturing Gerbers/BOM/CPL](designs/ddr4-udimm-16gb-1rx8/fab/) |
| DDR4 RDIMM 128 GB | Planned, waiting for the DDR4RCD02 register clock driver ball map (JESD82-31 or a full vendor data sheet) |
| [DDR5 UDIMM 64 GB 2Rx8](designs/ddr5-udimm-64gb-2rx8/) | Engineering draft, fully routed on 10 layers: 0 DRC errors, 0 unconnected pads, ERC clean, reproducible build. Simulated limits met at DDR5-5600 and up to [DDR5-8400 at 1.35 V, 2N](designs/ddr5-udimm-64gb-2rx8/docs/overclocking.md), with [manufacturing outputs](designs/ddr5-udimm-64gb-2rx8/fab/) |

No module has been built yet. Every design needs its own fabrication, component and platform review, and all signal figures are simulations.

`common/kicad/` contains the shared KiCad libraries. `common/tools/` contains Python generators and tests. Each project under `designs/` contains its own hardware, SPD images, scripts, and documentation.

Licensed under [CERN-OHL-S-2.0](LICENSE).
