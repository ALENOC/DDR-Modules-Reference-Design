# DDR Modules Reference Design

KiCad projects for socketed DRAM modules, with reusable footprints, symbols, and generation tools.

> [!WARNING]
> **No warranty and no liability.**
>
> - **As is:** all designs, files and documents here are provided "as is", without any warranty, express or implied. Nothing
>   guarantees that a module works, reaches a given speed, is safe, can be manufactured, is compatible with a platform, meets
>   a standard or regulation, respects third party rights or is fit for a purpose.
> - **Not built, not measured:** no module has been built. All signal and speed figures are simulations, and the files in the
>   `fab/` folders have not been proven in production.
> - **Own risk:** anyone who builds, changes, sells or uses a module or any file from here does so at their own risk, and has to
>   review, test and qualify it first.
> - **No liability:** to the maximum extent the law allows, the authors and contributors are not liable for any damage, direct or
>   indirect, including damage to people, hardware or other property, loss of data, profit or business, and production costs.
>
> The full terms are in section 6 of the [licence](LICENSE), which prevails.

![DDR4 UDIMM 16 GB 1Rx8, assembled board render](designs/ddr4-udimm-16gb-1rx8/docs/images/board-oblique.png)

| Module | Status |
| --- | --- |
| [DDR4 UDIMM 16 GB 1Rx8](designs/ddr4-udimm-16gb-1rx8/) | Engineering draft with 11.2 mm DRAM pitch, support for 10.3 x 11 mm packages, zero DRC/ERC/via warnings, 8/8 green DQS and 72/72 green intra-byte matched DQ/DM lanes (`<= 1.70 mm` spread), passing fly-by, PDN and IBIS checks at 2666/3200 MT/s, simulated [overclocking headroom up to DDR4-4000+](designs/ddr4-udimm-16gb-1rx8/docs/overclocking.md), and exported [manufacturing Gerbers/BOM/CPL](designs/ddr4-udimm-16gb-1rx8/fab/) |
| [DDR4 RDIMM 128 GB 2S4Rx4](designs/ddr4-rdimm-128gb/) | Engineering draft, fully routed on 14 layers: 0 DRC and ERC entries, 36 3DS x4 DRAMs and a DDR4RCD02 register. **Not ready to build:** in simulation only DDR4-2133 has a safe command margin. DDR4-3200 passes with no room for jitter, [DDR4-2666, 2933 and 3600 fail](designs/ddr4-rdimm-128gb/docs/overclocking.md). An earlier claim of DDR4-3600 was wrong and is withdrawn |
| [DDR5 UDIMM 64 GB 2Rx8](designs/ddr5-udimm-64gb-2rx8/) | Engineering draft, fully routed on 10 layers: 0 DRC errors, 0 unconnected pads, ERC clean, reproducible build. Simulated limits met at DDR5-5600 and up to [DDR5-8400 at 1.35 V, 2N](designs/ddr5-udimm-64gb-2rx8/docs/overclocking.md), with [manufacturing outputs](designs/ddr5-udimm-64gb-2rx8/fab/) |

Every design needs its own fabrication, component and platform review.

`common/kicad/` contains the shared KiCad libraries. `common/tools/` contains Python generators and tests. Each project under `designs/` contains its own hardware, SPD images, scripts, and documentation.

Licensed under [CERN-OHL-S-2.0](LICENSE).
