# DDR4 RDIMM 128GB Reference Design

## Topology
Micron MTA72ASS16G72PSZ-3S2B1: 36x MT40A8G4 (32Gb 2H 3DS x4), 2 package ranks x 2 logic ranks (C0), 4RCD0232K, no data buffers.

## Ballout
DDR4RCD02 253-ball FCBGA, 15x20 grid per JESD82-31A.01 Table 20.

Note: Ballout reconstruction from PDF text extraction is unreliable ("/" multi-row labels garbled). Pin table derived with uncertainties.

## Build
- scripts/gen_spd.py: SPD EEPROM bytes
- scripts/gen_schematic.py: KiCad schematic
- scripts/gen_pcb.py: KiCad PCB layout
- scripts/build.sh: orchestrate build

## Status
Planned, ballout reconstruction in progress. Design folder created.
