# Hot-air BGA assembly

Use this procedure after the board has passed the fabrication review. Profile one prototype before assembling a batch.

1. Confirm the DRAM marking and the footprint's A1 orientation against the exact package drawing. Inspect the bare board for damaged pads, mask misregistration, and contamination. Check the DRAM moisture-sensitive handling instructions and package condition.
2. Select a stencil and paste with the assembler. Inspect paste deposits and remove bridges or smearing before placing the BGAs. Place each device under magnification and align A1 before reflow.
3. Use an ESD-safe, ventilated workstation, a flat board fixture, a bottom preheater, and a controlled hot-air nozzle. Support the narrow DIMM without bending it. Keep the gold fingers clean and protect nearby parts as needed.
4. Attach thermocouples to a representative assembly and profile the joint and adjacent board temperature. Follow the paste and device limits for ramp, soak, time above liquidus, and peak. Record the measured profile. Keep the board stationary through solidification and allow it to cool before handling.
5. Inspect alignment, nearby passives, and the edge contacts under magnification. X-ray can reveal hidden joint defects. Without X-ray, visual inspection and continuity tests leave hidden joints unverified. Complete [bring-up](bring-up.md) before assembling more modules.

[TI BGA rework guide](https://www.ti.com/lit/an/ssza002b/ssza002b.pdf)
