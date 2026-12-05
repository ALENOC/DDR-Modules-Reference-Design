# Routing closure

The generated board previously had seven open command/address segments and one open VPP link. The reference route repair closes all eight. The repairs join the two disconnected sections of each net, but not always at the fan-out vias. `scripts/flyby_sections.py` shows that the A2, A6 and A12 repairs meet already routed copper of the same net away from the target via, which leaves a DRAM on a stub (A2 10.7 mm at U3, A6 11.0 mm at U6 and 5.6 mm at U1, A12 7.7 mm at U3); A4 has no chain path from U2 to U3. Several routes take long detours through available routing space (A2 from U3 to U4 is 67.6 mm, A14_WE_N skews 0.4 ns against CK0 at U7). These nets are not valid fly-by chains and the repairs have to be redone. The repair preserves the BGA pads and the original functional fan-out vias.

Track cleanup merged collinear copper and shortened 117 paths with local jog reductions. It preserved the original clock and strobe lengths. Fourteen vias flagged as dangling by KiCad were removed. Both silkscreen layers are empty. Fabrication layers retain their reference data.

KiCad 10.0.8 reported zero ERC errors, zero DRC violations, zero unconnected items, and zero differences from the schematic. The full route repair, track cleanup and silkscreen removal were replayed on an independent copy of the preceding reference board with the same DRC result.

## Signal integrity

KiSI screening on the closed board produced the following results with its linear DDR4 profiles. The command/address profile uses a simplified receiver model. The fly-by model in [si-flyby.md](si-flyby.md) now reads the closed board and fails: see the README status.

| Class | Green | Yellow | Red |
|---|---:|---:|---:|
| Data | 9 | 63 | 0 |
| DQS | 6 | 2 | 0 |
| Command/address | 0 | 0 | 27 |
| Clock | 0 | 0 | 1 |

The next layout validation still needs stage-level CA/CK timing, length matching and review of coupled sections. A clean DRC confirms continuity and compliance with the configured layout rules. It does not characterize operation at 2666 or 3200 MT/s.
