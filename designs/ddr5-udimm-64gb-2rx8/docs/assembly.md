# Assembly

Both sides carry DRAMs, so the module needs two reflow passes. Assemble and measure one prototype first.

1. Inspect the bare board: outline, key, bevel, contacts, mask registration and the impedance coupons.
2. Check the marking of all sixteen DRAMs, the ball A1 position in the [assembly drawings](../fab/) and the moisture level of the parts.
3. Mask the gold contacts. Place and reflow the back side (U9 to U16 and the PMIC capacitors), then the front side.
   Support the board flat in both passes.
4. Profile with thermocouples on a DRAM and next to the PMIC, inside the limits of the paste and of the parts.
5. X-ray every BGA and the exposed pads of U17 and U18. Continuity tests alone do not find head-in-pillow joints.
6. Go through the unpowered checks in [bring-up](bring-up.md) before the module gets near a host.
