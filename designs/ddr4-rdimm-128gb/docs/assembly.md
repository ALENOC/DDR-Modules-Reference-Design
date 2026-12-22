# Assembly

The module carries 18 DRAMs on each side and the register in a 253-ball package with 0.5 x 0.65 mm pitch, so it needs
an assembler with BGA experience on both sides. Build and measure one prototype first.

1. Inspect the bare board: outline, key, bevel, contacts, mask registration and the impedance coupons.
2. Check the marking and the ball A1 position of the register and of all DRAMs in the [assembly drawings](../fab/).
   The 3DS packages are moisture sensitive: follow the handling limits on the bag.
3. Mask the gold contacts. Reflow the back side first, then the front side with the register. Support the board flat.
4. Profile with thermocouples on a DRAM in a corner and under the register.
5. X-ray every BGA. The outer rows of the register are the first place to look for bridges.
6. Go through the unpowered checks in [bring-up](bring-up.md) before the module gets near a host.
