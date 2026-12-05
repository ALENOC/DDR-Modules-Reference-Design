# Mechanical checks and bring-up

## Bare board

- Check overall length and height against the drawing and a known-good DDR4 UDIMM. The nominal outline is 133.35 × 31.25 mm.
- Use calipers to record thickness and locate the key and latch notches from a common datum. Verify the key width and depth, the contact edge rises and bevel, and clearance to socket housings. The generated key depth is an estimate pending measurement.
- Inspect top and bottom fingers against the footprint and pin assignment. Check pin 1 and pin 145 against the viewing convention before comparing. Compare the key and latch features in an unpowered spare socket without force.
- Check continuity for representative signals and between selected gold fingers and their intended pads or vias. Check shorts between adjacent fingers and between the supply planes before assembly.

## First article

1. Inspect component identification, polarity, and A1 orientation. Check each supply for shorts to ground and to the other rails. Compare resistance readings to design expectations and account for capacitor charging during measurement.
2. Program and verify [SPD](spd-programming.md) on the bench. Recheck the EEPROM via the assembled module with the appropriate fixture.
3. Use one validated prototype in the motherboard's recommended single-DIMM slot, with the system powered off and disconnected before insertion. Start with standard firmware memory settings and XMP disabled. Verify that firmware reports 16 GB and records the trained memory speed.
4. Run a bootable memory test through all detected memory. Log the board and firmware versions, slot, capacity, timings, trained rate, and failures. Repeat cold starts and extended memory stress. Investigate training failures or errors before installing more modules.
5. Validate two modules before trying the four-module 64 GB arrangement. Record changes in trained speed and stability with slot population. Keep a known-good DIMM available for recovery and comparison.
