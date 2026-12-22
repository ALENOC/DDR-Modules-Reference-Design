# Mechanical checks, bring-up and platform qualification

## 1. Bare-board receiving & fab coupon verification

- **Dimensions & thickness:** verify overall outline (`133.35 × 31.25 mm`) and finished PCB thickness (`1.40 ± 0.10 mm`, JEDEC MO-309) with calibrated calipers against a known-good DDR4 UDIMM.
- **Key, latch & bevel:** verify key notch position/width/depth, side latch notches, contact edge rise, `30°` mating bevel, and hard-gold finger plating. Dry-fit the bare board in an unpowered spare DDR4 socket without force.
- **Impedance coupons:** review the fabricator's TDR coupon report against [stackup-and-rules.md](stackup-and-rules.md) (`50 ohm ± 10%` CA/CK, `40 ohm ± 10%` DQ/DM, `78 to 80 ohm ± 10%` differential DQS).
- **Bare-board continuity:** spot-check finger-to-pad continuity and open-circuit isolation between adjacent fingers and across `VDD`, `VPP`, `VTT`, `VREFCA`, `VDDSPD`, and `GND`.

## 2. First-article assembly & bench power checks

1. **Visual & X-ray inspection:** verify A1 orientation and ball-reflow quality on all eight FBGA-78 DRAMs (`U1..U4`, `U6..U9`), `U5` SPD EEPROM, `R1..R8` (`240 ohm 1%` ZQ), `R9..R34` (`39 ohm 1%` VTT), `R35/R36` (`36 ohm 1%` CK0), `R37` (`75 ohm 1%` CK1), and all decoupling/return capacitors.
2. **Cold resistance check:** measure rail-to-GND and rail-to-rail resistance on `VDD` (`1.2 V`), `VPP` (`2.5 V`), `VTT` (`0.6 V`), `VREFCA` (`0.6 V`), and `VDDSPD` (`2.5 V`), accounting for bulk MLCC charging. Confirm no dead shorts (`< 5 ohm`) before powering.
3. **SPD programming & verification:** program the `DDR4-2666` (`DMRD-U16G1R8-2666`) image first per [spd-programming.md](spd-programming.md), read back all 512 bytes, and verify CRC bytes `126 to 127` and `254 to 255`.

## 3. Motherboard bring-up (Gigabyte Z370P D3 / DDR4 platform)

1. **Single-DIMM safe bring-up (DDR4-2666):** install one prototype in the motherboard's primary single-DIMM slot (system powered off and unplugged). Clear CMOS / load JEDEC defaults (XMP disabled). Confirm POST, BIOS detection of `16384 MB (1Rx8)`, trained frequency (`2666 MT/s`), primary timings (`19-19-19`), and stable `VDD`/`VPP`/`VTT` telemetry.
2. **Functional memory validation:** boot MemTest86 / MemTest86+ from USB and complete **at least 4 full passes with 0 errors** across all 16 GB. Log motherboard model, BIOS revision, CPU IMC, slot, trained timings, and any ECC/MCA/training events.
3. **OS stress & thermal check:** run sustained memory stress (e.g. `y-cruncher` VT3 + `stress-ng` / TestMem5 / Karhu for `>= 2 hours`) while monitoring DRAM package temperature (`TCASE <= 85 °C` continuous / `<= 95 °C` absolute limit per datasheet; verify `2x` refresh behavior above `85 °C`).
4. **DDR4-3200 qualification:** program the `DDR4-3200` (`DMRD-U16G1R8-3200`, `CL22-22-22`) SPD image, repeat cold-boot training (`>= 10` power cycles), 4+ passes of MemTest86+, and 2+ hours of OS memory stress + thermal verification.
5. **Multi-DIMM population (2 -> 4 modules):** validate a 2-DIMM dual-channel pair (`32 GB`) before populating all 4 slots (`64 GB` / 2DPC). Record any speed derating or training margin changes with 2DPC loading, keeping a known-good commercial DIMM on hand for BIOS recovery.
