# Bring-up and qualification

## Unpowered

1. Measure thickness (1.40 mm nominal), key position and bevel, and compare the coupon report with [the stackup](stackup-and-rules.md).
2. Measure VDD, VPP, VTT, VREFCA and VDDSPD to ground and to each other. No reading may be a short.
3. Measure 28.7 ohm from a command/address net to VTT and 82 ohm across each of the four DRAM clock pairs.

## Bench supply

1. Power VDDSPD (2.5 V) alone, read U15 over I2C and program it as in [SPD programming](spd-programming.md).
2. Add VPP 2.5 V, then VDD 1.2 V with a current limit, then VTT 0.6 V. RESET_n stays low.
3. Read the register over I2C and compare its identification with the 4RCD0232K data sheet.

## Host

1. Use a server or workstation board that lists 128 GB 3DS RDIMMs. Plain RDIMM support is not enough. One module only.
2. Start at DDR4-2133 with the 2T command rate and keep it at every rate. Set the strong output of the register and an output delay per group. Check that the firmware sees 128 GB, two package ranks and four logic ranks.
3. Read the training results of the register and of every nibble. Go up one speed bin at a time.
4. At each bin run four passes of a full memory test with ECC logging. A corrected error counts as a failure.
5. Repeat ten cold boots, then two hours of load with the DRAM case below 85 C. The 3DS stacks need airflow.
