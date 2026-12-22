# Bring-up and qualification

## Unpowered

1. Measure thickness (1.27 mm nominal), key position and bevel, and compare the coupon report with [the stackup](stackup-and-rules.md).
2. Measure every rail to ground: VIN_BULK, VDD, VDDQ, VPP, VDDSPD, VIO_1V0. No reading may be a short.
3. Check that CA_ODT is on VDDQ at U1, U9, U8 and U16 and on ground at the other DRAMs.

## Bench supply

1. Feed VIN_BULK with 5 V and a 200 mA limit, PWR_EN low. Only the 1.8 V and 1.0 V LDO outputs may come up.
2. Read the hub and the PMIC over I2C. Verify the PMIC order code, voltages, sequence and current limits before enabling it.
3. Raise the limit, enable the PMIC and check VDD 1.1 V, VDDQ 1.1 V, VPP 1.8 V, their ripple and the PWR_GOOD output.
4. Program and verify the hub as in [SPD programming](spd-programming.md).

## Host

1. Use a DDR5 desktop board whose firmware supports 64 GB dual rank UDIMMs. One module, memory at defaults.
2. Boot at DDR5-4800, then DDR5-5600, both at 1.10 V and 2N command rate. Log training results and the RTT values the firmware chose.
3. Run at least four passes of a full memory test, then two hours of mixed load with the DRAM case below 85 C.
4. Repeat ten cold boots. Only then try two modules, and only after that the steps in [overclocking](overclocking.md).
