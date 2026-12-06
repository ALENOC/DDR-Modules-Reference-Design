# SPD programming

The module uses U5, a Microchip 34AA04 TSSOP-8 EE1004 SPD EEPROM. The [SPD images](../spd/) are 512-byte binary files with matching text dumps. They describe the module at DDR4-2666 CL19 and DDR4-3200 CL22. Use the 2666 image for the initial target-platform plan. The 3200 image is for later testing on a suitable platform. The files encode timing declarations, which still require hardware validation.

1. Regenerate with `python3 scripts/gen_spd.py` from the design directory. The generator checks the image fields and CRCs.
2. Use a programmer explicitly supporting the 34AA04 or EE1004 page-selection protocol. A TSSOP-8 adapter supports off-board programming before assembly. Check pin 1, ground, supply, and I2C pull-up voltage against the EEPROM datasheet and verify the adapter before insertion.
3. Save an initial 512-byte read. Write the selected binary, including both 256-byte address pages. Use the programmer's device-specific page-write and write-cycle handling. Keep reversible write protection off until verification is complete.
4. Read the full EEPROM back to a separate file, including both address pages. Compare it byte for byte with the image. Verify the image also decodes as 16 GB, one rank, x8 device width and 64-bit bus width.
5. If programming an installed EEPROM, isolate the module from the host and verify the programmer powers only the intended circuit. After assembly, read SPD through a suitable fixture before host bring-up.

```sh
cmp readback.bin spd/ddr4_udimm_16gb_1rx8_wide_ddr4-2666.bin
```

See the [34AA04 datasheet](https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/34AA04-4Kbit-I2C-Serial-EEPROM-with-Software-Write-Protect-Data-Sheet-DS20005271.pdf) for voltage, addressing, timing, and protection behavior.
