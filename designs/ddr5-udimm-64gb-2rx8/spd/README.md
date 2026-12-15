# DDR5 SPD inputs

The DDR5-5600B timing constants describe the specified H5CG58MGBDX051 DRAM. The assembled module still needs routing, signal integrity, PMIC sequencing and bench validation. Generate an engineering image only after identifying the fitted parts and checking their lot-specific fields.

Supply a JSON object with the following keys. Each value is a hex string in ascending SPD byte order, with or without spaces. The script requires an explicit value even when the verified JESD400-5 encoding is zero.

| Key | SPD bytes | Required evidence |
| --- | --- | --- |
| `dram_features` | 12-14 | BL32/PPR, DCA/PASR, and fault handling data for the fitted DRAM revision |
| `rfm` | 54-55 | Base refresh management encoding from the vendor or DRAM mode register readbacks |
| `arfm_a` | 58-59 | Adaptive RFM level A encoding |
| `arfm_b` | 62-63 | Adaptive RFM level B encoding |
| `arfm_c` | 66-67 | Adaptive RFM level C encoding |
| `spd_hub` | 194-197 | Fitted SPD hub JEP106 identity, device type and revision |
| `pmic` | 198-201 | Fitted PMIC JEP106 identity, device type and revision |
| `module_thickness` | 231 | Measured front and back thickness encoded per JESD400-5 |
| `module_attributes` | 233 | Verified UDIMM attributes, including the applicable thermal and layout fields |
| `assembly_identity` | 512-520 | Module manufacturer/location, BCD manufacture date, serial number |
| `dram_identity` | 552-554 | Fitted DRAM JEP106 identity and stepping |

The SK hynix datasheet identifies the RFM thresholds and counter behavior in MR58 and MR59 as vendor-specific. Obtain the settings for the fitted revision. The hub's integrated sensor is part of the hub and there are no separate local temperature sensor ICs in this design.

```sh
python3 scripts/gen_spd.py --profile verified-profile.json --output engineering-spd.bin
```

The optional `--spdr /path/to/spdr` runs an independent decode and lint check before writing the image. An installed `spdr` on PATH is used automatically. Review any warnings. Version 0.1.2 warns that the datasheet minimum of 16,000 ps for tAA, tRCD and tRP is a fractional multiple of the encoded 357 ps clock period. SPD stores the time minima. The controller applies the timing conversion rules and chooses supported cycle counts.

The image carries a CRC-16 over bytes 0-509 at bytes 510-511. Compare the entire 1024-byte EEPROM readback after off-host programming. Review the decoded values and verify the PMIC configuration separately during bring-up.

- [SK hynix 32 Gb DDR5 M-die component datasheet, Rev. 1.2](https://www.uttc.com.tw/wp-content/uploads/2026/01/DDR5_SDRAM_32Gb_M-die_Rev.1.2-1_H5CG58MHBDX051N.pdf)
- [JESD400-5A.01 DDR5 SPD contents](https://store.accuristech.com/pip/products/preview/2522327)
- [Advantech DDR5-5600 UDIMM SPD field example](https://advdownload.advantech.com/productfile/PIS/AQD-D5V16GN56-HB/file/AQD-D5V16GN56-HB_datasheetpdf20230524162941.pdf#page=9)
