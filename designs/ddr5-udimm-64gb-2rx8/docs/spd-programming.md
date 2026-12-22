# SPD hub programming

U18 is an SPD5118 hub with 1024 bytes of memory. The repository does not ship a finished image: several bytes depend
on the parts really fitted (hub and PMIC revision, DRAM manufacturer fields, refresh management, module identity).
`scripts/gen_spd.py` builds the image from a JSON profile with those fields and refuses to run without them.

```sh
python3 scripts/gen_spd.py --profile my-module.json --output spd.bin
```

The timings in the generator are DDR5-5600 from the SK hynix 32 Gb M-die data sheet: tCK 357 ps, tAA, tRCD and tRP
16 ns, tRFC1 410 ns. Program the hub through its host bus with VIN_BULK present and the DRAM rails off, read all
1024 bytes back and compare them with the file. Use an independent decoder before the module goes into a host.
Overclocking settings belong in the BIOS until the module is qualified at DDR5-5600.
