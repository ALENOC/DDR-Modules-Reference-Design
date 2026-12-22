# SPD programming

U15 is a Microchip 34AA04 (EE1004, 512 bytes). `scripts/gen_spd.py` writes the [image](../spd/) and a text dump and
checks both CRCs. The image describes a registered module with two package ranks of 32 Gb 4H 3DS x4 DRAMs, 72 bits,
address mirroring on rank 1, and the timings of the fitted speed grade:

| Field | Value |
| --- | --- |
| tCK minimum | 0.625 ns (DDR4-3200) |
| CAS latency | 14 to 28, even values, 26 at DDR4-3200 |
| tAA / tRCD / tRP / tRC | 16.25 / 13.75 / 13.75 / 45.75 ns |
| tRFC1 / tRFC2 / tRFC4 | 350 / 260 / 160 ns |

The latencies come from the [Micron data sheet of the 128 GB 3DS RDIMM](https://gfx3.senetic.com/akeneo-catalog/8/1/d/d/81ddea82d66e92a5b40f326fd3a75fb635021801_1079925_MTA144ASQ16G72PSZ_2S6E1_icecat_multimedia_leaflet_1_en_US.pdf)
with the same MT40A8G4 DRAM. The refresh and activate times are the JESD79-4 values for the 8 Gb die: compare them with
the DRAM data sheet of the parts you buy.

1. Write both 256-byte pages with a programmer that knows the EE1004 page selection.
2. Read all 512 bytes back and compare them with `spd/ddr4-rdimm-128gb_ddr4.bin`.
3. Leave the write protection off until the module is qualified.
