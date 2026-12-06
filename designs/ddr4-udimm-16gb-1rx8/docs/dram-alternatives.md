# DRAM alternatives

The placement and fit columns on this page refer to the original 9.3 mm
PCB. See the [primary wide-pitch PCB](../../ddr4-udimm-16gb-1rx8-wide/#dram-fit)
for verified package dimensions and fit on the 11.2 mm layout.

The 16 GB UDIMM uses eight Micron MT40A2G8SA-062E:F devices to build one
64-bit rank. The tables compare replacement DRAMs against the current PCB
placement and the DDR4-2666 and DDR4-3200 SPD profiles. Sources were checked
in December 2026. Compatibility is based on published specifications. Alternate parts still need module validation.

## What a replacement must meet

- **Electrical:** DDR4, 16 Gb (2G x8), one independently selected rank per
  package (one CS_n, CKE and ODT), VDD/VDDQ at 1.2 V and VPP at 2.5 V.
- **Speed:** the stock SPD profile uses DDR4-2666 CL19. The full-speed profile
  uses DDR4-3200 CL22. A DDR4-2666-only part is limited to the stock profile,
  subject to its remaining timing and refresh requirements.
- **Ball map:** the board uses the 78-ball DDR4 x8 footprint with 0.8 mm ball
  pitch. Check the x8 assignment, orientation and functions of unused balls
  against the [board pin map][board-ball-map].
- **Body size:** each group of four DRAMs has a 9.3 mm pitch along the short
  side of the fitted 7.5 x 11 mm package. At U9 the nominal body clearance to
  the termination resistor courtyards is 0.9 mm. The DRAM courtyard extends
  0.25 mm beyond the nominal body on each side.

| Nominal body width along the row | Nominal gap between adjacent bodies | Fit at the current placement |
| --- | ---: | --- |
| 7.5 mm | 1.8 mm | Matches the existing body outline and courtyard |
| 8.0 mm | 1.3 mm | Fits nominally with a revised courtyard. Check local clearance and assembly tolerances |
| 9.0 mm | 0.3 mm | Courtyards overlap by 0.2 mm with the same margin. Review placement before assembly |
| 9.3 mm | 0 mm | Bodies touch nominally. A wider placement pitch is required |
| 10.0 mm | 0.7 mm overlap | A wider placement pitch is required |
| 10.3 mm | 1.0 mm overlap | A wider placement pitch is required |

## Candidates

All rows are for 16 Gb DDR4 devices at 1.2 V. Temperatures are case
temperatures (TCASE). A catalog or datasheet listing identifies an order
code. Confirm lifecycle and availability before ordering.

| Vendor | Order code | Organization | Max rate (MT/s), CL-tRCD-tRP | TCASE (°C) | Package and body (mm) | Vendor status or listing | Fit on this PCB | Datasheet or product reference |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Micron | MT40A2G8SA-062E:F | 2G x8, 1 rank | 3200, 22-22-22 | 0 to +95 | FBGA-78, 7.5 x 11.0 | Production in Micron catalog | Design reference | [Datasheet Rev. H, PDF mirror][micron-ds], [part page][micron-part] |
| Micron | MT40A2G8SA-062E IT:F | 2G x8, 1 rank | 3200, 22-22-22 | -40 to +95 | FBGA-78, 7.5 x 11.0 | Listed by Micron | Same footprint and speed bin | [Datasheet Rev. H, PDF mirror][micron-ds], [part page][micron-it] |
| Alliance Memory | AS4C2G8D4A-62BCN | 2G x8, 1 rank | 3200, 22-22-22 | 0 to +95 | FBGA-78, 7.5 x 11.0 | Listed by Alliance Memory | Same footprint and speed bin. Vendor confirms pin compatibility | [Datasheet Rev. 1.0, PDF][alliance-ds], [part page][alliance-part], [Micron comparison, PDF][alliance-compare] |
| SK hynix | H5ANAG8NCJR-XNC | 2G x8, 1 rank | 3200, 22-22-22 | 0 to +95 | FBGA-78, 8.0 x 11.0 | Order code in datasheet. Current lifecycle unverified | Ball map matches. Update courtyard and confirm refresh timings | [Datasheet Rev. 1.5, PDF mirror][hynix-ds] |
| Samsung | K4AAG085WA-BCWE (A-die) | 2G x8 | 3200, 22-22-22 per WE bin | 0 to +85 per BC suffix | FBGA-78, body unverified | A-die family in archived guide. Current lifecycle unverified | Pending a part-specific package drawing and ball map | [Product guide, PDF mirror][samsung-guide]. Part datasheet unavailable |
| Samsung | K4AAG085WC-BCWE (C-die) | 2G x8, reported | 3200, 22-22-22 per WE bin | 0 to +85 per BC suffix | Body and ball map unverified | Part URL redirects to the general DDR4 page | Pending a part-specific package drawing and ball map | [Samsung DDR4 page][samsung-ddr4]. Part datasheet unavailable |
| Nanya | NT5AD2048M8A3-JR | 2G x8 | 3200, timings unpublished | 0 to +95 | BGA-78, body unpublished | In Development | Pending mechanical and electrical data | [Part page][nanya-jr], [datasheet request portal][nanya-portal] |
| Nanya | NT5AD2048M8A3-JRI | 2G x8 | 3200, timings unpublished | -40 to +95 | BGA-78, body unpublished | In Development | Pending mechanical and electrical data | [DDR4 product list][nanya-list], [datasheet request portal][nanya-portal] |
| Nanya | NT5AD2048M8A3-JRU | 2G x8 | 3200, timings unpublished | -40 to +105 | BGA-78, body unpublished | In Development | Pending mechanical and electrical data | [DDR4 product list][nanya-list], [datasheet request portal][nanya-portal] |
| Intelligent Memory | IMAG08D4GBBG-062 (B-die) | 2G x8, 1 rank | 3200, 22-22-22 | 0 to +95 | FBGA-78, 10.3 x 11.0 | Listed by Intelligent Memory | Bodies overlap at 9.3 mm pitch | [Datasheet Rev. 1.0, PDF][im-ds], [part page][im-062] |
| Intelligent Memory | IMAG08D4GBBG-062I (B-die) | 2G x8, 1 rank | 3200, 22-22-22 | -40 to +95 | FBGA-78, 10.3 x 11.0 per family datasheet | Order code in datasheet | Bodies overlap at 9.3 mm pitch | [Datasheet Rev. 1.0, PDF][im-ds] |
| Intelligent Memory | IMAG08D4GBBG-075 (B-die) | 2G x8, 1 rank | 2666, 19-19-19 | 0 to +95 | FBGA-78, 10.3 x 11.0 | Listed by Intelligent Memory | Bodies overlap. Stock speed only | [Part page][im-075], [family datasheet, PDF][im-ds] |
| ISSI | IS43QR8K02S2A-083TBL | 2G x8, two 8 Gb ranks | 2400, 17-17-17 | 0 to +95 | BGA-78, 10.0 x 14.0 | Order code in datasheet | Requires second-rank signals and a wider placement. Below both SPD speeds | [Datasheet Rev. C, PDF][issi-ds] |
| ISSI | IS43QR8K02S2A-083TBLI | 2G x8, two 8 Gb ranks | 2400, 17-17-17 | -40 to +95 | BGA-78, 10.0 x 14.0 | Order code in datasheet | Requires second-rank signals and a wider placement. Below both SPD speeds | [Datasheet Rev. C, PDF][issi-ds] |
| CXMT | CXDQ4A8AM-CJ-M (reported) | 2G x8, reported | 3200, reported. Timings unverified | 0 to +95, reported | FBGA-78 reported, body unverified | Order code unconfirmed by CXMT | Pending a manufacturer datasheet and package drawing | [CXMT catalog][cxmt]. Part datasheet unavailable |

The Intelligent Memory product page specifies the `-075` bin. Its linked
family datasheet covers the package and ball map but does not list that bin.
Samsung's guide lists the 16 Gb A-die family and decodes BCWE. Its 10.3 mm
drawing is labeled for 16 Gb M-die, so the A-die and C-die body sizes remain
unverified.

## Changing the DRAM

- **SPD:** compare each speed profile with the replacement's AC timing tables,
  including the supported CAS latencies and tRFC1/tRFC2/tRFC4. The current images
  encode 550/350/260 ns for refresh recovery. Alliance Memory identifies the same
  Micron Rev. F die in its comparison, while the Alliance datasheet's 16 Gb
  refresh table lists 350/260/160 ns. Confirm with Alliance before reducing
  those timings. The SK hynix datasheet's refresh summary labels its density
  column 8 Gb. Confirm the 16 Gb values before using that device. Verify the
  JEDEC JEP106 DRAM manufacturer ID for the replacement and set
  `dram_mfr_id` for SPD bytes 350 and 351. Regenerate the images with `scripts/gen_spd.py`.
- **Signal integrity:** compare the replacement's command/address input
  capacitance with the 1.2 pF per input used by `scripts/si_flyby.py`. Rerun the
  model if the load or placement changes.
- **Bill of materials:** update `DRAM_MPN` in `scripts/design.py`. The Micron
  industrial part and the Alliance Memory part match the original 7.5 x 11 mm
  outline and full speed bin. Alliance lists a
  different solder-ball alloy, so use its assembly guidance for the prototype.

[board-ball-map]: ../../../common/tools/ddrgen/pinouts/ddr4_x8_fbga78.py
[micron-ds]: https://ie.ecsimple.com/files/18/mt40a4g4jc-062e-e-tr.pdf
[micron-part]: https://in.micron.com/products/memory/dram-components/ddr4-sdram/part-catalog/part-detail/mt40a2g8sa-062e-f
[micron-it]: https://sg.micron.com/products/memory/dram-components/ddr4-sdram/part-catalog/part-detail/mt40a2g8sa-062e-it-f
[alliance-ds]: https://www.alliancememory.com/wp-content/uploads/AllianceMemory_AS4C1G16D4A_AS4C2G8D4A_16Gb_DDR4_Datasheet_Rev1.0_Aug2024.pdf
[alliance-part]: https://www.alliancememory.com/as4c2g8d4/
[alliance-compare]: https://www.alliancememory.com/wp-content/uploads/16Gb-DDR4-MT40A2G8SA-062EF-vs-AS4C2G8D4A-62BCN.pdf
[hynix-ds]: https://datasheet4u.com/pdf/1566393/H5ANAG8NCJR.pdf
[samsung-guide]: https://device.report/m/3cb2c660135e614d66399ea1422b1365ff729614765f07adeb471cd8ff0d8f9c.pdf
[samsung-ddr4]: https://semiconductor.samsung.com/dram/ddr/ddr4/
[nanya-jr]: https://www.nanya.com/en/Product/4689/NT5AD2048M8A3-JR
[nanya-list]: https://www.nanya.com/en/Product/List/450/2264
[nanya-portal]: https://myntc.nanya.com/
[im-ds]: https://strapi.intelligentmemory.com/uploads/DS_DDR_4_16_Gb_B_Die_IMAG_08_D4_GBB_15aa72dde2.pdf
[im-062]: https://www.intelligentmemory.com/products/components/IMAG08D4GBBG-062
[im-075]: https://www.intelligentmemory.com/products/components/IMAG08D4GBBG-075
[issi-ds]: https://issi.com.cn/WW/pdf/43-46QR8K02S2A.pdf
[cxmt]: https://www.cxmt.com/en/product.html
