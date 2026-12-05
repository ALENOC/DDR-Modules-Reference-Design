# DRAM alternatives

The module is designed around eight Micron MT40A2G8SA-062E:F. This page lists 16 Gb x8 DDR4
components from other vendors and whether they fit this board as built. Status and package
data come from vendor and distributor pages read in December 2026 (sources at the end);
check the current datasheet and lifecycle before ordering.

## What a replacement must meet

- **Electrical:** DDR4, 16 Gb, x8 (2G x 8), one die and one rank per package (one CS_n, one
  CKE, one ODT), 1.2 V, DDR4-2666 or faster. DDR4-3200 (speed bin 3200AA, 22-22-22) matches
  both SPD profiles of the module.
- **Ball map:** the JEDEC 78-ball x8 DDR4 map. Every single rank x8 part uses it, so the pads
  of the footprint fit any of them.
- **Body size:** the footprint is drawn for a 7.5 x 11 mm body. The DRAMs sit on a 9.3 mm
  pitch with the 7.5 mm side along the row, so 1.8 mm is left between two packages; U9 has
  0.9 mm to the courtyards of the termination resistors on its right. The 11 mm side has room
  to spare.

From the body width:

| Body width | Gap between packages | Fit |
| --- | ---: | --- |
| 7.5 mm | 1.8 mm | drop in |
| 9.0 mm | 0.3 mm | courtyards overlap; placement tolerance and hot-air rework of one package next to another make it a risk; check before use |
| 9.5 mm or wider | none, bodies overlap | needs a new placement (wider DRAM pitch), not a drop in |

## Candidates

| Vendor | Part | Organization, speed | Temperature | Body (mm) | Status | Fit on this board |
| --- | --- | --- | --- | --- | --- | --- |
| Micron (fitted) | MT40A2G8SA-062E:F | 2G x8, DDR4-3200 22-22-22 | 0 to 95 °C | 7.5 x 11 | active (Arrow) | fitted |
| Micron | MT40A2G8SA-062E IT:F | as above | -40 to 95 °C | 7.5 x 11 | listed by distributors | drop in |
| Samsung | K4AAG085WA-BCWE (A-die) | 2G x8, DDR4-3200 | 0 to 85 °C | 9.0 x 11 or 10.3 x 11 (distributor data, conflicting) | Samsung's product pages withdrawn on 31 July 2025; distributor stock | no (or at best 0.3 mm gap) |
| Samsung | K4AAG085WC-BCWE (C-die) | 2G x8, DDR4-3200 | 0 to 85 °C | not published | as above | check the datasheet |
| Nanya | NT5AD2048M8A3-JR | 2G x8, DDR4-3200 | 0 to 95 °C | not published (one distributor lists 9.5 x 10.5 for the -JRI) | "In Development" on Nanya's product page | not available yet; if 9.5 mm wide, no |
| Nanya | NT5AD2048M8A3-JRI, -JRU | as above | -40 to 95 °C, -40 to 105 °C | as above | "In Development" | as above |
| Intelligent Memory | IMAG08D4GBBG-062 (B-die) | 2G x8, DDR4-3200 22-22-22 | 0 to 95 °C | 10.3 x 11.0 | listed | no, bodies overlap |
| Intelligent Memory | IMAG08D4GBBG-062I | as above | -40 to 95 °C | 10.0 to 10.3 x 11.0 | listed | no |
| Intelligent Memory | IMAG08D4GBBG-075 | 2G x8, DDR4-2666 | 0 to 95 °C | FBGA-78, size not listed | listed | check the datasheet (the -062 of the same family is 10.3 mm wide) |
| ISSI | IS43QR8K02S2A-083TBL, -083TBLI | 2G x8 as two 8 Gb ranks, DDR4-2400 17-17-17 | 0 to 95 °C, -40 to 95 °C | 10 x 14 | active | no: dual rank (extra CS1_n, CKE1 and ODT1 balls that a single rank board does not drive), 2400 MT/s only, larger body |
| CXMT | CXDQ4A8AM-CJ-M | 2G x8, DDR4-3200 | 0 to 95 °C | not published | distributor listing only; CXMT's own site lists no DDR4 | check the datasheet for body size and rank |

Not on the requested list but found during the search: Alliance Memory AS4C2G8D4A-62BCN
(16 Gb, 2G x8, DDR4-3200, 78-ball FBGA, 7.5 mm wide body according to distributors, in
production). It is the only non-Micron part found with the narrow body, so it is the closest
to a drop in replacement; confirm the package drawing and the rank count in its datasheet.

## Summary

With the current placement, only the Micron MT40A2G8SA in the 7.5 x 11 mm package is a
confirmed drop in. Of the requested vendors:

- **Samsung, Intelligent Memory:** the 16 Gb x8 parts have wider bodies (9 to 10.3 mm); they
  would need the DRAMs spread to a pitch of about 10.8 mm or more, which means a new layout
  of the command/address bus.
- **Nanya:** the 16 Gb x8 part is still in development; recheck when it reaches production.
- **CXMT:** a 16 Gb x8 DDR4-3200 part is listed by distributors, but no datasheet was found;
  its body size decides whether it fits.
- **ISSI:** not compatible; the 16 Gb x8 part is a dual rank, two die package limited to
  DDR4-2400.

## Changing the DRAM

- **SPD:** bytes 350 and 351 hold the JEDEC (JEP106) manufacturer ID of the DRAM, set to
  Micron by `common/tools/ddrgen/spd/ddr4.py` (`dram_mfr_id`). Set the ID of the new vendor
  and regenerate the SPD images (`scripts/gen_spd.py`). Keep the timing bytes only if the new
  part has the same speed bin (DDR4-3200AA, 22-22-22) and the same 16 Gb refresh timings;
  otherwise take them from its datasheet.
- **Signal integrity:** the fly-by model uses 1.2 pF per DRAM input, above the data sheet
  limit, so another part with the same JEDEC input capacitance limit stays inside the
  screening. Rerun `scripts/si_flyby.py` if its input capacitance is higher.
- **Bill of materials:** the part number is `DRAM_MPN` in `scripts/design.py`.

## Sources

- Micron MT40A2G8SA-062E:F package and grade: [DigiKey](https://www.digikey.nl/en/products/detail/micron-technology-inc/MT40A2G8SA-062E-F/15908241),
  [element14](https://cn.element14.com/en-CN/micron/mt40a2g8sa-062e-f/dram-2g-x-8bit-0-to-95deg-c/dp/4050835),
  [Arrow](https://www.arrow.com/en/products/mt40a2g8sa-062ef/micron-technology),
  [Farnell (IT grade)](https://il.farnell.com/micron/mt40a2g8sa-062e-it-f/dram-16gbit-2g-x-8bit-40-to-95deg/dp/3935598)
- Samsung K4AAG085WA/WC: [Samsung product page (withdrawn)](https://semiconductor.samsung.com/dram/ddr/ddr4/k4aag085wc-bcwe/),
  [Samsung DDR4 product guide](https://image.semiconductor.samsung.com/resources/product-guide/DDR4_Product_guide_May.18.pdf),
  [LCSC](https://www.lcsc.com/product-detail/C2920136.html),
  [Glochip](https://www.glochip.com/h-nd-548.html)
- Nanya NT5AD2048M8A3: [Nanya product page](https://www.nanya.com/en/Product/4689/NT5AD2048M8A3-JR),
  [Nanya DDR4 list](https://www.nanya.com/en/Product/List/450/2264),
  [memorysolution.de (-JRI)](https://www.memorysolution.de/en/nanya-elixir/ic-sdram-ddr4-3200-16gbit-2gx8-nanya-1-2v-bga-78ball-i-temp/ANT5AD2048M8A3-JRI)
- Intelligent Memory IMAG08D4GBBG: [product page](https://www.intelligentmemory.com/products/components/IMAG08D4GBBG-062),
  [product finder](https://www.intelligentmemory.com/products/dram-components/product-finder/default-601ea2f5644b65bdd823c6502c7b5341-15)
- ISSI IS43QR8K02S2A: [datasheet](https://issi.com.cn/WW/pdf/43-46QR8K02S2A.pdf),
  [DigiKey](https://www.digikey.com/en/products/detail/issi-integrated-silicon-solution-inc/IS43QR8K02S2A-083TBLI/18793555)
- CXMT CXDQ4A8AM-CJ-M: [Suntec](https://www.suntecele.com/brand/cxmt), [CXMT products](https://www.cxmt.com/en/product.html)
- Alliance Memory AS4C2G8D4A-62BCN: [Avnet](https://www.avnet.com/shop/apac/products/alliance-memory/as4c2g8d4a-62bcn-3074457345661696390),
  [Octopart](https://octopart.com/part/alliance-memory/AS4C2G8D4A-62BCNTR)
