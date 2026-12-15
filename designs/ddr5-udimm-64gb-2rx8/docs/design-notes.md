# Electrical and mechanical design

## DDR5 topology

Each subchannel has four x8 packages per rank. Contact DQ position maps directly to DRAM DQ position within each byte. Both ranks share the data, strobe, mask, and CA nets for their subchannel. CK and CS are selected by rank. Rank 1 is on the back of the PCB with the DRAM's MIR strap asserted. Its physical CA ball pairs are exchanged to keep the presented commands in the same logical order. The unmirrored CA13 input and mirrored physical CA12 input are pulled to VDDQ. CA_ODT is strapped to VDDQ at the end of each subchannel's intended fly-by chain and to ground at the other packages.

The card edge uses JESD308B Table 5. Micron and Advantech independently match all 288 contact roles except contact 2, which JESD308B allows to be unused or VIN_BULK. This draft leaves it open. The mechanical key and curved edge follow the connector and module drawings.

## Power and sideband

The card receives nominal 5 V at VIN_BULK. SWA supplies VDD and SWB supplies VDDQ at 1.1 V. SWC supplies VPP at 1.8 V. The PMIC LDOs supply the 1.8 V SPD hub core and 1.0 V I/O. Use dedicated Kelvin sense paths for the PMIC feedback and verify the single-phase ordering code, MTP configuration, buck and LDO sequence, soft-stop settings, and inductor and capacitor ratings against the assembled circuit. Use the SPD5118 host bus at the socket and its local bus for the PMIC.

The 1024-byte SPD image needs validation against JESD400-5 and the final board. It must describe the 32 Gb dies, two ranks, subchannel widths, and timings for the chosen speed bin. Program and read back the hub before powering the module on a host. Validate on a DDR5 platform whose board and firmware support 64 GB, two-rank UDIMMs.

## Sources

- [JEDEC JESD308B, DDR5 UDIMM common standard](https://studylib.net/doc/28597275/jesd308b) and [Raw Card B annex preview](https://store.accuristech.com/products/preview/3018133#page=7)
- [Micron DDR5 UDIMM Core, pin assignment and module dimensions](https://gzhls.at/blob/ldb/f/a/8/7/01a8d2e592a701b7b7658543a3bc564a3c76.pdf#page=5)
- [Advantech DDR5 UDIMM, contact and outline drawings](https://advdownload.advantech.com/productfile/PIS/AQD-D5V16GN56-HB/file/AQD-D5V16GN56-HB_datasheetpdf20230524162941.pdf#page=3)
- [SK hynix 32 Gb DDR5 M-die Rev 1.2, ordering, pinout, and package](https://www.uttc.com.tw/wp-content/uploads/2026/01/DDR5_SDRAM_32Gb_M-die_Rev.1.2-1_H5CG58MHBDX051N.pdf)
- [Kingston 64 GB 2Rx8 DDR5-5600 UDIMM, commercial architecture reference](https://www.kingston.com/datasheets/KVR56U46BD8-64.pdf)
- [Richtek RTQ5132 power management IC](https://www.richtek.com/assets/product_file/RTQ5132/DSQ5132-07.pdf)
- [Renesas SPD5118 hub](https://datasheet.octopart.com/SPD5118-Y1B000NCG8-Renesas-datasheet-181198195.pdf)
