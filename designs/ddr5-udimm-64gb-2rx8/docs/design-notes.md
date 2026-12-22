# Electrical and mechanical design

## DDR5 topology

Each subchannel has four x8 packages per rank. Contact DQ position maps directly to DRAM DQ position within each byte. Both ranks share the data, strobe, mask, and CA nets for their subchannel. CK and CS are selected by rank. Rank 1 is on the back of the PCB with the DRAM's MIR strap asserted. Its physical CA ball pairs are exchanged to keep the presented commands in the same logical order. The unmirrored CA13 input and mirrored physical CA12 input are pulled to VDDQ. CA_ODT is strapped to VDDQ on the last package of each fly-by chain (termination Group B: U1 and U9 for subchannel A, U8 and U16 for subchannel B) and to ground on the others. Both chains start at the centre of the card, so the last package is byte lane 0 on subchannel A and byte lane 3 on subchannel B.

The card edge uses JESD308B Table 5. Micron and Advantech independently match all 288 contact roles except contact 2, which JESD308B allows to be unused or VIN_BULK. This draft leaves it open. The mechanical key and curved edge follow the connector and module drawings.

## Power and sideband

The card receives nominal 5 V at VIN_BULK. SWA supplies VDD and SWB supplies VDDQ at 1.1 V. SWC supplies VPP at 1.8 V. The PMIC LDOs supply the 1.8 V SPD hub core and 1.0 V I/O. Use dedicated Kelvin sense paths for the PMIC feedback and verify the single-phase ordering code, MTP configuration, buck and LDO sequence, soft-stop settings, and inductor and capacitor ratings against the assembled circuit. Use the SPD5118 host bus at the socket and its local bus for the PMIC.

The 1024-byte SPD image needs validation against JESD400-5 and the final board. It must describe the 32 Gb dies, two ranks, subchannel widths, and timings for the chosen speed bin. Program and read back the hub before powering the module on a host. Validate on a DDR5 platform whose board and firmware support 64 GB, two-rank UDIMMs.

### Supply copper around the PMIC

`power_copper.py` draws it after the signal routing: a 5 V area in In4 from the contacts to the PMIC, copper under the input capacitors on the back, short areas from the switch pins to the inductors, areas with a group of vias at each inductor output, and 14 ground vias at the PGND pins. The four corner pins of the PMIC have no function; they are tied to ground to carry heat, as section 16.7 of the data sheet recommends. In4 is no reference plane of a signal layer, so the split in it does not touch the data and command lines. The DC check is in [power-dc.md](power-dc.md).

### Pre-production audit results (RTQ5132 / PDN / crosstalk)

RTQ5132 reference-circuit audit against DSQ5132-07: the schematic carries the full reference circuit - bootstrap capacitors on BOOT_SWA/SWB/SWC, 2x22 uF plus 100 nF per VIN input and a 4.7 uF analog filter, 0.47 uH buck inductors on SWA/SWB (VDD/VDDQ) and 1 uH on SWC (VPP) in Taiyo-Yuden MD-3030 footprints, 4.7 uF on both LDO outputs, GSI_n tied to PGND for the JESD308B soft-stop, a 100 k pull-up on PWR_GOOD, PID strapped for the I2C address, and VR_EN driven by the host PWR_EN net for sequencing. Feedback routing verified on the routed board: the FB_P pins (SWA_FB_P 27, SWB_FB_P 11, SWC_FB_P 25) tie to their output rails (VDD, VDDQ, VPP) through dedicated ~0.8-1.2 mm stubs ending in vias to the plane stack beside the PMIC, rail-side of the 0.47 uH / 1 uH buck inductors that the 4.7-6.7 mm SWA/SWB/SWC nodes feed. The regulation reference point is therefore PMIC-local. Remote Kelvin sense to the DRAM load was assessed with a 360° search around U17 and deliberately not implemented, because no clean pocket exists at a useful sense point. The geometric load centroid (115.0, 61.6 mm) falls in the central gap already occupied by the SPD5118 hub U18 and the PMIC decaps C85/C87/C94, which are kept in place to preserve the switching loops; the free F.Cu there reaches at most ~1.3 mm, short of the ~2 mm+ that three 0402/0201 jumpers need with clearance. The only genuinely free F.Cu in the gap lies at y ≈ 64-71 mm, which is the SPD-hub routing region (VDDSPD, HSDA/HSCL/LSDA/LSCL, VIO_1V0) with CK0_B passing through: it is not the DRAM VDD/VDDQ/VPP load (whose power pads sit at y 56.8-66.4 mm, x 59-171 mm, outside the gap), and a tap there would neither sense the DRAM rail nor hold clearance from CK and the SPD I²C. The point is moot regardless: the PDN audit below shows every rail passing with >=3.5x margin (VDD 14.9, VDDQ 15.0, VPP 82.5 mΩ), so the tap-to-load IR drop a remote sense would cancel is negligible, while the added long FB trace and three jumper assembly points would add noise coupling and reliability risk. Remote sense is therefore closed as not beneficial and PMIC-local feedback is retained. The bench checks are unchanged: inductor saturation and ripple under DDR5 load transients, the MTP voltage/sequence configuration, and the GQWF-310 order code.

PDN audit: the PMIC data sheet asks for 350 uF of distributed capacitance per rail on VDD and VDDQ and 150 uF on VPP. Every DRAM therefore has 22 uF and 10 uF on VDD and on VDDQ and 10 uF on VPP, all 0402, 6.3 V, on the shared cap row: 512 uF, 512 uF and 160 uF nominal. Earlier versions had 18 uF per rail, far too little. The impedance at every DRAM and the voltage under load are in [power-integrity.md](power-integrity.md).

Crosstalk: the 7.8% NEXT that DQS0_B_N once picked up from DQ4_B came from the F.Cu risers at the card edge, which ran above the edge of the In1 and In8 ground planes. Both planes now extend under the contact breakout and stop 0.50 mm short of the bevelled card edge. The current scan is in [si-report.md](si-report.md).

### Build determinism

Two full builds of an earlier version gave the same copper, item by item. This has not been repeated since the supply copper was added. `gen_pcb.py` and `route_signals.py` iterate over sorted nets, and `normalize_uuids.py` fixes the item identifiers. The order of the entries in the KiCad ERC and DRC reports can still differ between runs.

## Sources

- [JEDEC JESD308B, DDR5 UDIMM common standard](https://studylib.net/doc/28597275/jesd308b) and [Raw Card B annex preview](https://store.accuristech.com/products/preview/3018133#page=7)
- [Micron DDR5 UDIMM Core, pin assignment and module dimensions](https://gzhls.at/blob/ldb/f/a/8/7/01a8d2e592a701b7b7658543a3bc564a3c76.pdf#page=5)
- [Advantech DDR5 UDIMM, contact and outline drawings](https://advdownload.advantech.com/productfile/PIS/AQD-D5V16GN56-HB/file/AQD-D5V16GN56-HB_datasheetpdf20230524162941.pdf#page=3)
- [SK hynix 32 Gb DDR5 M-die Rev 1.2, ordering, pinout, and package](https://www.uttc.com.tw/wp-content/uploads/2026/01/DDR5_SDRAM_32Gb_M-die_Rev.1.2-1_H5CG58MHBDX051N.pdf)
- [Kingston 64 GB 2Rx8 DDR5-5600 UDIMM, commercial architecture reference](https://www.kingston.com/datasheets/KVR56U46BD8-64.pdf)
- [Richtek RTQ5132 power management IC](https://www.richtek.com/assets/product_file/RTQ5132/DSQ5132-07.pdf)
- [Renesas SPD5118 hub](https://datasheet.octopart.com/SPD5118-Y1B000NCG8-Renesas-datasheet-181198195.pdf)
