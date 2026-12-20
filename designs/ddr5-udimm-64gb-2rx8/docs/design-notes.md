# Electrical and mechanical design

## DDR5 topology

Each subchannel has four x8 packages per rank. Contact DQ position maps directly to DRAM DQ position within each byte. Both ranks share the data, strobe, mask, and CA nets for their subchannel. CK and CS are selected by rank. Rank 1 is on the back of the PCB with the DRAM's MIR strap asserted. Its physical CA ball pairs are exchanged to keep the presented commands in the same logical order. The unmirrored CA13 input and mirrored physical CA12 input are pulled to VDDQ. CA_ODT is strapped to VDDQ at the end of each subchannel's intended fly-by chain and to ground at the other packages.

The card edge uses JESD308B Table 5. Micron and Advantech independently match all 288 contact roles except contact 2, which JESD308B allows to be unused or VIN_BULK. This draft leaves it open. The mechanical key and curved edge follow the connector and module drawings.

## Power and sideband

The card receives nominal 5 V at VIN_BULK. SWA supplies VDD and SWB supplies VDDQ at 1.1 V. SWC supplies VPP at 1.8 V. The PMIC LDOs supply the 1.8 V SPD hub core and 1.0 V I/O. Use dedicated Kelvin sense paths for the PMIC feedback and verify the single-phase ordering code, MTP configuration, buck and LDO sequence, soft-stop settings, and inductor and capacitor ratings against the assembled circuit. Use the SPD5118 host bus at the socket and its local bus for the PMIC.

The 1024-byte SPD image needs validation against JESD400-5 and the final board. It must describe the 32 Gb dies, two ranks, subchannel widths, and timings for the chosen speed bin. Program and read back the hub before powering the module on a host. Validate on a DDR5 platform whose board and firmware support 64 GB, two-rank UDIMMs.

### Pre-production audit results (RTQ5132 / PDN / crosstalk)

RTQ5132 reference-circuit audit against DSQ5132-07: the schematic carries the full reference circuit - bootstrap capacitors on BOOT_SWA/SWB/SWC, 4x22 uF plus 100 nF per VIN input and a 4.7 uF analog filter, 0.47 uH buck inductors on SWA/SWB (VDD/VDDQ) and 1 uH on SWC (VPP) in Taiyo-Yuden MD-3030 footprints, 4.7 uF on both LDO outputs, GSI_n tied to PGND for the JESD308B soft-stop, a 100 k pull-up on PWR_GOOD, PID strapped for the I2C address, and VR_EN driven by the host PWR_EN net for sequencing. Feedback routing verified on the routed board: the FB_P pins (SWA_FB_P 27, SWB_FB_P 11, SWC_FB_P 25) tie to their output rails (VDD, VDDQ, VPP) through dedicated ~0.8-1.2 mm stubs ending in vias to the plane stack beside the PMIC, rail-side of the 0.47 uH / 1 uH buck inductors that the 4.7-6.7 mm SWA/SWB/SWC nodes feed. The regulation reference point is therefore PMIC-local: no dedicated remote-sense net runs to the DRAM load point, so the rail IR drop from the tap to the loads is uncompensated - an open item for the power-integrity review, alongside the bench checks already flagged in the BOM notes: inductor saturation and ripple under DDR5 load transients, the MTP voltage/sequence configuration, and the GQWF-310 order code.

PDN audit: every DRAM, including the farthest loads U1/U9 (58.1 mm from the PMIC), carries the identical local decap set (VDD 100 nF + 1 uF, VDDQ 100 nF + 1 uF, VPP 100 nF, 0402) on the shared cap row, so mounting-loop inductance is uniform; the U1/U9 weakness is plane-spreading inductance, which local caps cannot reduce. All rails already pass with >=3.5x margin (VDD 14.9 mOhm, VDDQ 15.0 mOhm vs 55 mOhm target; VPP 82.5 mOhm vs 450 mOhm), so no layout change was made.

Crosstalk: the worst NEXT (7.8%, DQS0_B_N from DQ4_B) is localized by controlled layer-swap runs to the coplanar F.Cu J1-exit descents, not the DRAM BGA fanout (the earlier fanout localisation is retracted). KiSI's field-solved per-pair parameters: DQ4_B at 2.19 mm minimum gap / 1.175 mm parallel (NEXT 5.05%), DQ1_B 1.34 mm / 1.175 mm (2.14%), DQ6_B 0.51 mm / 1.45 mm (0.43%), DM0_B_N 0.29 mm / 1.70 mm (0.10%), totalling 7.72%; the copper-to-copper approach in the descents is 0.64-0.92 mm. Dynamic NEXT on a strobe becomes sampling jitter directly - it is not absorbed by DDR5 training. Moving the DQS exits to a shielded inner layer cannot be committed as routed copper: the 0.26 mm coupled pair cannot terminate in two vias inside the J1 escape corridor, and the full-build attempt produced 17 unconnected pads plus 225 DRC violations dominated by mask bridges (rolled back). The remaining JEDEC raw-card lever is the aggressor side: re-layer the eight DQ exits running coplanar beside the DQS descents (DQ4_B, DQ1_B, DQ4_A, DQ1_A, DQ20_B, DQ17_B, DQ20_A, DQ17_A) onto In2/In7 with each transition via on the net's own pad column; moving only DQ4_B already drops DQS0_B_N from 7.72% to 2.67%. Three earlier routing-level attempts were rolled back per the acceptance criteria; see [signal-integrity.md](signal-integrity.md) and [si-report.md](si-report.md) for the details.

## Sources

- [JEDEC JESD308B, DDR5 UDIMM common standard](https://studylib.net/doc/28597275/jesd308b) and [Raw Card B annex preview](https://store.accuristech.com/products/preview/3018133#page=7)
- [Micron DDR5 UDIMM Core, pin assignment and module dimensions](https://gzhls.at/blob/ldb/f/a/8/7/01a8d2e592a701b7b7658543a3bc564a3c76.pdf#page=5)
- [Advantech DDR5 UDIMM, contact and outline drawings](https://advdownload.advantech.com/productfile/PIS/AQD-D5V16GN56-HB/file/AQD-D5V16GN56-HB_datasheetpdf20230524162941.pdf#page=3)
- [SK hynix 32 Gb DDR5 M-die Rev 1.2, ordering, pinout, and package](https://www.uttc.com.tw/wp-content/uploads/2026/01/DDR5_SDRAM_32Gb_M-die_Rev.1.2-1_H5CG58MHBDX051N.pdf)
- [Kingston 64 GB 2Rx8 DDR5-5600 UDIMM, commercial architecture reference](https://www.kingston.com/datasheets/KVR56U46BD8-64.pdf)
- [Richtek RTQ5132 power management IC](https://www.richtek.com/assets/product_file/RTQ5132/DSQ5132-07.pdf)
- [Renesas SPD5118 hub](https://datasheet.octopart.com/SPD5118-Y1B000NCG8-Renesas-datasheet-181198195.pdf)
