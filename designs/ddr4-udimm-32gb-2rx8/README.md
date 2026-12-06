# DDR4 UDIMM 32 GB 2Rx8

This 288-contact unbuffered, non-ECC module uses sixteen 16 Gb x8 Micron MT40A2G8SA-062E:F
devices in two 64-bit ranks: rank 0 on the front (U1 to U4, U6 to U9), rank 1 on the back
(U10 to U17), each rank 1 package right behind the rank 0 package of the same byte lane. Rank 1
uses DDR4 address mirroring (SPD byte 131 bit 0 set). It shares the generators, libraries and
the routing and signal integrity flow of the [16 GB 1Rx8 design](../ddr4-udimm-16gb-1rx8-wide/).

**Engineering draft.** Routing, signal integrity, mechanics, assembly and bring-up need
validation before fabrication or use in a host. 32 GB unbuffered DIMMs need a platform that
supports 16 Gb based dual rank modules; the Z370 boards that the 16 GB design targets top out at
16 GB per slot.

## Status (rev 0.1, routing draft)

- Schematic: ERC clean, no schematic to board parity issues.
- Board: placement, fan-out and the eight layer stackup are complete. The negotiated router
  completes every byte lane (DQ, DM, DQS and the links to rank 1) but leaves 69
  command/address and clock fly-by segments open ([routing-log.txt](docs/routing-log.txt),
  82 unconnected items in [drc.rpt](docs/drc.rpt)); DRC reports nothing else apart from
  dangling fan-out vias. The board comes from seed 23 with 100 negotiation passes (the
  `build.sh` defaults), routed before the lane level reroute pass was added to
  `route.py`; the current script can differ in a few connections. This board is not ready
  for fabrication.
- Signal integrity ([report](docs/si-report.md)): DQ eyes 0.53 to 1.00 UI in KiSI, crosstalk
  below 1 %. Four short DQ lanes (DQ4, DQ14, DQ19, DQ21) read 73 to 186 ohm because KiSI
  finds no reference plane under parts of their BGA and contact sections. DQS pairs measure
  104 to 115 ohm differential with 19 to 47 ps intra pair skew. Only A9, A13 and BG1 are
  fully routed on the fly-by bus; with capacitive DRAM inputs they reach 213 to 231 mV but
  only 0.08 to 0.23 UI of width at DDR4-2666 with 1T command timing
  ([fly-by eyes](docs/si-flyby.md)). The narrowest eyes are at the first two package
  positions, where two inputs share each mirrored via. Two rank unbuffered modules often run 2N
  command timing; that case and the clocks still need a complete route to be checked.
- Why it does not close: after 100 negotiation passes about 230 connections still overlap,
  and the router then drops the worst of them. In a seed 23 rerun with `PF_DUMP`, 40 of
  the 60 dropped fly-by segments lie on the left half (contact to U1, U1 to U4 and the
  crossing to U6), 20 on the right half. The congestion history of the same run sits
  elsewhere: 75 % of it between U8 and the termination block, where 33 terminated chains
  (29 to VTT, plus the four clock legs) funnel through the 1.6 mm between U9 and a two
  column resistor array, and 57 % inside the BGA fields, which cover 16 % of the card. The
  strip above the packages carries 7 % of the history on 27 % of the area. The negotiation
  fights longest at the right end, while the connections it gives up are mostly on the
  left.
- Options for rev 0.2, to be decided before more routing work:
  1. Spread the terminations along the top edge above U8 and U9, with the VTT island
     extended under them, instead of the column at the right end. No change to the
     fabrication class. It relieves the area where the negotiation spends its effort; it is
     not shown to fix the left half, where most open segments are.
  2. Finer via and track rules in the BGA fields (two tracks per channel instead of one).
     This adds capacity everywhere, left half included, but changes the fabrication class
     and every design rule file.
  3. Move decoupling out of the 1.8 mm gaps between packages (the gaps hold 26 % of the
     cost on 20 % of the area, a weaker lever).
  None of them is applied yet.

## What differs from the 16 GB card

- Eight layers, five of them for routing ([stackup and rules](docs/stackup-and-rules.md)).
- Fan-out vias assigned per package pair by `common/tools/ddrgen/viasites.py`: the twelve
  mirrored command/address nets share one via between the front and back package, the other
  nets get a via per package.
- Rank controls per rank: CS0_N, CKE0, ODT0 and CK0 to rank 0, CS1_N, CKE1, ODT1 and CK1 to
  rank 1, each with its own termination at the end of the fly-by chain.
- DQ, DM and DQS go from the contact to the rank 0 ball and on to the rank 1 ball (same bit
  mapping in both ranks).
- Decoupling sits in the gaps between the packages on both sides; VDD and VPP capacitors are per
  package position, VREFCA per device.
- SPD images: [spd/](spd/), DDR4-2666 CL19 and DDR4-3200 CL22, 2 ranks, raw card B, rank 1
  mirrored.

## Build

```sh
./scripts/build.sh
```

Same pipeline as the 16 GB design: libraries, schematic, board, routing, SPD, reports, signal
integrity, ERC and DRC. Routing results and open connections are in `docs/routing-log.txt`,
signal integrity in `docs/si-report.md` and `docs/si-flyby.md`.

## Assembly note

Both sides carry BGAs. Assemble the side with the most parts first, then the other side with
bottom heating kept below the reflow temperature of the first side, or use a fixture that
supports the board without loading the already soldered packages. Follow the
[16 GB assembly notes](../ddr4-udimm-16gb-1rx8-wide/docs/assembly.md) for the profile and inspection.
