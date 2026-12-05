# Routing closure

`scripts/build.sh` routes the board in five steps:

1. `route.py` routes the data lanes, the local nets, the supplies and a first
   command/address pass. Its [routing log](routing-log.txt) lists the command/address
   segments it could not close.
2. `ca_cell.py` routes one fly-by hop on a periodic cell one package pitch wide. The four
   DRAMs of each half sit at a 9.3 mm pitch with the same package, rotation and fan-out,
   so the copper between two neighbouring packages can be the same at every position.
   The layer and order of every net in the cell come from a simulated annealing search
   that is kept in `ca-assign.json`; the routed cell is `ca-cell.json`.
3. `ca_bus.py` removes all command/address, VPP and VREFCA copper and builds the bus again
   around the cell, then the VPP and VREFCA trees. Its outcome is appended to the routing
   log.
4. `dqs_skew.py` matches the delay of the two legs of every DQS pair (below).
5. `clean_tracks.py` merges collinear segments, shortens small jogs, cuts square corners
   and removes the vias that KiCad reports as dangling. `remove_silkscreen.py` empties both
   silkscreen layers.

## Command/address bus

- Every hop from U1 to U4 and from U6 to U9 is the same copper. Each net keeps one
  stripline layer from U1 to U9 (In2.Cu: 11 nets including the CK0 pair, In4.Cu: 9,
  In5.Cu: 10), so the only vias on a chain are the DRAM fan-out vias and equal length
  means equal delay on one layer. Between layers the delay per mm differs slightly
  (6.95 ps/mm on In2, 7.0 on In4 and In5), and more so with the DRAM loading: a loaded
  hop takes about sqrt(L (C + C_DRAM)), and In4 and In5 (53 ohm) have more inductance
  per mm than In2 (49 ohm).
- Hops are matched in loaded delay, not in length. The clock hop on In2 is 11.29 mm (the
  CK0 legs match to 0.014 mm); the In4 and In5 hops target 0.968 of it, 10.93 mm. Every
  hop is within 0.14 mm of the target of its layer.
- U4 to U6 are parallel copies of one path per layer, of equal length.
- U9 leaves on the layer of the hop to the 39 ohm VTT terminations; CK0 ends on its
  36 ohm pair.
- The lead-ins from the contacts to U1 carry the delay tuning. `ca_bus.py` measures the
  delay of every section on the board and retunes until each net meets its target (the
  clock lead-in plus the offset that centres its hop residue over the eight DRAMs). It then
  runs the fly-by model of `si_flyby.py` on the measured sections and moves every target by
  what centres the loaded CA to CK0 skew of its net over U1 to U9, and retunes once more
  (three passes on the current board). The skew from the board geometry alone is now up to
  24 ps at a DRAM, by design: it is what offsets the loading.
- Routing is octilinear: 45 degree bends only, at least 0.3 mm of straight track between
  two bends.

`flyby_sections.py` follows every fly-by net from the contact through each DRAM fan-out
via to the termination: all 30 nets are clean chains, with no DRAM on a stub.

## VPP and VREFCA

Both are routed last, around the finished bus, as trees grown from the edge contacts. Each
decoupling capacitor joins the fan-out via of its own DRAM on B.Cu, so the decoupling loop
stays under the package and no capacitor sits in series with the trunk. The two VPP balls of
each DRAM are joined next, then every part still apart joins the nearest copper of the
tree. The outer layers sit behind a ground plane (In1, In6) from the command/address
striplines, so they are preferred. VREFCA uses an inner layer only to cross the bus between
U4 and U6. No VPP or VREFCA track runs within 0.45 mm (centre to centre) of another net on
an inner layer.

| Net | Length (mm) | Vias | Layers |
| --- | ---: | ---: | --- |
| VPP | 279 | 37 | F.Cu 111, B.Cu 132, In2 13, In4 2, In5 21 |
| VREFCA | 144 | 15 | F.Cu 19, B.Cu 115, In2 2, In5 9 |

## DQS pairs

On every DRAM the DQS_P ball sits above the DQS_N ball, while at the contacts DQS_P lies
right of DQS_N, so the legs cross between the package and the coupled run. The channel on
the other side of the DQS_N via carries a DQ escape, so the router takes DQS_P over DQS_N on
In4.Cu for 2.0 to 3.5 mm, with one via more. That made DQS_P 12 to 17 ps slower than DQS_N
in the KiSI lane check. `dqs_skew.py` lengthens DQS_N on B.Cu with one or two one-sided
bumps (45 degree bends) at the DRAM end of the coupled run, away from DQS_P, by 2.0 to
2.7 mm. The target comes from the layer lengths, the delay per mm of each layer and the
extra via, plus a per-pair correction measured with KiSI (`dqs_skew.py --kisi`, kept in
`scripts/dqs-tune.json`). `kisi net` reads at most 0.14 ps between the legs of any pair on
the current board; the KiSI lane check, which adds the connector model, reads 0.1 to 1.5 ps.

## Cleanup and checks

Track cleanup consolidated 169 segments, shortened 12 paths and cut 7 square corners into
45 degree bends. No corner sharper than 45 degrees and no acute junction remains on any
net. Length matched copper (CK0, CK1, DQS pairs and the command/address bus) gets collinear
merges only, so the tuned lengths stay as built. One dangling via was removed. Both
silkscreen layers are empty.

KiCad 10.0.8 reports zero ERC errors, zero DRC violations, zero unconnected items and zero
differences from the schematic.

## Signal integrity

Fly-by eyes ([si-flyby.md](si-flyby.md), DDR4 command/address inputs are capacitive):

| Rate | Narrowest eye height | Narrowest eye width | CK0 pair |
| --- | ---: | ---: | --- |
| DDR4-2666 | 303 mV (A14_WE_N) | 0.67 UI | 389 mV, pass |
| DDR4-3200 | 288 mV (A8) | 0.62 UI | 332 mV, pass |

With the DRAM loading included, the largest CA to CK0 arrival skew is +9 ps (BG0 at U9),
and the smallest margin to the edge of the CA eye is 247 ps (before the per layer hop
targets and the loaded centring: +31 ps and 225 ps). The lead-ins are tuned against this
same model, so the figure shows that the tuning converged, not an independent check. What
is left is at U9: the run from U9 to the termination resistors is 5 to 16 mm long depending
on the net (11.5 and 16.8 mm on the CK0 legs), and the shorter ones make U9 a little late.

KiSI screening with its linear DDR4 profiles:

| Class | Green | Yellow | Red |
|---|---:|---:|---:|
| Data | 10 | 62 | 0 |
| DQS | 6 | 2 | 0 |
| Command/address | 0 | 0 | 27 |
| Clock | 0 | 0 | 1 |

The command/address and clock rows are red because KiSI's `ddr4_ca` profile puts a 39 ohm
receiver at every DRAM, which DDR4 does not have on command/address; see
[si-report.md](si-report.md). The worst crosstalk in the KiSI scan is 0.25 % NEXT.

A clean DRC and these screens do not characterize operation at 2666 or 3200 MT/s.
