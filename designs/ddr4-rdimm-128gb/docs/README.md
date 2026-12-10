# DDR4 RDIMM 128GB Reference Design

## Topology
Micron MTA72ASS16G72PSZ-3S2B1: 36x MT40A8G4 (32Gb 2H 3DS x4), 2 package ranks x 2 logic ranks (C0), 4RCD0232K, no data buffers.

CA fan-out is the RDIMM dual-branch topology centred on the register: U1 sits in the
central bay and drives, for each of the 24 command/address nets, two symmetric fly-by
branches -- one through the chip columns left of the bay (lanes 0..3 plus the left ECC
chip), one through the columns right (lanes 4..7 plus the right ECC chip). Each branch
has 19 nodes (U1 plus 18 chips) and serpentines column by column from the register
outward, so no chain crosses the field any more: the longest branch hop is ~19 mm
against the ~65 mm cross-field traversal of the previous single-chain topology.
`design.ca_branches()` is the single source of truth; route.py wires one branch chain
at a time and flyby_sections.py / si_flyby.py model each branch separately.

## Stackup
12 copper layers, 1.40 mm board: eight signal layers (F.Cu, In2, In3, In5, In6, In8, In9,
B.Cu) carry the routing; In1/In7 are GND planes and In4/In10 are VDD planes, so every
signal layer has a plane reference on one side. Impedance-controlled 0.1 mm tracks:
F/B 62.76 ohm at 5.96 ps/mm, inner striplines ~48 ohm at 7.08 ps/mm (KiSI field solver).

## Ballout
DDR4RCD02 253-ball FCBGA, 15x20 grid per JESD82-31A.01 Table 20.

Note: Ballout reconstruction from PDF text extraction is unreliable ("/" multi-row labels garbled). Pin table derived with uncertainties.

## Build
- scripts/gen_spd.py: SPD EEPROM bytes
- scripts/gen_schematic.py: KiCad schematic
- scripts/gen_pcb.py: KiCad PCB layout (fan-out, corridor pass, planes)
- scripts/route.py: grid router (comb, DQ bus, CA branch-chain passes, retry/rip-up)
- scripts/flyby_sections.py, si_flyby.py, si_pdn.py, si_report.py, si_figures.py: SI suite
- scripts/build.sh: orchestrate build

## Verified status (dual-branch pass + two targeted CA hop closes)
- Routing: 1531 of 2047 segments routed (74.8 %), 516 open, 33005 router tracks, 260
  router vias -- the base dual-branch pass routed 1522/2047 (5ee732b); two targeted
  close-outs of the open CA branch hops on the routed board added 5 + 4 hops (every
  commit through the exact copper check, 0 rejected in both runs). Previous
  single-chain topology: 1002 of 1969 (50.9 %).
- Fly-by chains: 24 CA nets x 2 branches = 48 branch chains; 32/48 have a complete copper
  path in the SI extraction (29 -> 31 -> 32 across the two closes), the other 16 carry
  open hops (listed by flyby_sections.py; the DBG bank-group nets hold the bulk of them).
- DRC (kicad-cli pcb drc, re-run after the close-out): 199 via_dangling + 499 unconnected
  pads, unchanged from the pre-reorg baseline; 0 footprint errors and 0 violations of
  clearance, shorting, track_dangling, copper_edge_clearance, holes_co_located and
  schematic parity.
- PDN (si_pdn.py): VDD peak |Z| 10.5 mOhm @ 99.5 MHz against the < 50 mOhm target --
  unchanged by the reorg and by the close-out.
- J1 coverage: unchanged from the pre-reorg board under every counting metric
  (257/288 net-level connectivity, 226/288 pad-copper contact).
- KiSI lane check (si_report.py): see si-report.md; the generic CA/CK profile verdicts
  are excluded from sign-off (39 ohm per receiver vs the board's high-Z CA inputs).

## Known residuals (open after this pass)
- Fly-by CA eye margin still negative in the as-populated screening: -519 mV worst at
  DDR4-2666 and -580 mV at DDR4-3200 (CKE0/L, si_flyby.py). Diagnosis and the measured
  trade-off analysis are in [ca-eye-tradeoff.md](ca-eye-tradeoff.md): the far-end
  termination study passes the mask on the same copper (+345 mV / 0.62 UI at 2666,
  +312 mV / 0.56 UI at 3200), and the VTT net is already on the board from the edge
  connector (J1 pins 77/221) -- no pinout change needed. A copper-length cap alone is
  ruled out by measurement: the eye never opens at any length down to the ~151-154 mm
  geometric bound. Recommendation: populate 48 x 39 ohm to VTT (Option A).
- 16 of the 48 branch chains still carry open hops in the SI extraction (516 open
  segments overall); flyby_sections.py lists them per net and branch, the DBG
  bank-group nets hold the bulk of the remainder.
- The 199 via_dangling and 499 unconnected DRC items are the fan-out/plane artifacts of
  the unrouted remainder and predate this pass unchanged.

Pre-production screening only: no measured stackup, no IBIS, no jitter/crosstalk in the eyes.
