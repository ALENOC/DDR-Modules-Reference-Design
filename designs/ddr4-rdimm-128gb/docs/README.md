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

## Verified status (dual-branch pass, commit 5ee732b on main)
- Routing: 1522 of 2047 segments routed (74.4 %), 525 open, 32342 tracks, 241 new vias.
  Previous single-chain topology: 1002 of 1969 (50.9 %), 1 of 24 chains complete.
- Fly-by chains: 24 CA nets x 2 branches = 48 branch chains; 34/48 intact after the
  router (17 nets complete on both branches); 29/48 have a complete copper path in the
  SI extraction, the other 19 carry open hops (listed by flyby_sections.py).
- DRC (kicad-cli pcb drc): 199 via_dangling + 499 unconnected pads, unchanged from the
  pre-reorg baseline; 0 footprint errors and 0 violations of clearance, shorting,
  track_dangling, copper_edge_clearance, holes_co_located and schematic parity.
- PDN (si_pdn.py): VDD peak |Z| 10.5 mOhm @ 99.5 MHz against the < 50 mOhm target --
  unchanged by the reorg.
- J1 coverage: unchanged from the pre-reorg board under every counting metric
  (257/288 net-level connectivity, 226/288 pad-copper contact).
- KiSI lane check (si_report.py): see si-report.md; the generic CA/CK profile verdicts
  are excluded from sign-off (39 ohm per receiver vs the board's high-Z CA inputs).

## Known residuals (open after this pass)
- Fly-by CA eye margin still negative in the screening: -470 mV worst at DDR4-2666 and
  -509 mV at DDR4-3200 over the 29 complete branch chains (si_flyby.py); the mask needs
  2 x the AC input level and 0.5 UI. Closing it needs electrical finish work --
  impedance/termination tuning of the branch chains -- not more raw routing.
- 19 of the 48 branch chains still carry open hops in the SI extraction (the router
  leaves 525 open segments overall); flyby_sections.py lists them per net and branch.
- The 199 via_dangling and 499 unconnected DRC items are the fan-out/plane artifacts of
  the unrouted remainder and predate this pass unchanged.

Pre-production screening only: no measured stackup, no IBIS, no jitter/crosstalk in the eyes.
