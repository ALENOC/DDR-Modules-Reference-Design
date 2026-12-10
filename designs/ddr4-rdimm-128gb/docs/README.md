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

## Verified status (dual-branch pass, commit on feat/ca-fanout-reorg)
- Routing: 1522 of 2047 segments routed (74.4 %), 32342 tracks, 241 new vias.
  Previous single-chain topology: 1002 of 1969 (50.9 %), 1 of 24 chains complete.
- Fly-by chains: 24 CA nets x 2 branches = 48 branch chains; 34/48 intact after the
  router (17 nets complete on both branches); 29/48 have a complete copper path in the
  SI extraction, the other 19 carry open hops (listed by flyby_sections.py).
- DRC (kicad-cli pcb drc): 199 via_dangling + 499 unconnected pads, 0 footprint errors;
  unchanged from the pre-reorg baseline (199 + 499), 0 clearance / shorting /
  track_dangling / copper-edge violations in both.
- PDN (si_pdn.py): VDD peak |Z| 10.5 mOhm @ 99.5 MHz against the 50 mOhm target --
  unchanged by the reorg.
- J1 coverage: unchanged from the pre-reorg board under every counting metric
  (226/288 pad-copper contact, 257/288 net-level connectivity).
- Fly-by CA eye (si_flyby.py, 29 complete branch chains): FAIL at both rates
  (-470 mV worst at DDR4-2666, -509 mV at DDR4-3200) -- honest screening result on
  the routed copper; the mask needs 2 x AC level and 0.5 UI.
- KiSI lane check (si_report.py): see si-report.md; the generic CA/CK profile verdicts
  are excluded from sign-off (39 ohm per receiver vs the board's high-Z CA inputs).

Pre-production screening only: no measured stackup, no IBIS, no jitter/crosstalk in the eyes.
