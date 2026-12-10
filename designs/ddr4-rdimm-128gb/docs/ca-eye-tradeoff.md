# CA eye trade-off: far-end termination (A) vs copper-length reduction (B)

Measured on the routed dual-branch board at commit state after the targeted CA hop
close (32/48 branch chains complete). All numbers below come from real runs of the
fly-by model (`ddrgen.si.flyby` on the extracted board copper, `scripts/si_flyby.py`)
and board/netlist queries -- no estimated values.

## Baseline facts (measured)
- 24 CA nets x 2 symmetric branches; routed branch copper 138-203 mm, mean ~168 mm.
- Geometric lower bound (straight hops between consecutive fan-out sites in branch
  order): ~151-154 mm on the two worst branches (DA4/R 151 mm, CKE0/L 154 mm), so the
  router detour overhead is ~1.35x, not unbounded.
- As-populated eye (open far end, 18 high-Z inputs per branch): worst -519 mV at
  DDR4-2666, -580 mV at DDR4-3200 (CKE0/L). Mask: 2 x AC level and 0.5 UI.
- Diagnosis (si-flyby.md): the unterminated far end reflects almost fully; stubs move
  the worst eye by < 5 mV; the input load (1.2 pF + 0.5 pF per DRAM) is fixed by JEDEC.

## Option A -- VTT rail + 39 ohm termination on the 48 branch ends
Key finding from the netlist/board query: **the VTT net already exists on this board.**
The 288-pin edge connector carries VTT on pins 77 and 221 (`ddr4_udimm_288`), design.py
maps them to the VTT net, and the board has the net with 3 landing tracks from J1. No
VTT ball is needed on the RCD02 (253-ball, no VTT) or the x4 DRAM (no VTT): each
termination is a 39 ohm 0402 from the branch-end fan-out site to the VTT net, so no
pinout or ballout change anywhere.
- BOM: 48 x 39 ohm 1 % 0402 (or 12 x 4-element arrays). Power: worst-case DC
  (1.2 - 0.6) V / (34 + 39) ohm = 8.2 mA per net, 0.39 A total if all 48 are high
  simultaneously; ~2.6 mW per resistor -- thermally negligible.
- PCB: the branch ends sit at the outer lane columns (lane 0 / lane 7) at existing
  fan-out via sites; each termination adds one 0402 and a short link to a VTT via.
  The VTT distribution from J1 pins 77/221 to 48 points is the main layout work
  (outer-layer island or star links), placed by the same exact-copper-check router.
- PDN: the VDD PDN model is untouched (VTT is a separate rail; no VDD plane or
  decoupling change) -- peak stays 10.5 mOhm @ 99.5 MHz.
- SI (measured, same routed copper): +345 mV / 0.62 UI at DDR4-2666 and +312 mV /
  0.56 UI at DDR4-3200 -- both pass the 2 x AC / 0.5 UI mask (si-flyby.md
  termination study). Timing: the 39 ohm to VTT does not change the fly-by arrival
  order; the resistive load adds negligible delay at these edges.

## Option B -- tighter CA length constraint (no VTT)
Length-scaling sweep of the fly-by model on the two worst branches (all runs scale
together, far end open):

| Branch | k=1.00 | k=0.75 | k=0.50 | k=0.40 | k=0.30 |
|---|---|---|---|---|---|
| CKE0/L, 213 mm (bound 154) | -519 mV | -443 mV | -382 mV | -362 mV | -377 mV |
| DA4/R, 203 mm (bound 151) | -470 mV | -415 mV | -424 mV | -361 mV | -353 mV |

(cells are worst eye at DDR4-2666, mV; DDR4-3200 behaves the same way: -403 to -580 mV
across the whole sweep). **Even at k = 0.3 -- 61-64 mm, below the geometric lower
bound -- the eye stays -353 to -415 mV and never opens.** The peak-distortion closure
is dominated by the 18 distributed capacitive inputs plus the full open-end reflection,
which is near length-independent over 60-210 mm. Length reduction alone cannot pass
the mask; a length cap would only reduce detour overhead (168 -> ~152 mm mean) and
free CA corridor congestion -- it does not close the eye at either rate. Side effects:
shorter CA detours slightly relieve the corridors the DQ bus pass already owns, and
the 45 remaining open hops (mostly the DBG bank-group nets) failed even with the
escalated all-layer search, so a length cap does not obviously close them either.

## Comparison

| Aspect | A: VTT + 39 ohm x48 | B: length cap only |
|---|---|---|
| Eye at 2666 / 3200 | +345 mV / 0.62 UI, +312 mV / 0.56 UI -- pass | -353 to -580 mV at every length -- fail |
| Pinout / ballout | unchanged (VTT already on J1 77/221) | unchanged |
| BOM / area | 48 x 0402, ~2.6 mW each; negligible area | none |
| PCB / routing work | VTT distribution + 48 termination links (bounded, exact-check routed) | re-route with length caps (global, disrupts the clean DRC state) |
| PDN | unchanged (10.5 mOhm @ 99.5 MHz) | unchanged |
| Current / thermal | +0.39 A worst-case DC on VTT, negligible heat | none |
| Residual open hops | not addressed directly | not closed by measurement either |
| Risk / feasibility | medium-low: one new distribution + population | low effort, but does not achieve the goal |

## Recommendation
**Option A.** The termination is the only measured fix for the CA eye, the VTT net is
already on the board from the edge connector, and the work is bounded (distribution +
48 resistors) without touching pinouts, the PDN or the DRC-clean state. Option B is
ruled out by measurement: the eye never opens at any length down to the geometric
bound. Note for context: the 2 x AC / 0.5 UI mask is this project's conservative
screening criterion; JEDEC DDR4 CA compliance is an AC-timing (setup/hold) check, which
the fly-by arrival skew data can be reduced to separately -- but on the screening mask
adopted here, termination is required.
