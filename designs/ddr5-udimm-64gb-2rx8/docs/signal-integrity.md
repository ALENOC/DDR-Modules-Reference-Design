# Preliminary signal integrity

This screening uses KiSI and an independent 2D electrostatic model in scikit-fem, as in the RadioDesk review. The board is now fully routed (0 unconnected items, see [the DRC report](drc.rpt)), so the routing-level screening below runs on the complete netlist. The board remains an engineering draft. Command/address crosstalk and an unverified manufacturing stackup prevent channel sign-off. The full KiSI screening results are in [si-report.md](si-report.md).

## Routing-level screening results

The KiSI field solver covered 100% of the routed length (599 field-solved cross sections of 826 total). Per net class, against the kisi.json targets:

| Class | nets | target | within 5% | worst Z mean | check verdict (g/y/r) |
|---|---|---|---|---|---|
| DDR5_DATA | 72 | 40 ohm | 77% | 44.3 ohm | 2 / 69 / 1 |
| DDR5_DQS (diff) | 16 | 75 ohm | 74% | 71.8 ohm | 8 / 0 / 0 |
| DDR5_CK (diff) | 8 | 75 ohm | 80% | 75.7 ohm | 4 / 0 / 0 |
| DDR5_CA | 30 | 40 ohm | 78% | 50.7 ohm | 0 / 2 / 28 |

Total verdicts: 14 green / 71 yellow / 29 red over 114 channels, with the only DATA red borderline (DQ7_A, eye_h 0.399 vs 0.40) and via_warning at 0 in every class. The differential CK and DQS pairs are routed coupled: outer F.Cu/B.Cu trunks at W = 0.125 mm (GAP = 0.135 mm, 0.260 mm pitch), inner In2.Cu/In7.Cu legs and the BGA DQS fanout at W = 0.115 mm, with a via-only keepout (+/-0.40 mm) under the outer DQS trunks during DQ/DM routing to keep the GND-plane antipads clear. CK reaches 80% and DQS 74% within 5% of the 75 ohm target (worst Z mean 75.7 and 71.8 ohm); all 8 DQS lanes are green (RL 11.2-14.5 dB, eye_h 0.80-0.90 UI) and all 4 CK pairs are green (CK0_B_P green at RL 15.5 dB, eye_h 0.76, skew 1.0 ps; the 7.58 dB yellow quoted in earlier README revisions did not match the committed screening JSON). The intra-pair P-N skew per DRAM peaks at 5.2 ps on CK0_A, and the within-net CK spreads are 240.6 ps on CK1 and 240.6-246.2 ps on CK0. The routing keeps 22 of the 30 CA/CS nets inside the DRAM BGA on In2.Cu/In7.Cu (W = 0.105 mm, 0.80 mm pitch, 0.40 mm vertical taps on the 18 direct CA nets and 2.0-2.4 mm center-gap taps on CA9/CS1_N), for 2487 mm of routed CA. Eight dedicated GND return vias sit on the four CK transitions and an automated post-route GND stitching pass runs within 2.3 mm of the CK transitions; the outer single-ended tracks are widened to 0.120 mm. A deterministic BFS-guarded dead-end prune (`prune_safe_dead_ends` in `scripts/repair_routes.py`) removes dead segments on ALERT_N and RESET_N and rolls back every removal that would disconnect a pad. The CA per-DRAM spread is 100.4-138.9 ps and t_CA - t_CK stays in -33.2 to +38.5 ps (71.8 ps span), comfortably under one UI at 6400 MT/s. Crosstalk has 12 critical channels above 1% (worst NEXT 3.38% on CA8_B from RESET_N, worst FEXT 2.6% on DQ6_B from DM0_B_N; the critical CA/CA and CA/CS pairs are gone). The eight DQS lanes are no longer critical: the 7.8% NEXT on DQS0_B_N from DQ4_B traced to the unshielded F.Cu J1 breakout above the In1/In8 GND pullback at y = 78.55 mm, and extending both planes under the J1 breakout — stopping at y = 80.25 mm, i.e. 0.50 mm short of the beveled card-edge ends at y = 80.75 mm (DDR5 UDIMM bisellatura; 1.00 mm at the centre edge y = 81.25 mm) — drops every DQS NEXT to <= 0.57% (DQS0_B_N 0.56%, DQS2_B_N 0.57%) with no routing changes. The all-red CA row is a geometry screen: the generic KiSI CA profile does not model the DDR5 fly-by topology or the high-impedance CA receivers. Localization (verified by controlled layer-swap runs on copies of the routed board): the coupling lives in the coplanar F.Cu J1-exit descents of the DQS lanes, not in the DRAM BGA fanout — the earlier fanout localisation and the 1.43 mm "closest coplanar approach" figure are retracted. KiSI's own per-pair output for DQS0_B_N (40 ps rise, field-solved) lists DQ4_B at 2.19 mm minimum gap / 1.175 mm parallel (NEXT 5.05%), DQ1_B at 1.34 mm / 1.175 mm (2.14%), DQ6_B at 0.51 mm / 1.45 mm (0.43%) and DM0_B_N at 0.29 mm / 1.70 mm (0.10%), summing to 7.72%; the copper-to-copper approach in the exit descents is 0.64-0.92 mm (DQS0_B_P to DQ4_B, both F.Cu). Moving the DQ4_B In7 fanout segments changes nothing (7.727% -> 7.727%), ruling the fanout out; moving the DQS0_B_N F.Cu exit stretch to the In1-shielded In2 stripline drops the pair to 0.53%, and moving all its F.Cu segments to In2 drops the total to 0.098%. The shielded-layer fix cannot be committed on the DQS side as routed copper: the N/P conductors run 0.26 mm apart and cannot each terminate in a via inside the J1 escape corridor (nearest foreign copper there is the DM0_B_N B.Cu descent, 0.17-0.43 mm from the DQS descent column); the full-build attempt produced 17 unconnected pads (DM0-3_A/B, VIN_BULK) and 225 DRC violations dominated by solder-mask bridges between the new DQS vias and the adjacent GND/DM J1 pads, and was rolled back. An aggressor-side re-layer was analysed as a fallback but the plane extension above made it unnecessary: re-layer the eight DQ exits that run coplanar beside the DQS descents (DQ4_B, DQ1_B, DQ4_A, DQ1_A, DQ20_B, DQ17_B, DQ20_A, DQ17_A) onto In2/In7 with each transition via on the net's own pad column; moving only the dominant aggressor DQ4_B off the outer layer already drops DQS0_B_N from 7.72% to 2.67%, and a sensitivity run moving all four critical DQS lanes' exits to In2 removes every DQS victim from the critical list (16 -> 12, worst NEXT becoming CA8_B <- RESET_N 3.38%) with the impedance summary unchanged. Three earlier routing-level remediations were tried and rolled back: (1) halo +/-0.70 mm with cost 6.0 at the J1 zone dropped NEXT to 7.3% and criticals 16 to 8 but added 3 borderline DATA reds (DM0_A_N, DQ15_B, DQ27_A); (2) extending the halo y-range to the J1 exit gave 7.3% with +1 dangling via and one green-to-yellow channel; (3) biasing the escape-via corner choice away from the neighbour group left 3 unconnected pads. Dynamic NEXT on a DQS strobe converts directly to sampling jitter in the byte lane (strobe nets have no equalisation), so it cannot be waived as "absorbed by training". The KiSI engine is a compiled WASM bundle (kisi.mjs exposes no readable crosstalk formulas), so these parameters come from the solver's own per-pair output and the perturbation runs. Details, tables, and the pending IBIS eye work are in [si-report.md](si-report.md).

## Fly-by timing and PDN screening

Two geometry-based analyses complete the pre-IBIS picture, both extracted from the routed board and the BOM without touching the PCB:

- [si-flyby.md](si-flyby.md): per-net arrival times from the J1 edge connector to every DRAM tap for CK0/CK1 (P/N), CA0..CA12 and CS0/CS1, with per-DRAM CA-vs-CK skew, CK P/N intra-pair skew and rank-to-rank CK deviation. The CK within-net spreads are 240.6 ps on CK1 and 240.6-246.2 ps on CK0 after the coupled daisy-chain reroute, and the CA per-DRAM spread is 100.4-138.9 ps with t_CA - t_CK in -33.2 to +38.5 ps (71.8 ps span), comfortably under one UI at 6400 MT/s.
- [si-pdn.md](si-pdn.md): lumped+cavity PDN impedance for VDD, VDDQ and VPP (10 kHz - 1 GHz) from the decoupling BOM and the 10-layer stackup. VDD/VDDQ peak near 15 mOhm below 100 MHz against a 55 mOhm target; VPP peaks near 83 mOhm against 450 mOhm. U1/U9 (Channel A) are the farthest loads from the PMIC and the weakest points.

## Cross-section correction

Nominal layer geometry assumes FR-4 Dk 4.1, 35 µm outer copper, 17 µm inner copper and 10 µm solder mask. The 1.25 mm stackup (inside the JESD308 UDIMM 1.27 mm +/- 0.10 mm spec) keeps the thin dielectrics close to the signal layers and uses a separate VPP plane. The PCB fabricator must approve the actual dielectric constructions, finished thickness, and impedance tolerances.

| 0.10 mm trace | Original plane spacing | Corrected spacing | Original SE | Corrected SE | Corrected pair, 0.125 mm gap |
|---|---|---|---:|---:|---:|
| F.Cu / B.Cu | 0.066 mm | 0.052 mm | 46.6 Ω | 40.5 Ω | 73.7 Ω |
| In2.Cu / In7.Cu | 0.105 + 0.170 mm | 0.075 + 0.115 mm | 50.2 Ω | 41.2 Ω | 77.3 Ω |

The figures come from the scikit-fem model at a 0.0075 mm mesh step. It represents the two traces in an ideal uniform cross-section. Vias, antipads, return transitions, and adjacent aggressors require board extraction. The single-ended and differential screening targets are 40 Ω and 75 Ω.

## Reproduce

From the design directory:

```sh
python3 scripts/si_cross_section.py --step 0.0075 --baseline
python3 scripts/si_cross_section.py --step 0.0075
python3 scripts/si_cross_section.py --step 0.0075 --gap 0.125
KISI=/path/to/kisi.mjs ./scripts/run_si.sh
python3 scripts/si_report.py
python3 scripts/flyby_timing.py
python3 scripts/pdn_analysis.py
```

The Python model requires NumPy and scikit-fem. The KiSI script writes the configuration check, impedance overview, channel screening, and crosstalk scan as JSON. Its built-in profiles use 6400 MT/s and linear endpoints. The CA profile is only a geometry screen. Complete receiver checks require the routed fly-by chain, package and controller models, and rank-specific terminations.

A differential reroute should couple CK and DQS through the transitions and tune the two conductors together. Check delay at each CA load relative to its local CK. A field-solver result on a partially routed path cannot characterize the end-to-end eye.

[AMD UG863 DDR5 physical design guidance](https://docs.amd.com/r/en-US/ug863-versal-pcb-design/Physical-Design-Rules-for-DDR5-Signals) · [KiSI model documentation](https://github.com/riehlies/kisi/blob/main/docs/models.md)
