# Preliminary signal integrity

This screening uses KiSI and an independent 2D electrostatic model in scikit-fem, as in the RadioDesk review. The board is now fully routed (0 unconnected items, see [the DRC report](drc.rpt)), so the routing-level screening below runs on the complete netlist. The board remains an engineering draft. Command/address crosstalk and an unverified manufacturing stackup prevent channel sign-off. The full KiSI screening results are in [si-report.md](si-report.md).

## Routing-level screening results

The KiSI field solver covered 100% of the routed length (606 field-solved cross sections of 822 total). Per net class, against the kisi.json targets:

| Class | nets | target | within 5% | worst Z mean | check verdict (g/y/r) |
|---|---|---|---|---|---|
| DDR5_DATA | 72 | 40 ohm | 70% | 48.0 ohm | 0 / 72 / 0 |
| DDR5_DQS (diff) | 16 | 75 ohm | 69% | 86.0 ohm | 8 / 0 / 0 |
| DDR5_CK (diff) | 8 | 75 ohm | 77% | 81.0 ohm | 3 / 1 / 0 |
| DDR5_CA | 30 | 40 ohm | 75% | 54.0 ohm | 0 / 0 / 30 |

Total verdicts: 11 green / 73 yellow / 30 red over 114 channels, with 0 red lanes on DATA, DQS and CK, and via_warning at 0 in every class. The differential CK and DQS pairs are routed coupled: outer F.Cu/B.Cu trunks at W = 0.125 mm (GAP = 0.135 mm, 0.260 mm pitch), inner In2.Cu/In7.Cu legs and the BGA DQS fanout at W = 0.115 mm, with a via-only keepout (+/-0.40 mm) under the outer DQS trunks during DQ/DM routing to keep the GND-plane antipads clear. CK reaches 77% and DQS 69% within 5% of the 75 ohm target (worst Z mean 81.0 and 86.0 ohm); all 8 DQS lanes are green (RL 11.2-14.8 dB, eye_h 0.82-0.87 UI), while CK0_A, CK1_A and CK1_B are green and CK0_B_P is yellow on return loss alone (RL 7.58 dB, Z_mean 77.0 ohm, eye_h 0.783, skew 6.5 ps). The CK leg lengths are CK0_A 71.6/70.8, CK0_B 64.8/64.0, CK1_A 69.3/69.3 and CK1_B 68.6/68.6 mm; the intra-pair P-N skew per DRAM is 0.0 ps on CK1_A/CK1_B, with a max of 6.0 ps on CK0_A and 6.3 ps on CK0_B, and the within-net spreads are 209.6 ps on CK1 and 240.6-246.2 ps on CK0. The v10 routing moves 22 of the 30 CA/CS nets inside the DRAM BGA on In2.Cu/In7.Cu (W = 0.105 mm, 0.80 mm pitch, 0.40 mm vertical taps on the 18 direct CA nets and 2.0-2.4 mm center-gap taps on CA9/CS1_N), with the remaining 8 nets at 0.80 mm pitch, shortening the CA routing from 3238 to 2683 mm (555 mm). Eight dedicated GND return vias sit on the four CK transitions and an automated post-route GND stitching pass runs within 2.3 mm of the CK transitions, dropping via_warning from 23 to 0; the outer single-ended tracks are widened to 0.120 mm. A deterministic BFS-guarded dead-end prune (`prune_safe_dead_ends` in `scripts/repair_routes.py`) removes 4 dead segments on ALERT_N and RESET_N and rolls back every removal that would disconnect a pad. The CA per-DRAM spread is 118.8-165.4 ps and t_CA - t_CK stays in -21.5 to +44.2 ps (65.7 ps span), comfortably under one UI at 6400 MT/s. Crosstalk has 24 critical channels above 1% (down from 43; worst NEXT 7.2% on DQS0_B_N from DQ4_B, worst FEXT 2.3% on DQS3_A_N from DM3_A_N; the critical CA/CA and CA/CS pairs are gone). The all-red CA row is a geometry screen: the generic KiSI CA profile does not model the DDR5 fly-by topology or the high-impedance CA receivers. The remaining remediations are keeping the DQS pairs clear of the DQ buses near the edge connector. Details, tables, and the pending IBIS eye work are in [si-report.md](si-report.md).

## Fly-by timing and PDN screening

Two geometry-based analyses complete the pre-IBIS picture, both extracted from the routed board and the BOM without touching the PCB:

- [si-flyby.md](si-flyby.md): per-net arrival times from the J1 edge connector to every DRAM tap for CK0/CK1 (P/N), CA0..CA12 and CS0/CS1, with per-DRAM CA-vs-CK skew, CK P/N intra-pair skew and rank-to-rank CK deviation. The CK within-net spreads are 209.6 ps on CK1 and 240.6-246.2 ps on CK0 after the coupled daisy-chain reroute, and the CA per-DRAM spread is 118.8-165.4 ps with t_CA - t_CK in -21.5 to +44.2 ps (65.7 ps span), comfortably under one UI at 6400 MT/s.
- [si-pdn.md](si-pdn.md): lumped+cavity PDN impedance for VDD, VDDQ and VPP (10 kHz - 1 GHz) from the decoupling BOM and the 10-layer stackup. VDD/VDDQ peak near 15 mOhm below 100 MHz against a 55 mOhm target; VPP peaks near 83 mOhm against 450 mOhm. U1/U9 (Channel A) are the farthest loads from the PMIC and the weakest points.

## Cross-section correction

Nominal layer geometry assumes FR-4 Dk 4.1, 35 µm outer copper, 17 µm inner copper and 10 µm solder mask. The 1.27 mm stackup keeps the thin dielectrics close to the signal layers and uses a separate VPP plane. The PCB fabricator must approve the actual dielectric constructions, finished thickness, and impedance tolerances.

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
