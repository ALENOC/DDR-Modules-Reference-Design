# Preliminary signal integrity

This screening uses KiSI and an independent 2D electrostatic model in scikit-fem, as in the RadioDesk review. The board is now fully routed (0 unconnected items, see [the DRC report](drc.rpt)), so the routing-level screening below runs on the complete netlist. The board remains an engineering draft. Uncoupled clock and strobe paths, command/address crosstalk, and an unverified manufacturing stackup prevent channel sign-off. The full KiSI screening results are in [si-report.md](si-report.md).

## Routing-level screening results

The KiSI field solver covered 100% of the routed length (500 field-solved cross sections of 651 total). Per net class, against the kisi.json targets:

| Class | nets | target | within 5% | worst Z mean | check verdict (g/y/r) |
|---|---|---|---|---|---|
| DDR5_DATA | 72 | 40 ohm | 69% | 48 ohm | 0 / 69 / 3 |
| DDR5_DQS (diff) | 16 | 75 ohm | 0% | 102 ohm | 0 / 7 / 1 |
| DDR5_CK (diff) | 8 | 75 ohm | 0% | 88 ohm | 0 / 2 / 2 |
| DDR5_CA | 30 | 40 ohm | 81% | 47 ohm | 0 / 0 / 30 |

The differential CK and DQS legs are not coupled, so they sit 88 to 102 ohm against the 75 ohm target; the CK intra-pair skew per DRAM peaks at 38.2 ps on CK1_B, with CK0_A at 22.8 ps, CK0_B at 26.9 ps and CK1_A at 7.5 ps. The command/address buses dominate the crosstalk victims (worst NEXT 7.6% and worst FEXT 2.2%, 45 critical channels above 1%). The all-red CA row is a geometry screen: the generic KiSI CA profile does not model the DDR5 fly-by topology or the high-impedance CA receivers. Remediations are a coupled CK/DQS reroute with length tuning and a wider CA lane pitch or a ground between aggressor and victim. Details, tables, and the pending IBIS eye work are in [si-report.md](si-report.md).

## Fly-by timing and PDN screening

Two geometry-based analyses complete the pre-IBIS picture, both extracted from the routed board and the BOM without touching the PCB:

- [si-flyby.md](si-flyby.md): per-net arrival times from the J1 edge connector to every DRAM tap for CK0/CK1 (P/N), CA0..CA12 and CS0/CS1, with per-DRAM CA-vs-CK skew, CK P/N intra-pair skew and rank-to-rank CK deviation. The CK within-net spreads stay near 215-236 ps after the J1 breakout keepout reroute, and the CA per-DRAM spread stays near 94-133 ps, comfortably under one UI at 6400 MT/s.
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
