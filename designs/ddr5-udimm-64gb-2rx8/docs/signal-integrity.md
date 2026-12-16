# Preliminary signal integrity

This screening uses KiSI and an independent 2D electrostatic model in scikit-fem, as in the RadioDesk review. The board is now fully routed (0 unconnected items, see [the DRC report](drc.rpt)), so the routing-level screening below runs on the complete netlist. The board remains an engineering draft. Uncoupled clock and strobe paths, command/address crosstalk, and an unverified manufacturing stackup prevent channel sign-off. The full KiSI screening results are in [si-report.md](si-report.md).

## Routing-level screening results

The KiSI field solver covered 100% of the routed length (510 field-solved cross sections). Per net class, against the kisi.json targets:

| Class | nets | target | within 5% | worst Z mean | check verdict (g/y/r) |
|---|---|---|---|---|---|
| DDR5_DATA | 72 | 40 ohm | 23% | 50 ohm | 0 / 68 / 4 |
| DDR5_DQS (diff) | 16 | 75 ohm | 0% | 103 ohm | 0 / 7 / 1 |
| DDR5_CK (diff) | 8 | 75 ohm | 0% | 90 ohm | 0 / 1 / 3 |
| DDR5_CA | 30 | 40 ohm | 67% | 48 ohm | 0 / 0 / 30 |

The differential CK and DQS legs are not coupled, so they sit 90 to 103 ohm against the 75 ohm target; the largest CK intra-pair skew is 9.9 mm (about 59 ps, CK1_A). The command/address buses dominate the crosstalk victims (CA12_A at 9.4% NEXT and 10.4% FEXT against CA10_A, 40 critical channels above 1%). The all-red CA row is a geometry screen: the generic KiSI CA profile does not model the DDR5 fly-by topology or the high-impedance CA receivers. Remediations are a coupled CK/DQS reroute with length tuning and a wider CA lane pitch or a ground between aggressor and victim. Details, tables, and the pending IBIS eye work are in [si-report.md](si-report.md).

## Fly-by timing and PDN screening

Two geometry-based analyses complete the pre-IBIS picture, both extracted from the routed board and the BOM without touching the PCB:

- [si-flyby.md](si-flyby.md): per-net arrival times from the J1 edge connector to every DRAM tap for CK0/CK1 (P/N), CA0..CA12 and CS0/CS1, with per-DRAM CA-vs-CK skew, CK P/N intra-pair skew and rank-to-rank CK deviation. The CK0_A/CK0_B P traces detour between adjacent taps (within-net spread up to 430 ps), while the N traces hop evenly; CA per-DRAM spread stays near 100-125 ps, comfortably under one UI at 6400 MT/s.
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
