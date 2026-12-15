# Preliminary signal integrity

This screening uses KiSI and an independent 2D electrostatic model in scikit-fem, as in the RadioDesk review. The board remains an engineering draft. Open connections, uncoupled clock and strobe paths, and an unverified manufacturing stackup prevent channel sign-off.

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
```

The Python model requires NumPy and scikit-fem. The KiSI script writes the configuration check, impedance overview, channel screening, and crosstalk scan as JSON. Its built-in profiles use 6400 MT/s and linear endpoints. The CA profile is only a geometry screen. Complete receiver checks require the routed fly-by chain, package and controller models, and rank-specific terminations.

A differential reroute should couple CK and DQS through the transitions and tune the two conductors together. Check delay at each CA load relative to its local CK. A field-solver result on a partially routed path cannot characterize the end-to-end eye.

[AMD UG863 DDR5 physical design guidance](https://docs.amd.com/r/en-US/ug863-versal-pcb-design/Physical-Design-Rules-for-DDR5-Signals) · [KiSI model documentation](https://github.com/riehlies/kisi/blob/main/docs/models.md)
