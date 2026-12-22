# Signal integrity overview

| Question | Report |
|---|---|
| Do the CA, clock and data eyes open at DDR5-5600? | [si-eye.md](si-eye.md) |
| How far does the channel go above that? | [overclocking.md](overclocking.md) |
| When do CA, CS and CK arrive at each DRAM? | [si-flyby.md](si-flyby.md) |
| Impedance, channel screen and crosstalk (KiSI field solver) | [si-report.md](si-report.md) |
| Supply impedance | [si-pdn.md](si-pdn.md) |

The KiSI command/address verdicts are red because its generic profile puts a fixed termination on every
DRAM. The eyes in si-eye.md use the real topology: high impedance inputs, on-die termination at the end of
the chain, and the capacitance and mask limits of the fitted DRAM.

## Cross-section correction

Nominal layer geometry assumes FR-4 Dk 4.1, 35 um outer copper, 17 um inner copper and 10 um solder mask. The 1.25 mm stackup (inside the JESD308 UDIMM 1.27 mm +/- 0.10 mm spec) keeps the thin dielectrics close to the signal layers and uses a separate VPP plane. The PCB fabricator must approve the actual dielectric constructions, finished thickness, and impedance tolerances.

| 0.10 mm trace | Original plane spacing | Corrected spacing | Original SE | Corrected SE | Corrected pair, 0.125 mm gap |
|---|---|---|---:|---:|---:|
| F.Cu / B.Cu | 0.066 mm | 0.052 mm | 46.6 ohm | 40.5 ohm | 73.7 ohm |
| In2.Cu / In7.Cu | 0.105 + 0.170 mm | 0.075 + 0.115 mm | 50.2 ohm | 41.2 ohm | 77.3 ohm |

The figures come from the scikit-fem model at a 0.0075 mm mesh step. It represents the two traces in an ideal uniform cross-section. Vias, antipads, return transitions, and adjacent aggressors require board extraction. The single-ended and differential screening targets are 40 ohm and 75 ohm.

## Reproduce

From the design directory:

```sh
python3 scripts/si_cross_section.py --step 0.0075 --baseline
python3 scripts/si_cross_section.py --step 0.0075
python3 scripts/si_cross_section.py --step 0.0075 --gap 0.125
KISI=/path/to/kisi.mjs ./scripts/run_si.sh
python3 scripts/si_report.py
python3 scripts/flyby_timing.py
python3 scripts/si_eye.py
python3 scripts/si_overclock.py
python3 scripts/pdn_analysis.py
```

The Python model requires NumPy and scikit-fem. The KiSI script writes the configuration check, impedance overview, channel screening, and crosstalk scan as JSON. Its built-in profiles use 6400 MT/s and linear endpoints. The CA profile is only a geometry screen. Complete receiver checks require the routed fly-by chain, package and controller models, and rank-specific terminations.

A differential reroute should couple CK and DQS through the transitions and tune the two conductors together. Check delay at each CA load relative to its local CK. A field-solver result on a partially routed path cannot characterize the end-to-end eye.

[AMD UG863 DDR5 physical design guidance](https://docs.amd.com/r/en-US/ug863-versal-pcb-design/Physical-Design-Rules-for-DDR5-Signals) · [KiSI model documentation](https://github.com/riehlies/kisi/blob/main/docs/models.md)
