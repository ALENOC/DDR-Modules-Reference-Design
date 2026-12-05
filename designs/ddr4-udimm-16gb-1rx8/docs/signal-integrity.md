# Signal integrity

Summary of the signal integrity screening of the routed 16 GB module. Three tools feed it,
all run by `scripts/build.sh` on the board it generates:

- `scripts/si_flyby.py`: a fly-by channel model of every command/address net and the CK0 pair,
  built from the copper of each section between two DRAMs (`flyby_sections.py`). The tables are
  in [si-flyby.md](si-flyby.md).
- `scripts/si_report.py`: KiSI (2D field solver impedance, lane channel check with its DDR4
  interface profiles, crosstalk scan). The tables are in [si-report.md](si-report.md), the raw
  output in [si/](si/).
- `scripts/si_figures.py`: the figures below.

This is an engineering screen before fabrication. It uses no measured stackup, no IBIS models
of the DRAM or the controller, no jitter, no crosstalk in the eyes and no power integrity. It
is not a JEDEC compliance test and does not replace measurements on a built module.

## Results

| Item | Method | Result | Screen | Verdict |
| --- | --- | --- | --- | --- |
| Command/address eyes, DDR4-2666 | fly-by model | 303 mV, 0.67 UI (A14_WE_N at U1) | 200 mV, 0.5 UI | pass |
| Command/address eyes, DDR4-3200 | fly-by model | 288 mV, 0.62 UI (A8 at U2) | 180 mV, 0.5 UI | pass |
| CK0 differential, 1.333 GHz | fly-by model | 389 mV (U7), 0.63 of the half period | 200 mV, 0.5 | pass |
| CK0 differential, 1.6 GHz | fly-by model | 332 mV (U8), 0.64 of the half period | 180 mV, 0.5 | pass |
| CA to CK0 arrival skew, loaded | fly-by model | +9 ps worst (BG0 at U9), smallest margin 247 ps | margin above 0 | pass |
| DQS intra pair skew | KiSI lane check | 0.13 to 1.5 ps | 15.6 ps | pass |
| DQ and DM lanes (72), 3.2 Gbit/s | KiSI lane check | eye height 0.82 to 0.91, width 0.94 to 1.0 UI | 0.65, 0.5 UI | pass (yellow: impedance window) |
| Crosstalk | KiSI scan | 0.25 % NEXT worst (A7 from A1) | 1 % | pass |

## Stackup and impedance

Eight layers: signal on F.Cu, In2, In4, In5 and B.Cu, ground on In1 and In6, VDD with a VTT
island on In3 (see [stackup-and-rules.md](stackup-and-rules.md)). KiSI field solver values for
the routed 0.10 mm tracks, used by the fly-by model:

| Layer | Impedance | Delay | Carries |
| --- | ---: | ---: | --- |
| F.Cu, B.Cu | 61 ohm | 6.06 ps/mm | data lanes, DQS pairs, VPP, VREFCA, part of the CA lead-ins |
| In2.Cu | 49 ohm | 6.95 ps/mm | CK0 pair and 9 command/address nets (hops and lead-ins) |
| In4.Cu, In5.Cu | 53 ohm | 7.00 ps/mm | 19 command/address nets (hops and lead-ins) |

The stackup is not a fabricator's controlled impedance build. Confirm materials and
impedances with the fabricator before the numbers here are taken as final.

## Command/address fly-by

The model cascades lossy RLGC line sections per routed layer run, 0.3 pF per via, 1.2 pF DRAM
input plus 0.25 pF pad and fan-out at every DRAM, 39 ohm to VTT after U9 (36 ohm per leg on
CK0), and a 34 ohm driver behind a 45 ohm motherboard trace (500 ps, 1 dB at Nyquist) with a
150 ps edge. The eye is the worst case (peak distortion) eye at every DRAM ball. Screen: eye
height at least twice the JESD79-4 AC input level and width at that height at least 0.5 UI.
1.2 pF is above the data sheet limit of the CA input capacitance, so the eyes are on the safe
side.

The figures show the net with the smallest eye at each rate, at its worst DRAM: PRBS7 traces
built from the pulse response, the worst case opening (green) and the screen (red).

![Worst command/address eye at DDR4-2666](images/si-eye-2666.svg)

![Worst command/address eye at DDR4-3200](images/si-eye-3200.svg)

The same model with a 39 ohm resistive load at every DRAM, which is how KiSI's generic
`ddr4_ca` profile treats a receiver, closes the eye at the far DRAMs. DDR4 command/address
inputs have no on die termination, so that case does not apply; it explains why the KiSI
command/address and clock rows are red (see [si-report.md](si-report.md)).

RESET_N and ALERT_N follow the same chain without termination and are slow signals; they are
not part of the eye check.

## Command/address timing against CK0

With 1T timing the controller centres command/address on the clock at the contacts, so what
matters at each DRAM is the arrival of every CA net minus the arrival of CK0, with the DRAM
loading included. The hops of In4 and In5 (53 ohm) are slower than the clock hop on In2
(49 ohm) once every DRAM adds its capacitance, so with hops of equal length the skew grew
along the chain to +31 ps at U9.

The hops are now matched in loaded delay: the In4 and In5 hops are 0.968 of the clock hop
(10.93 mm against 11.29 mm). The contact to U1 lead-ins then move each net by what centres its
loaded skew over U1 to U9. The largest skew left is +9 ps, at U9, where the run to the
termination resistors differs between nets (5 to 16 mm). Against half the CA eye width at
DDR4-2666 that leaves at least 247 ps of margin.

![Loaded CA to CK0 arrival skew at every DRAM](images/si-ca-skew.svg)

The lead-ins are tuned with this same model, so the figure shows that the tuning converged,
not an independent check. The arrival is the half way crossing of the step response.

## DQS pairs

On every DRAM the DQS_P ball sits above DQS_N while at the contacts DQS_P lies right of DQS_N,
so the two legs cross: DQS_P passes over DQS_N on In4 for 2.0 to 3.5 mm, with one more via,
and is the slower leg. The first routing pass left up to 20 ps between the legs. `scripts/dqs_skew.py` lengthens DQS_N
with one or two bumps on B.Cu, with a per pair trim measured with KiSI (`dqs-tune.json`).

![DQS intra pair skew, first routing pass and current board](images/si-dqs-skew.svg)

KiSI's `kisi net` reads at most 0.14 ps between the legs; its lane check, which adds the
connector model, reads 0.13 to 1.5 ps. Two pairs are yellow on impedance only (mean 86 to
93 ohm against the 72 to 88 ohm window of the profile).

## Data lanes

All 72 DQ and DM lanes pass the eye criteria of KiSI's `ddr4_dq` profile at 3.2 Gbit/s (eye
height 0.82 to 0.91 against 0.65, width 0.94 to 1.0 UI against 0.5). 62 lanes are yellow
because the mean impedance along the lane (41 to 59 ohm) sits above the 36 to 44 ohm window
of the profile; two of them (DQ10, DQ19) also have a return loss just under 10 dB (9.0 dB
worst).

## Crosstalk

The KiSI scan flags couplings from 1 %. None reaches it: the worst is 0.25 % NEXT and 0.07 %
FEXT on A7 from A1. On the inner layers no VPP or VREFCA track runs within 0.45 mm (centre to
centre) of another net.

## Open points

- Simulate command/address, CK0 and a data byte with the IBIS models of the DRAM and of a
  controller, including package parasitics and the motherboard channel of the target host.
- Add crosstalk and jitter to the eyes; check the VTT island and VREFCA noise (power
  integrity is not covered).
- Measure the fabricated stackup (TDR coupons) and adjust the field solver inputs.
- On the built module: margin tests with the host (memory training results, stress tests at
  2666 and 3200).
