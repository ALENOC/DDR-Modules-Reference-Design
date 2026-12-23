# How the board was routed

`build.sh` places the parts and routes all 1357 hops with a negotiated router (`route.py`, `negotiate.py`). The board in
`hardware/` went on from there with passes that start from the finished board and keep a step only when every moved
track passes the exact clearance check. Each pass was merged and checked with a fresh KiCad DRC run.

| Pass | Script | What it changed |
| --- | --- | --- |
| Close the last open hop | `ca_optimize.py --open` | QB_A16 |
| Shorten command/address detours | `ca_optimize.py --first` | hops that ran up to 40 mm instead of 13 mm |
| Shorten stubs | `ca_optimize.py --unstub` | copper shared by the way into a DRAM and the way out |
| Visit the two DRAMs of a column in the better order | `ca_optimize.py --swap` | QA_C0 and QB_C1, 98 mm less copper |
| Give the detours to nets with timing to spare | `ca_slack.py`, `ca_optimize.py --slack` | QA_A0, QA_A12 |
| Match P and N of the clock pairs | `ca_optimize.py --clock` | Y0 to Y3 |
| Two more ground planes | `to14.py` | 12 to 14 layers, the eight signal layers keep their copper |
| Move nets away from parallel and facing neighbours, rebuild QA_A12 and QB_A14, shorten the clock legs and the late nets | local scripts, not in the repository | largest crosstalk sum of a net from 77 % to about 14 % of a swing |
| Ground vias next to layer changes | `gnd_stitch.py` | 36 vias |
| Clean geometry | `common/tools/ddrgen/tidy.py --chains` | copper on top of copper, tails, loops and steps removed, 48749 to 22404 items |
| New topology for 28 command nets | local scripts, not in the repository | a trunk with a short branch to the front and the back DRAM, instead of both DRAMs in series. 71 branch vias added |
| Close the last conflicts | local scripts, not in the repository | the board stays free of conflicts, open hops go in one at a time and push out what is in their way |
| Join copper of a net that touched itself, then clean it | `tidy.py`, local scripts | 13 rings to none, reference and SPD supply nets included |
| Shorten the long leg of four strobe pairs | local scripts, not in the repository | DQS6, 9, 11 and 12, largest P to N difference from 22 to 10.4 mm |
| Part values, module name, wider VTT feed and rail | `finish_board.py` | 64 terminations from 39 to 28.7 ohm, five VTT feed vias instead of one |

These passes depend on the board they start from and were run one after the other by hand, so the KiCad board file is
the source of the routing, not the output of one command. `hardware/routed_chains.json` holds the distance order of
the DRAMs on every net, read from the copper by `chain_order.py`. `build.sh` refuses to overwrite the board unless `REROUTE=1` is set.
