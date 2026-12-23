#!/usr/bin/env python3
"""Order of the DRAMs on every register output, read from the copper of the board: nearest to the register first.

Writes hardware/routed_chains.json for flyby_sections.py. DRAMs that hang on one branch point follow each other; their
branches appear as stubs in the sections. Clocks, reset and alert keep their order. usage: chain_order.py [board]"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pcbnew as P  # noqa: E402

import si_overclock as O  # noqa: E402

HW = os.path.join(HERE, "..", "hardware")
PATH = os.path.join(HW, "routed_chains.json")


def main(board):
    b = P.LoadBoard(board)
    O.load_trees(b)
    with open(PATH) as f:
        data = json.load(f)
    n = 0
    for key, old in data["chains"].items():
        net = key.split("/")[0]
        if not re.match(r"Q[AB]_", net):
            continue
        mm = O.TREES[net]["mm"]
        new = [old[0]] + sorted(old[1:-1], key=lambda q: (round(mm[q.split("|")[0]], 3), q)) + [old[-1]]
        n += new != old
        data["chains"][key] = new
    with open(PATH, "w") as f:
        json.dump(data, f, indent=1)
        f.write("\n")
    print("order changed on %d of %d chains" % (n, len(data["chains"])))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HW, "ddr4-rdimm-128gb.kicad_pcb"))
