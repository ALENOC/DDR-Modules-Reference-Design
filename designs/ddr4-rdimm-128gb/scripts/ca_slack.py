"""Length budget of every command/address net from its timing window.

For each card side and register output group (the register can delay a group as a
whole) the CA eyes are laid over the clock of each DRAM, as in si_overclock.py. A net
whose latest opening edge leaves room may grow, one that closes the common window has
to shrink. Result: {net: mm}, positive = copper it may still take, negative = too long.

Usage: ca_slack.py <sections.json> <out.json> [MT/s] [margin ps]"""
import collections
import json
import sys

import si_overclock as O

PS_PER_MM = 8.5      # loaded line, stripline delay plus the DRAM inputs


def windows(data, mt):
    ck = O.ck_arrivals(data, mt, O.V_NOM)
    rows, _w = O.ca_eyes(data, mt, O.V_NOM, 2)
    w = {}
    for net, side, ref, _h, _wd, a, b, _t, _ok, _dc in rows:
        t = ck[ref][1]
        lo, hi = w.get((net, side), (-1e9, 1e9))
        w[net, side] = (9e9, -9e9) if a is None else (max(lo, a - t), min(hi, b - t))
    return w


def main(src, dst, mt=3600, margin=80.0):
    w = windows(json.load(open(src)), mt)
    need = O.TIS_TIH.get(mt, 105)
    ends = collections.defaultdict(list)
    for (net, side), (lo, hi) in w.items():
        ends[side, O.group_of(net)].append(hi)
    # the early edge is set by the first DRAMs and does not depend on detours: use the
    # typical value of the group, not the one net with a dip in its eye
    lim = {k: sorted(v)[len(v) // 4] - need - margin for k, v in ends.items()}
    out = {}
    for (net, side), (lo, hi) in w.items():
        out[net] = round((lim[side, O.group_of(net)] - lo) / PS_PER_MM, 1)
    json.dump(out, open(dst, "w"), indent=1)
    for net in sorted(out, key=out.get):
        if out[net] < 8:
            print("%-9s %+6.1f mm" % (net, out[net]))
    print("%d nets with room, %.0f mm in total" % (sum(v > 0 for v in out.values()), sum(v for v in out.values() if v > 0)))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], *(float(v) if i else int(v) for i, v in enumerate(sys.argv[3:5])))
