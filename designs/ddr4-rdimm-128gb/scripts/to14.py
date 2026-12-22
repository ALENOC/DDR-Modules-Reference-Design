"""Move the routed 12 layer board to the 14 layer stackup of gen_pcb.STACKUP.

The eight signal layers keep their copper. Two GND planes are added, so that every inner signal
layer except the pair In6/In7 has a plane on both sides. usage: to14.py <in.kicad_pcb> <out.kicad_pcb>"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew as P  # noqa: E402
import gen_pcb  # noqa: E402

NEW = {1: 1, 2: 2, 3: 4, 4: 5, 5: 6, 6: 7, 7: 8, 8: 9, 9: 11, 10: 12}


def main(src, dst):
    s = open(src).read()
    a = s.index("(layers")
    b = s.index("\n\t)", a)
    head, table, rest = s[:a], s[a:b], s[b:]
    ren = lambda t: re.sub(r'"In(\d+)\.Cu"', lambda m: '"In%d.Cu"' % NEW[int(m[1])], t)          # noqa: E731
    rows = [r for r in table.split("\n") if not re.search(r'"In\d+\.Cu"', r)]
    inner = ['\t\t(%d "In%d.Cu" signal)' % (2 * i + 2, i) for i in range(1, 13)]
    k = next(i for i, r in enumerate(rows) if '"F.Cu"' in r) + 1
    # KiCad numbers copper F 0, B 2, In1 4, In2 6 and so on
    table = "\n".join(rows[:k] + inner + rows[k:])
    c = rest.index("(stackup")
    depth, e = 0, c
    while True:
        depth += {"(": 1, ")": -1}.get(rest[e], 0)
        e += 1
        if depth == 0:
            break
    rest = rest[:c] + gen_pcb.STACKUP.strip() + ren(rest[e:])
    for old, new in gen_pcb.LAYER_NAMES:
        table = table.replace(old, new, 1)
    open(dst, "w").write(head + table + rest)
    b = P.LoadBoard(dst)
    ref = next(z for z in b.Zones() if z.GetNetname() == "GND" and z.IsOnLayer(P.In8_Cu) and not z.GetIsRuleArea())
    for lay, name in ((P.In3_Cu, "GND plane 3"), (P.In10_Cu, "GND plane 10")):
        z = ref.Duplicate(False).Cast() if hasattr(ref.Duplicate(False), "Cast") else ref.Duplicate(False)
        z.SetLayer(lay)
        z.SetZoneName(name)
        b.Add(z)
    P.ZONE_FILLER(b).Fill(b.Zones())
    P.SaveBoard(dst, b)


if __name__ == "__main__":
    main(*sys.argv[1:3])
