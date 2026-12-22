"""Clean the nets on which the routing passes left doubled copper, tails past a via or steps.

Runs ddrgen/tidy.py on these nets only, so that the matched nets keep their lengths, and replaces a doubled GND
connection next to the PMIC. usage: tidy_board.py <board.kicad_pcb>"""
import os
import shutil
import sys
import tempfile

import design as D  # noqa: F401  sets the path of ddrgen
import pcbnew as P
from ddrgen import tidy

FIRST = """
    ALERT_N CA11_A CA11_B CA12_B CA5_A CA5_B CA6_A CA7_A CA7_B CA8_A CA8_B CS1_A_N CS1_B_N
    DM0_A_N DQ0_A DQ15_A DQ15_B DQ17_B DQ22_A DQ23_A DQ30_A DQ31_A DQ6_B DQ7_A DQ7_B DQ9_A DQS0_A_N DQS0_B_N
    DQS1_A_N DQS1_B_N DQS2_A_N DQS2_B_N DQS3_A_N DQS3_B_N RESET_N ZQ_A0_R0 ZQ_A1_R0 ZQ_A2_R0 ZQ_A3_R0
    ZQ_B0_R0 ZQ_B1_R0 ZQ_B2_R0 ZQ_B3_R0""".split()
PAIRS = ["DQS%d_%s_P" % (i, c) for i in range(4) for c in "AB"]
SECOND = """
    CA11_A CA11_B CA7_B CA8_B CS1_A_N DM0_A_N DQ15_A DQ22_A DQ6_B DQS0_A_N DQS0_B_N DQS1_A_N
    DQS1_B_N DQS2_A_N DQS2_B_N DQS3_A_N DQS3_B_N""".split()
GND_OLD = {((116.3, 59.4), (116.4, 59.3)), ((116.4, 59.3), (116.6, 59.3)), ((116.6, 59.3), (116.7, 59.2))}
GND_TWICE = ((116.3, 59.4), (116.3, 59.6))


def ends(t):
    return tuple(sorted((round(p.x / 1e6, 3), round(p.y / 1e6, 3)) for p in (t.GetStart(), t.GetEnd())))


def gnd(path):
    b = P.LoadBoard(path)
    gone = [t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK" and t.GetNetname() == "GND" and
            t.GetLayer() == P.F_Cu and ends(t) in GND_OLD]
    twice = [t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK" and t.GetNetname() == "GND" and
             t.GetLayer() == P.F_Cu and ends(t) == GND_TWICE]
    if len(gone) != 3:
        return
    w = gone[0].GetWidth()
    for t in gone + twice[1:]:
        b.Delete(t)
    t = P.PCB_TRACK(b)
    t.SetStart(P.VECTOR2I(116700000, 59200000))
    t.SetEnd(P.VECTOR2I(116700000, 59400000))
    t.SetWidth(w)
    t.SetLayer(P.F_Cu)
    t.SetNet(b.FindNet("GND"))
    b.Add(t)
    P.ZONE_FILLER(b).Fill(b.Zones())
    P.SaveBoard(path, b)


def main(path):
    base = os.path.splitext(path)[0]
    with tempfile.TemporaryDirectory() as tmp:
        for ext in (".kicad_pcb", ".kicad_pro", ".kicad_dru"):
            shutil.copy(base + ext, os.path.join(tmp, "a" + ext))
        a = os.path.join(tmp, "a.kicad_pcb")
        tidy.main(a, a, only=set(FIRST + PAIRS), budget=0.2)
        tidy.main(a, a, only=set(SECOND + PAIRS), budget=0.3)
        shutil.copy(base + ".kicad_pro", os.path.join(tmp, "a.kicad_pro"))
        gnd(a)
        shutil.copy(a, path)


if __name__ == "__main__":
    main(sys.argv[1])
