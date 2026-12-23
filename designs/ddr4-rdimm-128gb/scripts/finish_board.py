#!/usr/bin/env python3
"""Last steps on a routed board: part values from the design, the module name on the front, wider VTT and VPP tracks.

The zones are filled again with the rules of the project. usage: finish_board.py <routed.kicad_pcb> [out.kicad_pcb]"""
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "common", "tools"))
sys.path.insert(0, HERE)
import pcbnew as P  # noqa: E402

import design as D  # noqa: E402
from ddrgen import label, widen  # noqa: E402

HW = os.path.join(HERE, "..", "hardware")
LABEL = [("DDR4 RDIMM 128GB", 1.6, 0.28, 116.675, 74.7), ("2S4Rx4  ECC REGISTERED", 0.9, 0.15, 116.675, 76.6)]
FEED = [(118.4, 77.35), (118.4, 77.8), (118.4, 78.25), (117.9, 77.3)]      # more vias next to the VTT contact
BARS = [((117.95, 77.75), (118.4, 77.75)), ((118.4, 77.35), (118.4, 78.25)), ((117.95, 77.75), (117.95, 77.3))]
WIDTHS = (0.1, 0.12, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5)


# outline of the VTT area on In12: wider along the top edge and beside the register, clear of the VPP vias
RAIL = [(126.03, 80.95), (114.12, 80.95), (114.12, 72.95), (120.7, 72.95), (120.7, 53.0), (114.7, 53.0), (114.7, 54.4), (58.77, 54.4),
        (58.77, 80.95), (50.3, 80.95), (50.3, 50.3), (183.05, 50.3), (183.05, 76.0), (174.95, 76.0), (174.95, 54.4), (125.0, 54.4),
        (125.0, 54.2), (123.4, 54.2), (123.4, 72.95), (126.03, 72.95)]


def at(x, y):
    return P.VECTOR2I(P.FromMM(x), P.FromMM(y))


def rail(b):
    for z in b.Zones():
        if z.GetNetname() == "VTT" and z.GetZoneName() == "VTT rail":
            o = z.Outline()
            o.RemoveAllContours()
            o.NewOutline()
            for p in RAIL:
                o.Append(at(*p))


def feed(b):
    """The VTT contacts 77 and 221 reach the plane through five vias, one alone was too small."""
    net = b.FindNet("VTT")
    have = {(round(P.ToMM(t.GetPosition().x), 2), round(P.ToMM(t.GetPosition().y), 2)) for t in b.GetTracks() if t.Type() == P.PCB_VIA_T}
    if FEED[0] in have:
        return
    for x, y in FEED:
        v = P.PCB_VIA(b)
        v.SetPosition(at(x, y))
        v.SetWidth(P.FromMM(0.3))
        v.SetDrill(P.FromMM(0.15))
        v.SetNet(net)
        b.Add(v)
    for lay in (P.F_Cu, P.B_Cu):
        for p, q in BARS:
            t = P.PCB_TRACK(b)
            t.SetStart(at(*p))
            t.SetEnd(at(*q))
            t.SetWidth(P.FromMM(0.4))
            t.SetLayer(lay)
            t.SetNet(net)
            b.Add(t)


def main(src, dst):
    b = P.LoadBoard(src)
    value = {p.ref: p.value for p in D.PARTS}
    note = {p.ref: p.note for p in D.PARTS}
    n = 0
    for f in b.GetFootprints():
        v = value.get(f.GetReference())
        if v and f.GetValue() != v:
            f.SetValue(v)
            n += 1
        if note.get(f.GetReference()) and f.HasField("Note"):
            f.SetField("Note", note[f.GetReference()])
    for d in list(b.GetDrawings()):
        if d.GetClass() == "PCB_TEXT" and d.GetLayer() == P.B_SilkS:
            b.Delete(d)
    for t in list(b.GetTracks()):         # QB_CS1_n reaches this pad on the outer layer, the via holds nothing
        if t.Type() == P.PCB_VIA_T and t.GetNetname() == "QB_CS1_n" and t.GetPosition() == at(148.675, 59.75):
            b.Delete(t)
    label.put(b, LABEL)
    feed(b)
    rail(b)
    print("values changed:", n, "widened, mm:", widen.widen(b, {"VTT": WIDTHS, "VPP": WIDTHS}))
    P.ZONE_FILLER(b).Fill(b.Zones())
    keep = os.path.join(HW, "ddr4-rdimm-128gb.kicad_pro")
    with open(keep, "rb") as f:
        pro = f.read()
    P.SaveBoard(dst, b)
    for e in ("kicad_pro", "kicad_dru"):
        out = dst[:-len("kicad_pcb")] + e
        if e == "kicad_pro":
            with open(out, "wb") as f:
                f.write(pro)
        elif os.path.abspath(out) != os.path.abspath(os.path.join(HW, "ddr4-rdimm-128gb.kicad_dru")):
            shutil.copy(os.path.join(HW, "ddr4-rdimm-128gb.kicad_dru"), out)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else os.path.join(HW, "ddr4-rdimm-128gb.kicad_pcb"))
