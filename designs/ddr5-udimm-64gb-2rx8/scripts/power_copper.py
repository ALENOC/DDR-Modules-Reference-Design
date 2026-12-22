"""Supply copper around the PMIC: the routing passes leave 0.10 mm tracks and one via per rail there.

  * 5 V input: copper areas at the contacts, a wide area in In4 up to the PMIC, copper under the input capacitors
  * switch nodes: short, wide areas between the PMIC pins and the inductors
  * VDD, VDDQ, VPP: areas at the inductor outputs with a group of vias each
  * PGND: vias on both sides of the pins and between them, ground areas on both faces
  * no vias inside the pads of the PMIC, the inductors and the 0805 capacitors

The rails carry what the PMIC can deliver: 4 A on VDD and VDDQ, 1 A on VPP (RTQ5132 data sheet, ITDC). C81 is turned so
that its SWA pad faces the pin, C92 and C93 so that their 5 V pads face the PMIC. power_dc.py checks the result.
usage: power_copper.py <board.kicad_pcb>"""
import os
import sys

import design as D  # noqa: F401  sets the path of ddrgen
import pcbnew as P
from ddrgen import tidy
from power import PMIC_CORNERS

MM = P.FromMM
F, B, IN2, IN4, IN7 = P.F_Cu, P.B_Cu, P.In2_Cu, P.In4_Cu, P.In7_Cu
TURN = ("C81", "C92", "C93")
# nets whose copper inside the PMIC area is drawn again
AREA = (107.9, 50.0, 126.5, 67.0)
RIP_ALL = ("VIN_BULK", "SWA", "SWB", "SWC", "BOOT_SWA", "BOOT_SWB")
RIP_VIAS = {
    "VDD": ((109.9, 56.4), (109.8, 52.8), (113.4, 52.8)),
    "VDDQ": ((109.9, 58.9), (109.8, 63.7), (109.8, 65.6)),
    "VPP": ((124.1, 56.5), (122.4, 60.8), (122.4, 63.2)),
    "GND": ((109.6, 54.1), (110.0, 57.9), (110.0, 61.9), (111.7, 52.8), (115.3, 52.8), (111.7, 63.7), (111.7, 65.6),
            (124.3, 60.8), (124.3, 63.2), (122.0, 55.1), (114.5, 56.2)),
}
# (net, layer, priority, outline)
AREAS = (
    ("VIN_BULK", F, 6, ((50.6, 73.6), (53.68, 73.6), (53.68, 79.2), (53.04, 79.2), (53.04, 78.2), (50.6, 78.2))),
    ("VIN_BULK", B, 6, ((50.6, 73.6), (54.52, 73.6), (54.52, 79.2), (53.04, 79.2), (53.04, 78.2), (50.6, 78.2))),
    ("VIN_BULK", IN4, 6, ((50.7, 68.6), (109.6, 68.6), (109.6, 53.5), (116.95, 53.5), (116.95, 55.65), (117.85, 55.65),
                          (117.85, 53.5), (121.1, 53.5), (121.1, 76.9), (50.7, 76.9))),
    ("VIN_BULK", B, 6, ((111.3, 53.6), (122.7, 53.6), (122.7, 58.9), (120.9, 58.9), (118.6, 61.2), (118.6, 63.3), (111.3, 63.3))),
    ("VIN_BULK", F, 9, ((115.08, 56.94), (116.5, 56.94), (116.5, 56.7), (117.5, 56.7), (117.5, 56.94), (118.92, 56.94),
                        (118.92, 57.16), (117.5, 57.16), (117.25, 57.62), (116.75, 57.62), (116.5, 57.16), (115.08, 57.16))),
    ("VIN_BULK", F, 9, ((114.55, 58.84), (116.9, 58.78), (116.9, 59.2), (116.45, 59.2), (116.35, 59.06), (115.08, 59.06),
                        (115.0, 59.17), (114.55, 59.17))),
    ("SWA", F, 8, ((111.65, 54.5), (112.75, 54.5), (113.35, 56.62), (115.02, 56.62), (115.02, 57.34), (116.47, 57.34),
                   (116.47, 57.56), (115.02, 57.56), (114.95, 57.67), (111.65, 57.67))),
    ("SWB", F, 8, ((111.65, 58.33), (114.95, 58.33), (115.02, 58.44), (116.47, 58.44), (116.47, 58.66), (114.3, 58.68),
                   (114.3, 59.25), (113.4, 59.25), (112.75, 61.4), (111.65, 61.4))),
    ("SWC", F, 8, ((117.53, 57.34), (118.98, 57.34), (119.1, 57.03), (120.52, 57.03), (120.52, 55.93), (119.75, 55.93),
                   (119.75, 55.31), (121.8, 55.31), (122.35, 56.1), (122.35, 58.9), (121.45, 58.9), (121.45, 57.67),
                   (119.0, 57.67), (118.98, 57.56), (117.53, 57.56))),
    ("VDD", F, 7, ((107.95, 51.0), (110.4, 51.0), (110.4, 57.35), (107.95, 57.35))),
    ("VDD", F, 7, ((112.9, 51.0), (114.0, 51.0), (114.0, 53.6), (112.9, 53.6))),
    ("VDDQ", F, 7, ((107.95, 58.55), (110.4, 58.55), (110.4, 64.3), (107.95, 64.3))),
    ("VDDQ", F, 7, ((108.6, 64.75), (110.4, 64.75), (110.4, 66.4), (108.6, 66.4))),
    ("VPP", F, 7, ((123.62, 56.1), (125.35, 56.1), (125.35, 58.95), (123.72, 58.95), (123.72, 64.0), (121.35, 64.0),
                   (121.35, 60.0), (122.9, 60.0), (123.62, 58.95))),
    ("GND", F, 1, ((107.95, 50.6), (126.2, 50.6), (126.2, 66.6), (107.95, 66.6))),
    ("GND", B, 1, ((107.95, 50.6), (126.2, 50.6), (126.2, 66.6), (107.95, 66.6))),
)
grid = lambda xs, ys: tuple((x, y) for x in xs for y in ys)        # noqa: E731
VIAS = {
    "VIN_BULK": grid((51.4, 52.1, 52.8), (74.4, 75.1, 75.8, 76.5)) +
    ((112.7, 54.0), (113.2, 54.0), (113.7, 54.0), (114.2, 54.0), (114.7, 54.0)) +
    ((112.8, 61.8), (113.3, 61.8), (113.8, 61.8), (112.8, 62.3), (113.3, 62.3)) +
    ((116.75, 56.95), (117.25, 56.95), (117.0, 57.4), (114.8, 58.97), (116.66, 58.99), (117.0, 60.6), (118.25, 62.3)) +
    ((120.75, 54.75), (121.25, 54.75)),
    "VDD": grid((108.2, 108.65, 109.1), (54.7, 55.2, 55.7, 56.2, 56.7)) + ((113.2, 51.25), (113.7, 51.25)),
    "VDDQ": grid((108.2, 108.65, 109.1), (61.0, 61.5, 62.0, 62.5, 63.0)) + ((109.0, 65.3), (109.0, 65.8)),
    "VPP": ((125.0, 56.5), (125.0, 57.0), (125.0, 57.5), (125.0, 58.0), (121.65, 60.55), (121.65, 61.05), (121.65, 62.95), (121.65, 63.45)),
    "GND": ((117.0, 58.0), (114.75, 58.0), (114.2, 58.0), (113.65, 58.0), (113.1, 58.0),
            (119.35, 58.0), (119.9, 58.0), (120.45, 58.0), (121.0, 58.0), (120.2, 58.5), (120.75, 58.5),
            (111.0, 54.6), (111.0, 55.1), (111.0, 56.3), (111.0, 56.8), (111.05, 58.6), (111.0, 59.6), (111.0, 62.0), (111.0, 62.5),
            (111.5, 51.25), (112.0, 51.25), (115.1, 51.25), (115.6, 51.25), (110.8, 63.1), (110.8, 63.6), (112.78, 63.25), (112.6, 65.4),
            (112.6, 65.9), (114.4, 55.55),
            (125.2, 60.6), (125.2, 61.1), (125.2, 62.9), (125.2, 63.4), (123.0, 54.9), (123.0, 55.5), (123.0, 57.3)),
}
# control nets that leave the way of the supplies: (net, layer, width, points), and their vias
TRACKS = (
    ("PWR_GOOD", F, 0.1, ((117.0, 56.0), (117.0, 55.5), (116.99, 54.2), (116.99, 53.1))),
    ("PWR_GOOD", IN2, 0.108, ((111.1, 57.5), (115.4, 57.5), (115.6, 57.3), (115.6, 53.5), (116.0, 53.1), (116.99, 53.1))),
    ("PWR_EN", F, 0.1, ((95.1, 71.6), (108.6, 58.1))),
    ("PWR_EN", IN7, 0.108, ((108.6, 58.1), (112.0, 54.7), (116.1, 54.7))),
    ("PWR_EN", F, 0.1, ((116.1, 54.7), (116.2, 54.8), (116.2, 56.0))),
    ("VDDSPD", IN7, 0.108, ((117.8, 54.5), (117.8, 57.2), (117.6, 57.4), (117.6, 60.4), (118.0, 60.8))),
    ("VDDSPD", F, 0.15, ((117.8, 60.0), (117.8, 60.6), (118.0, 60.8), (118.0, 61.37), (117.35, 62.02))),
    ("VDDSPD", F, 0.15, ((117.35, 62.02), (117.35, 62.3), (117.8, 62.75), (118.77, 62.75), (119.1, 63.08), (119.1, 64.1),
                         (117.75, 65.45), (117.75, 66.2), (117.4, 66.55), (116.77, 66.55), (116.12, 65.9))),
    ("VDDSPD", F, 0.15, ((118.01, 54.2), (117.8, 54.41), (117.8, 54.5))),
    ("VIO_1V0", F, 0.15, ((118.47, 59.35), (119.0, 59.35), (119.35, 59.7), (119.35, 60.2), (120.7, 61.55), (120.7, 61.77))),
    ("VIO_1V0", F, 0.15, ((120.7, 61.77), (120.13, 61.77), (120.0, 61.9))),
    ("VIO_1V0", F, 0.15, ((120.7, 61.77), (120.7, 64.6), (120.02, 65.28))),
    ("VIO_1V0", F, 0.15, ((116.4, 61.6), (116.35, 61.65), (116.35, 62.02))),
    ("BOOT_SWA", F, 0.15, ((115.3, 56.65), (114.55, 56.65), (114.12, 56.22), (113.8, 56.22))),
    ("BOOT_SWB", F, 0.15, ((115.3, 59.35), (114.95, 59.35), (114.52, 59.78), (113.8, 59.78))),
    ("LSCL", F, 0.1, ((118.22, 58.55), (119.38, 58.55), (119.45, 58.62))),
    ("LSCL", IN2, 0.108, ((119.45, 58.62), (118.97, 59.1), (118.1, 59.1), (117.5, 59.7), (117.5, 60.2), (117.4, 60.3))),
    ("GND", F, 0.1, ((117.3, 58.0), (117.2, 58.1), (117.2, 59.4), (117.3, 59.4), (117.4, 59.5), (117.4, 60.0))),
    ("GND", F, 0.1, ((117.2, 59.4), (116.3, 59.4), (116.2, 59.5), (116.2, 60.0))),
    ("GND", F, 0.1, ((117.8, 56.0), (117.8, 55.6), (118.0, 55.4), (119.2, 55.4), (119.4, 55.6))),
    ("LSDA", F, 0.1, ((118.22, 58.95), (119.05, 58.95), (119.8, 59.7))),
    ("LSDA", F, 0.1, ((115.85, 64.78), (115.8, 64.73), (115.8, 64.5))),
    ("LSDA", B, 0.1, ((119.8, 59.7), (120.3, 60.2), (120.3, 61.45), (120.42, 61.57), (120.42, 62.05), (120.17, 62.3), (119.6, 62.3),
                      (117.8, 64.1), (116.2, 64.1), (115.8, 64.5))),
    ("GND", B, 0.2, ((114.4, 55.55), (114.32, 55.63), (114.32, 56.2))),
    ("GND", B, 0.2, ((119.4, 55.6), (118.92, 56.08), (118.92, 56.2))),
    ("VIN_BULK", F, 0.2, ((117.0, 60.0), (117.0, 60.6))),
    ("VIN_BULK", B, 0.3, ((117.0, 60.6), (117.28, 60.9))),
)
SIGNAL_VIAS = (("PWR_GOOD", (116.99, 53.1)), ("PWR_EN", (108.6, 58.1)), ("PWR_EN", (116.1, 54.7)), ("LSCL", (119.45, 58.62)))
OLD_VIAS = {"PWR_GOOD": (116.8, 57.4), "LSCL": (117.2, 59.0)}
RIP_TRACKS = {                                       # layer and ends of the control tracks that are replaced
    "PWR_GOOD": lambda lay, a, b: min(a[0], b[0]) > 111.0 and (lay == IN2 or (lay == F and min(a[0], b[0]) > 116.5)),
    "PWR_EN": lambda lay, a, b: lay == F and (min(a[0], b[0]) > 107.9 or b == (109.0, 57.7) or a == (109.0, 57.7)),
    "VDDSPD": lambda lay, a, b: min(a[0], b[0]) > 110,
    "VIO_1V0": lambda lay, a, b: lay == F,
    "LSDA": lambda lay, a, b: True,
    "LSCL": lambda lay, a, b: (lay == F and max(a[1], b[1]) < 60) or (lay == IN2 and min(a[1], b[1]) < 60.25),
    "GND": lambda lay, a, b: (lay == F and all(115.7 < p[0] < 118.3 and 55.5 < p[1] < 60.5 for p in (a, b))) or (
        lay == B and all(109.0 < p[0] < 124.5 and 53.5 < p[1] < 64.0 for p in (a, b))),
}


# drawn again with straight and 45 degree pieces: steps in the control nets, tracks that end beside a via centre
CONTROL = "HSA HSDA HSCL LSCL PWR_GOOD PWR_EN".split()
ENTRIES = "DQ7_A DQ23_A DQ31_A DQ7_B DQ15_B DQ17_B".split()
STEPS = """CA0_A CA0_B CA2_A CA3_A CS0_A_N CS0_B_N CS1_A_N CS1_B_N DM0_B_N DM2_A_N DQ0_B DQ14_A DQ14_B DQ16_B DQ17_A DQ22_B
    DQ24_B DQ25_A DQ25_B DQ2_B DQ30_B DQ4_A DQ6_A""".split()        # no stretch of these changes by more than 0.25 mm
SMALL = ("C81", "C82", "C83", "C84", "C85", "C86", "C87", "C103", "C104", "R81")


def key(p):
    return round(p.x / 1e6, 2), round(p.y / 1e6, 2)


def inside(p):
    return AREA[0] <= p[0] <= AREA[2] and AREA[1] <= p[1] <= AREA[3]


def zone(b, net, layer, prio, pts):
    z = P.ZONE(b)
    z.SetLayer(layer)
    z.SetNet(b.FindNet(net))
    o = z.Outline()
    o.NewOutline()
    for x, y in pts:
        o.Append(MM(x), MM(y))
    z.SetAssignedPriority(prio)
    z.SetLocalClearance(MM(0.13))
    z.SetMinThickness(MM(0.12))
    z.SetPadConnection(P.ZONE_CONNECTION_FULL)
    z.SetThermalReliefGap(MM(0.15))
    z.SetThermalReliefSpokeWidth(MM(0.2))
    z.SetIslandRemovalMode(P.ISLAND_REMOVAL_MODE_ALWAYS)
    b.Add(z)


def via(b, net, xy):
    v = P.PCB_VIA(b)
    v.SetPosition(P.VECTOR2I(MM(xy[0]), MM(xy[1])))
    v.SetDrill(MM(0.2))
    v.SetWidth(MM(0.4))
    v.SetNet(b.FindNet(net))
    b.Add(v)


def track(b, net, layer, w, pts):
    for p, q in zip(pts, pts[1:]):
        t = P.PCB_TRACK(b)
        t.SetStart(P.VECTOR2I(MM(p[0]), MM(p[1])))
        t.SetEnd(P.VECTOR2I(MM(q[0]), MM(q[1])))
        t.SetWidth(MM(w))
        t.SetLayer(layer)
        t.SetNet(b.FindNet(net))
        b.Add(t)


def main(path):
    pro = os.path.splitext(path)[0] + ".kicad_pro"
    keep = open(pro, "rb").read() if os.path.exists(pro) else None
    b = P.LoadBoard(path)
    if any(z.GetNetname() == "VIN_BULK" for z in b.Zones()):
        raise SystemExit("%s has its supply copper already" % path)
    for ref in TURN:
        fp = b.FindFootprintByReference(ref)
        fp.SetOrientationDegrees(fp.GetOrientationDegrees() + 180)
    gone = 0
    for t in list(b.GetTracks()):
        n = t.GetNetname()
        if t.Type() == P.PCB_VIA_T:
            p = key(t.GetPosition())
            old = n in RIP_ALL or any(abs(p[0] - x) + abs(p[1] - y) < 0.03 for x, y in RIP_VIAS.get(n, ())) or p == OLD_VIAS.get(n)
        else:
            p, q = key(t.GetStart()), key(t.GetEnd())
            old = n in RIP_ALL or (n in RIP_TRACKS and RIP_TRACKS[n](t.GetLayer(), p, q)) or (
                n in ("VDD", "VDDQ", "VPP", "GND") and inside(p) and inside(q) and t.GetLayer() in (F, B) and
                any(min(abs(e[0] - x) + abs(e[1] - y) for e in (p, q)) < 0.03 for x, y in RIP_VIAS[n]))
        if old:
            b.Delete(t)
            gone += 1
    for a in TRACKS:
        track(b, *a)
    for n, at in SIGNAL_VIAS:
        via(b, n, at)
    for n, ats in VIAS.items():
        for at in ats:
            via(b, n, at)
    for net, layer, prio, pts in AREAS:
        zone(b, net, layer, prio, pts)
    for p in b.FindFootprintByReference("U17").Pads():      # the corners carry heat into the ground areas
        if p.GetNumber() in PMIC_CORNERS:
            p.SetNet(b.FindNet("GND"))
    for ref in SMALL:                       # 0402 parts: spokes to the ground areas, so that both ends melt together
        for p in b.FindFootprintByReference(ref).Pads():
            if p.GetNetname() == "GND":
                p.SetLocalZoneConnection(P.ZONE_CONNECTION_THERMAL)
    P.ZONE_FILLER(b).Fill(b.Zones())
    P.SaveBoard(path, b)
    tidy.main(path, path, only=set(CONTROL + ENTRIES), budget=1.0)
    tidy.main(path, path, only=set(STEPS), budget=0.25)
    if keep is not None:                    # SaveBoard rewrites the project settings
        open(pro, "wb").write(keep)
    print("supply copper: %d old items out, %d areas and %d vias in" % (gone, len(AREAS), sum(len(v) for v in VIAS.values()) + len(SIGNAL_VIAS)))


if __name__ == "__main__":
    main(sys.argv[1])
