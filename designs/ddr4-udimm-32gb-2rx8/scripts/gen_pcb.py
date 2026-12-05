"""Generate the board: outline, stackup, placement, DRAM fan-out and zones.

Routing is done afterwards by route.py on the saved board.
"""

import math
import os
import re
import sys

import pcbnew as P

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
import project  # noqa: E402
from ddrgen.kicad import uid  # noqa: E402
from ddrgen.pinouts import ddr4_x8_fbga78 as X8  # noqa: E402

HW = project.HW
PCB_PATH = os.path.join(HW, f"{D.PROJECT}.kicad_pcb")
OX, OY = 50.0, 50.0                    # card origin on the KiCad page
STOCK_FP = "/usr/share/kicad/footprints"
LOCAL_FP = os.path.join(D.REPO, "common", "kicad", "footprints")
W, H = D.CARD_W, D.CARD_H
E = D.EDGE

VIA_D, VIA_DRILL = 0.40, 0.20
UNCONNECTED = {}


def load_schematic_netlist():
    """Export the schematic netlist with kicad-cli, check it against design.py and
    collect KiCad's names for unconnected pins (so the board matches exactly)."""
    import subprocess
    from ddrgen.kicad import find, find_all, parse
    out = "/tmp/ddr_module_refdes_netlist.net"
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr", "-o", out,
                    os.path.join(HW, f"{D.PROJECT}.kicad_sch")], check=True, capture_output=True)
    tree = parse(open(out).read())
    nets = find(tree, "nets")
    errors = []
    for n in find_all(nets, "net"):
        name = find(n, "name")[1]
        for node in find_all(n, "node"):
            ref, pin = find(node, "ref")[1], find(node, "pin")[1]
            if name.startswith("unconnected-"):
                UNCONNECTED[(ref, pin)] = name
                if D.BY_REF[ref].pins.get(pin):
                    errors.append(f"{ref}.{pin} unconnected in schematic")
            else:
                want = D.BY_REF[ref].pins.get(pin)
                if want != name.lstrip("/"):
                    errors.append(f"{ref}.{pin}: schematic {name} design {want}")
    if errors:
        raise SystemExit("schematic does not match design.py:\n" + "\n".join(errors[:20]))


def mm(v):
    return P.FromMM(v)


def pt(x, y):
    return P.VECTOR2I(mm(OX + x), mm(OY + y))


# ------------------------------------------------------------------ helpers
class Builder:
    def __init__(self):
        self.b = P.CreateEmptyBoard()
        self.b.SetCopperLayerCount(8)
        ds = self.b.GetDesignSettings()
        ds.SetBoardThickness(mm(1.40))
        self.nets = {}
        for n in D.all_nets() + ["CK_TERM"]:
            self.net(n)

    def net(self, name):
        if name is None:
            return None
        if name not in self.nets:
            ni = P.NETINFO_ITEM(self.b, name)
            self.b.Add(ni)
            self.nets[name] = ni
        return self.nets[name]

    # outline ---------------------------------------------------------
    def seg(self, a, b, layer=P.Edge_Cuts, width=0.05):
        s = P.PCB_SHAPE(self.b)
        s.SetShape(P.SHAPE_T_SEGMENT)
        s.SetStart(pt(*a))
        s.SetEnd(pt(*b))
        s.SetLayer(layer)
        s.SetWidth(mm(width))
        self.b.Add(s)

    def arc(self, a, m, b, layer=P.Edge_Cuts, width=0.05):
        s = P.PCB_SHAPE(self.b)
        s.SetShape(P.SHAPE_T_ARC)
        s.SetArcGeometry(pt(*a), pt(*m), pt(*b))
        s.SetLayer(layer)
        s.SetWidth(mm(width))
        self.b.Add(s)

    def outline(self):
        c = 1.25                      # top corner chamfers
        r = 0.75                      # notch corner radius
        nd = 1.5                      # side latch notch depth (verify on a real module)
        notches = [(H - 17.6, H - 14.6), (H - 11.0, H - 8.0)]   # y ranges, top to bottom
        rise = E.EDGE_RISE
        path = []                     # list of ("L", p) or ("A", mid, end)

        # start at the top left chamfer and go clockwise
        path += [("M", (0, c)), ("L", (c, 0)), ("L", (W - c, 0)), ("L", (W, c))]
        for y0, y1 in notches:        # right side, going down
            path += [("L", (W, y0)), ("L", (W - nd + r, y0)),
                     ("A", (W - nd + r - r * math.sin(math.pi / 4), y0 + r - r * math.cos(math.pi / 4)), (W - nd, y0 + r)),
                     ("L", (W - nd, y1 - r)),
                     ("A", (W - nd + r - r * math.sin(math.pi / 4), y1 - r + r * math.cos(math.pi / 4)), (W - nd + r, y1)),
                     ("L", (W, y1))]
        k0 = E.KEY_CENTER_X - E.KEY_WIDTH / 2
        k1 = E.KEY_CENTER_X + E.KEY_WIDTH / 2
        ktop = H - E.KEY_DEPTH
        path += [("L", (W, H - rise)), ("L", (E.RAMP_RIGHT[1], H - rise)), ("L", (E.RAMP_RIGHT[0], H)),
                 ("L", (k1, H)), ("L", (k1, ktop + r)),
                 ("A", (E.KEY_CENTER_X, ktop), (k0, ktop + r)),
                 ("L", (k0, H)), ("L", (E.RAMP_LEFT[1], H)), ("L", (E.RAMP_LEFT[0], H - rise)),
                 ("L", (0, H - rise))]
        for y0, y1 in reversed(notches):   # left side, going up
            path += [("L", (0, y1)), ("L", (nd - r, y1)),
                     ("A", (nd - r + r * math.sin(math.pi / 4), y1 - r + r * math.cos(math.pi / 4)), (nd, y1 - r)),
                     ("L", (nd, y0 + r)),
                     ("A", (nd - r + r * math.sin(math.pi / 4), y0 + r - r * math.cos(math.pi / 4)), (nd - r, y0)),
                     ("L", (0, y0))]
        path += [("L", (0, c))]
        cur = path[0][1]
        for step in path[1:]:
            if step[0] == "L":
                if step[1] != cur:
                    self.seg(cur, step[1])
                cur = step[1]
            else:
                self.arc(cur, step[1], step[2])
                cur = step[2]

    # footprints ------------------------------------------------------
    def footprint(self, part, x, y, rot=0, back=False):
        lib, name = part.footprint.split(":")
        base = LOCAL_FP if lib == "ddr_modules" else STOCK_FP
        fp = P.FootprintLoad(os.path.join(base, lib + ".pretty"), name)
        if fp is None:
            raise RuntimeError(part.footprint)
        fp.SetFPID(P.LIB_ID(lib, name))
        fp.SetReference(part.ref)
        fp.SetValue(part.value)
        self.b.Add(fp)
        fp.SetPosition(pt(x, y))
        fp.SetOrientationDegrees(rot)
        if back:
            fp.Flip(fp.GetPosition(), P.FLIP_DIRECTION_TOP_BOTTOM)
        sheet = part.sheet
        sheet_uuid = uid(D.PROJECT, "sheet", sheet)
        sym_uuid = uid(sheet, "sym", part.ref, 1)
        fp.SetPath(P.KIID_PATH(f"/{sheet_uuid}/{sym_uuid}"))
        title = {k: t for k, t, _ in __import__("gen_schematic").SHEETS}[sheet]
        fp.SetSheetname(title)
        fp.SetSheetfile(f"{sheet}.kicad_sch")
        if part.mpn:
            fp.SetField("MPN", part.mpn)
        if part.note:
            fp.SetField("Note", part.note)
        for f in fp.GetFields():
            if f.GetName() in ("MPN", "Note"):
                f.SetVisible(False)
        for pad in fp.Pads():
            n = part.pins.get(pad.GetNumber())
            if not n:
                n = UNCONNECTED.get((part.ref, pad.GetNumber()))
            if n:
                pad.SetNet(self.net(n))
        return fp

    def track(self, a, b, layer, width, net):
        t = P.PCB_TRACK(self.b)
        t.SetStart(pt(*a))
        t.SetEnd(pt(*b))
        t.SetLayer(layer)
        t.SetWidth(mm(width))
        t.SetNet(self.net(net))
        self.b.Add(t)

    def via(self, p, net):
        v = P.PCB_VIA(self.b)
        v.SetPosition(pt(*p))
        v.SetLayerPair(P.F_Cu, P.B_Cu)
        v.SetWidth(mm(VIA_D))
        v.SetDrill(mm(VIA_DRILL))
        v.SetNet(self.net(net))
        self.b.Add(v)

    def zone(self, layer, net, x0, y0, x1, y1, priority=0, name=""):
        z = P.ZONE(self.b)
        z.SetLayer(layer)
        if net:
            z.SetNet(self.net(net))
        z.SetAssignedPriority(priority)
        z.SetZoneName(name)
        z.SetLocalClearance(mm(0.15))
        z.SetMinThickness(mm(0.15))
        z.SetPadConnection(P.ZONE_CONNECTION_FULL if layer not in (P.F_Cu, P.B_Cu) else P.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(mm(0.2))
        z.SetThermalReliefSpokeWidth(mm(0.25))
        ol = z.Outline()
        ol.NewOutline()
        for (x, y) in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            ol.Append(mm(OX + x), mm(OY + y))
        self.b.Add(z)
        return z

    def keepout_pour(self, layers, x0, y0, x1, y1, name):
        z = P.ZONE(self.b)
        z.SetIsRuleArea(True)
        z.SetDoNotAllowZoneFills(True)
        z.SetDoNotAllowTracks(False)
        z.SetDoNotAllowVias(True)
        z.SetDoNotAllowPads(False)
        z.SetDoNotAllowFootprints(False)
        ls = P.LSET()
        for l in layers:
            ls.AddLayer(l)
        z.SetLayerSet(ls)
        z.SetZoneName(name)
        ol = z.Outline()
        ol.NewOutline()
        for (x, y) in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            ol.Append(mm(OX + x), mm(OY + y))
        self.b.Add(z)


# ------------------------------------------------------------------ placement
def _prefer(b, site):
    """Via site order for a ball: away from the package centre line, data rows
    towards the contacts, command rows towards the top edge."""
    side, ref, ball, x, y, net = b
    cx, cy = D.dram_center(ref)
    sx = 1 if x > cx else -1
    sy = 1 if (y - cy) >= 1.6 else -1
    return (0 if (site[0] - x) * sx > 0 else 1) + 0.5 * (0 if (site[1] - y) * sy > 0 else 1)


_FANOUT = None


def fanout_sites():
    """{(ref, ball): (x, y) via site or ("ball", (x, y)) link} for every DRAM ball,
    solved per package pair (front rank 0, back rank 1)."""
    global _FANOUT
    if _FANOUT is not None:
        return _FANOUT
    from ddrgen import viasites as VS
    out = {}
    supply = {"GND", "VDD", "VPP"}
    for f in D.RANK0:
        balls = []
        for side, ref in (("F", f), ("B", D.PARTNER[f])):
            for ball in X8.BALLS:
                net = D.BY_REF[ref].pins[ball]
                if net:
                    x, y = D.ball_xy(ref, ball)
                    balls.append((side, ref, ball, x, y, net))
        cx, cy = D.dram_center(f)

        def long_ok(b, site):
            # long dog-bones only into the empty centre columns or past the end
            # rows: the gaps beside the packages hold the decoupling
            return abs(site[0] - cx) < 2.5 or abs(site[1] - cy) > 5.0
        asg, _, failed = VS.assign(balls, supply, _prefer, long_ok=long_ok)
        if failed:
            raise SystemExit(f"fan-out: no via site for {failed}")
        for (side, ref, ball), site in asg.items():
            out[(ref, ball)] = site
    _FANOUT = out
    return out


def fanout_via(ref, ball):
    s = fanout_sites()[(ref, ball)]
    if s[0] == "ball":
        raise KeyError(f"{ref}.{ball} has no via (linked to a neighbour ball)")
    return s


DECAP_ROWS = (11.8, 13.8, 15.8)       # gaps between packages, above the ZQ resistors


def gap_x(ref):
    """Centre of the gap on the left of a package position."""
    xs = [D.dram_center(r)[0] for r in D.FLYBY_ORDER]
    cx = D.dram_center(ref)[0]
    k = D.FLYBY_ORDER.index(ref if ref in D.RANK0 else D.PARTNER[ref])
    if k in (0, 4):
        return cx - 3.75 - 1.2
    return (xs[k - 1] + 3.75 + cx - 3.75) / 2


def place(bd):
    parts = D.BY_REF
    bd.footprint(parts["J1"], 0, H)
    for ref in D.DRAMS:
        cx, cy = D.dram_center(ref)
        if ref in D.BACK:
            fp = bd.footprint(parts[ref], cx, cy, rot=0, back=True)
        else:
            fp = bd.footprint(parts[ref], cx, cy, rot=D.DRAM_ROT)
        for pad in fp.Pads():
            want = D.ball_xy(ref, pad.GetNumber())
            got = (round(P.ToMM(pad.GetPosition().x) - OX, 3), round(P.ToMM(pad.GetPosition().y) - OY, 3))
            if abs(got[0] - want[0]) > 0.01 or abs(got[1] - want[1]) > 0.01:
                raise SystemExit(f"{ref}.{pad.GetNumber()} at {got}, design.ball_xy says {want}")
    # SPD EEPROM and its capacitor on the back, right end
    bd.footprint(parts["U5"], 128.2, 22.6, rot=90, back=True)

    term_r = [p for p in D.PARTS if p.note.startswith("VTT term")]
    rows = [2.5 + 1.2 * i for i in range(15)]
    for i, p in enumerate(term_r):
        col, row = i // 15, i % 15
        if col == 0:
            bd.footprint(p, 126.4, rows[row], rot=0)          # signal pad left
        else:
            bd.footprint(p, 129.9, rows[row], rot=180)        # signal pad right
    for k, y in ((0, 20.7), (1, 22.9)):
        ck_r = [p for p in D.PARTS if p.note == f"CK{k} term" and p.ref.startswith("R")]
        ck_c = [p for p in D.PARTS if p.note == f"CK{k} term" and p.ref.startswith("C")]
        bd.footprint(ck_r[0], 126.4, y, rot=0)
        bd.footprint(ck_r[1], 129.9, y, rot=180)
        bd.footprint(ck_c[0], 128.15, y + 1.1, rot=90)
    vtt_c = [p for p in D.PARTS if p.note == "VTT decoupling"]
    for i, p in enumerate(vtt_c):
        bd.footprint(p, 126.3 if i % 2 == 0 else 130.0, 3.0 + 3.2 * (i // 2), rot=0, back=True)
    # ZQ resistor next to its ball, in the gap on that side, on the package's side
    for ref in D.DRAMS:
        cx, cy = D.dram_center(ref)
        zq_ball = [b for b in X8.BALLS if X8.BALLS[b][0] == "ZQ"][0]
        bx, by = D.ball_xy(ref, zq_ball)
        zq = [p for p in D.PARTS if p.note == f"ZQ {ref}"][0]
        gx = cx + (4.65 if bx > cx else -4.65)
        bd.footprint(zq, gx, 18.6, rot=90, back=ref in D.BACK)
    # decoupling: front gap VDD 100n, VDD 1u, VREFCA (rank 0); back gap VDD 100n,
    # VPP 1u, VREFCA (rank 1)
    for ref in D.RANK0:
        gx = gap_x(ref)
        caps = [p for p in D.PARTS if p.ref.startswith("C") and p.note == f"VDD {ref}"]
        c100 = [p for p in caps if p.value == "100n"]
        c1u = [p for p in caps if p.value == "1u"][0]
        vpp = [p for p in D.PARTS if p.note == f"VPP {ref}"][0]
        vr0 = [p for p in D.PARTS if p.note == f"VREFCA {ref}"][0]
        vr1 = [p for p in D.PARTS if p.note == f"VREFCA {D.PARTNER[ref]}"][0]
        for p, y in zip((vr0, c100[0], c1u), DECAP_ROWS):
            bd.footprint(p, gx, y, rot=90)
        for p, y in zip((vr1, c100[1], vpp), DECAP_ROWS):
            bd.footprint(p, gx, y, rot=90, back=True)
    # bulk capacitors
    bulk = [p for p in D.PARTS if p.note == "VDD bulk"]
    for p, (x, y) in zip(bulk, [(45.5, 4.0), (45.5, 7.0), (60.0, 4.0), (60.0, 7.0), (86.0, 4.0), (86.0, 7.0)]):
        bd.footprint(p, x, y, rot=0, back=True)
    vpp_bulk = [p for p in D.PARTS if p.note == "VPP bulk"][0]
    bd.footprint(vpp_bulk, 123.0, 26.9, rot=0, back=True)
    spd_c = [p for p in D.PARTS if p.note == "SPD"][0]
    bd.footprint(spd_c, 125.4, 22.6, rot=90, back=True)


def fanout(bd):
    from ddrgen import viasites as VS
    sites = fanout_sites()
    made = set()
    for ref in D.DRAMS:
        part = D.BY_REF[ref]
        layer = P.B_Cu if ref in D.BACK else P.F_Cu
        for ball in X8.BALLS:
            net = part.pins[ball]
            if not net:
                continue
            bx, by = D.ball_xy(ref, ball)
            s = sites[(ref, ball)]
            width = 0.2 if net in ("GND", "VDD", "VPP") else 0.1
            if s[0] == "ball":
                bd.track((bx, by), s[1], layer, width, net)
                continue
            pts = VS.dogbone(bx, by, s)
            w = width if len(pts) == 2 else 0.1
            for a, b in zip(pts, pts[1:]):
                bd.track(a, b, layer, w, net)
            if s not in made:
                bd.via(s, net)
                made.add(s)


def vtt_feed(bd):
    """VTT comes in on contacts 77 (front) and 221 (back) at the key and is carried
    by a 1 mm trunk on the top layer to the termination strip at the right end."""
    x = E.contact_x(77)
    top = D.CONTACT_TOP_Y
    bd.track((x, top + 0.3), (x, top - 0.9), P.F_Cu, 0.6, "VTT")
    bd.track((x, top - 0.9), (x, 1.0), P.F_Cu, 1.0, "VTT")
    bd.track((x, 1.0), (127.2, 1.0), P.F_Cu, 1.0, "VTT")
    bd.track((x, top + 0.3), (x, top - 0.9), P.B_Cu, 0.6, "VTT")
    for y in (top - 0.9, top - 1.6):
        bd.via((x, y), "VTT")
    # stitch the top-layer VTT strip to the VTT island on In3
    for i in range(6):
        bd.via((128.15, 2.25 + 2.6 * i), "VTT")


def zones(bd):
    bd.zone(P.In1_Cu, "GND", 0, 0, W, H, 0, "GND plane")
    bd.zone(P.In3_Cu, "VDD", 0, 0, W, H, 0, "VDD plane")
    bd.zone(P.In3_Cu, "VTT", 124.9, 0.6, 131.4, 19.95, 2, "VTT island")
    bd.zone(P.In6_Cu, "GND", 0, 0, W, H, 0, "GND plane 2")
    bd.zone(P.F_Cu, "VTT", 126.75, 0.9, 129.55, 19.95, 2, "VTT strip")
    bd.zone(P.F_Cu, "GND", 0, 0, W, H, 0, "GND top")
    bd.zone(P.B_Cu, "GND", 0, 0, W, H, 0, "GND bottom")
    bd.keepout_pour([P.F_Cu, P.B_Cu], 0, D.CONTACT_TOP_Y - 0.25, W, H + 1, "contacts: no pour, no vias")


STACKUP = """    (stackup
      (layer "F.SilkS" (type "Top Silk Screen"))
      (layer "F.Paste" (type "Top Solder Paste"))
      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "prepreg") (thickness 0.0994) (material "PP 2116") (epsilon_r 4.16) (loss_tangent 0.02))
      (layer "In1.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 2" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In2.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 3" (type "prepreg") (thickness 0.2) (material "PP 1080x2") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In3.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 4" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In4.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 5" (type "prepreg") (thickness 0.54) (material "PP 7628x3") (epsilon_r 4.4) (loss_tangent 0.02))
      (layer "In5.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 6" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In6.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 7" (type "prepreg") (thickness 0.0994) (material "PP 2116") (epsilon_r 4.16) (loss_tangent 0.02))
      (layer "B.Cu" (type "copper") (thickness 0.035))
      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))
      (layer "B.Paste" (type "Bottom Solder Paste"))
      (layer "B.SilkS" (type "Bottom Silk Screen"))
      (copper_finish "Hard gold")
      (dielectric_constraints no)
      (edge_connector bevelled)
    )
"""


def patch_stackup(path):
    s = open(path).read()
    s = re.sub(r"\n\s*\(stackup.*?\n\s*\)\n(?=\s*\(pad_to_mask_clearance|\s*\(allow_soldermask|\s*\(tenting|\s*\(pcbplotparams|\s*\(aux_axis)",
               "\n", s, flags=re.S)
    s = s.replace("(setup\n", "(setup\n" + STACKUP, 1)
    # layer names for the inner layers
    for old, new in (('"In1.Cu" signal', '"In1.Cu" power "GND"'), ('"In2.Cu" signal', '"In2.Cu" signal "SIG2"'),
                     ('"In3.Cu" signal', '"In3.Cu" power "VDD"'), ('"In4.Cu" signal', '"In4.Cu" signal "SIG4"'),
                     ('"In5.Cu" signal', '"In5.Cu" signal "SIG5"'), ('"In6.Cu" signal', '"In6.Cu" power "GND2"')):
        s = s.replace(old, new, 1)
    open(path, "w").write(s)


def main():
    import gen_schematic  # noqa: F401  (sheet titles)
    project.write_pro()
    project.write_dru()
    load_schematic_netlist()
    bd = Builder()
    bd.outline()
    place(bd)
    fanout(bd)
    vtt_feed(bd)
    zones(bd)
    t = P.PCB_TEXT(bd.b)
    t.SetText(f"DDR4 UDIMM 32GB 2Rx8  rev {D.REVISION}  CERN-OHL-S-2.0")
    t.SetLayer(P.B_SilkS)
    t.SetPosition(pt(66.0, 3.0))
    t.SetTextSize(P.VECTOR2I(mm(1.0), mm(1.0)))
    t.SetTextThickness(mm(0.15))
    t.SetMirrored(True)
    bd.b.Add(t)
    P.SaveBoard(PCB_PATH, bd.b)
    patch_stackup(PCB_PATH)
    print("board written to", PCB_PATH)


if __name__ == "__main__":
    main()
