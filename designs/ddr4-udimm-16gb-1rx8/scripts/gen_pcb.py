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
    from tempfile import TemporaryDirectory
    from ddrgen.kicad import find, find_all, parse

    with TemporaryDirectory(prefix="ddr4-netlist-") as tmp:
        out = os.path.join(tmp, "module.net")
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr", "-o", out,
                        os.path.join(HW, f"{D.PROJECT}.kicad_sch")], check=True, capture_output=True)
        with open(out) as f:
            tree = parse(f.read())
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
        inner_plane = layer in (P.In1_Cu, P.In3_Cu, P.In6_Cu)
        z.SetLocalClearance(mm(0.10 if inner_plane else 0.15))
        z.SetMinThickness(mm(0.10 if inner_plane else 0.15))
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
def fanout_offset(ball):
    """Dog-bone direction for a ball (board frame, package rotated 180 deg):
    outward from the package centre line, data rows towards the contacts,
    command rows towards the top edge."""
    dx, dy = X8.ball_offset(ball)
    dx, dy = -dx, -dy
    sx = 1 if dx > 0 else -1
    sy = 1 if dy >= 1.6 else -1
    return sx * 0.4, sy * 0.4


DECAP_DY = {"VPP": -4.2, "VREFCA": -2.1, "VDD_1u": 0.0, "VDD_a": 2.1, "VDD_b": 4.2}


def place(bd):
    parts = D.BY_REF
    bd.footprint(parts["J1"], 0, H)
    for ref in D.DRAMS:
        cx, cy = D.dram_center(ref)
        bd.footprint(parts[ref], cx, cy, rot=D.DRAM_ROT)
    # SPD EEPROM and its capacitor on the back, right end
    bd.footprint(parts["U5"], 128.2, 22.2, rot=90, back=True)

    term_r = [p for p in D.PARTS if p.note.startswith("VTT term")]
    ck_r = [p for p in D.PARTS if p.note == "CK term" and p.ref.startswith("R")]
    ck_c = [p for p in D.PARTS if p.note == "CK term" and p.ref.startswith("C")]
    rows = [2.5 + 1.2 * i for i in range(13)]
    for i, p in enumerate(term_r):
        col, row = i // 13, i % 13
        if col == 0:
            bd.footprint(p, 126.4, rows[row], rot=0)          # signal pad left
        else:
            bd.footprint(p, 129.9, rows[row], rot=180)        # signal pad right
    bd.footprint(ck_r[0], 126.4, 19.5, rot=0)
    bd.footprint(ck_r[1], 126.4, 18.3, rot=0)
    bd.footprint(ck_c[0], 128.4, 18.9, rot=0)
    vtt_c = [p for p in D.PARTS if p.note == "VTT decoupling"]
    for i, p in enumerate(vtt_c):
        bd.footprint(p, 126.3 if i % 2 == 0 else 130.0, 3.0 + 3.6 * (i // 2), rot=0, back=True)
    # per DRAM: ZQ resistor in the gap on the left, decoupling in the centre channel
    for ref in D.DRAMS:
        cx, cy = D.dram_center(ref)
        zq = [p for p in D.PARTS if p.note == f"ZQ {ref}"][0]
        bd.footprint(zq, cx - 4.65, cy + 4.4, rot=90, back=True)
        caps = [p for p in D.PARTS if p.note.endswith(f" {ref}") and p.ref.startswith("C")]
        slots = {"VPP": [], "VREFCA": [], "VDD": []}
        for p in caps:
            slots[p.note.split()[0]].append(p)
        order = [(slots["VPP"][0], DECAP_DY["VPP"]), (slots["VREFCA"][0], DECAP_DY["VREFCA"])]
        vdd = sorted(slots["VDD"], key=lambda p: p.value != "1u")
        order += [(vdd[0], DECAP_DY["VDD_1u"]), (vdd[1], DECAP_DY["VDD_a"]), (vdd[2], DECAP_DY["VDD_b"])]
        for p, dy in order:
            bd.footprint(p, cx, cy + dy, rot=90, back=True)
    # bulk capacitors
    bulk = [p for p in D.PARTS if p.note == "VDD bulk"]
    for p, (x, y) in zip(bulk, [(45.5, 4.0), (45.5, 7.0), (86.0, 4.0), (86.0, 7.0)]):
        bd.footprint(p, x, y, rot=0, back=True)
    vpp_bulk = [p for p in D.PARTS if p.note == "VPP bulk"][0]
    bd.footprint(vpp_bulk, 126.0, 26.9, rot=0, back=True)
    # CK1 termination on the back, right above contacts 218/219, clear of the
    # band where the contact exits and plane stubs live
    ck1 = [p for p in D.PARTS if p.note == "CK1 term"][0]
    xm = (D.EDGE.contact_x(218) + D.EDGE.contact_x(219)) / 2
    bd.footprint(ck1, xm, D.CONTACT_TOP_Y - 3.0, rot=0, back=True)
    spd_c = [p for p in D.PARTS if p.note == "SPD"][0]
    bd.footprint(spd_c, 125.4, 22.2, rot=90, back=True)
    ret_caps = [p for p in D.PARTS if p.note == "VDD return"]
    ret_pos = [
        (30.00, 25.10, 90, False),   # DQ18
        (44.40, 26.40,  0, False),   # DQ26
        (54.60, 20.00, 90, True),    # ACT_N
        (58.20,  0.80,  0, False),   # BG0, A12
        (59.20,  3.20,  0, False),   # A11, A9, A5, A6
        (65.80,  3.60,  0, False),   # A1
        (75.50,  3.80,  0, True),    # BA0 (clear of BA1 lane at 73.8)
        (78.18, 25.00, 90, True),    # A16_RAS_N, CS0_N, A14_WE_N
        (103.80, 23.60, 90, False),  # DQ52
        (106.10, 21.30, 90, False),  # DQ43, DM6_N, DQ48
        (114.60, 23.40, 90, False),  # DQ55
        (120.80, 25.10,  0, False),  # DM7_N
    ]
    for p, (x, y, rot, back) in zip(ret_caps, ret_pos, strict=True):
        bd.footprint(p, x, y, rot=rot, back=back)


def fanout(bd):
    for ref in D.DRAMS:
        part = D.BY_REF[ref]
        for ball in X8.BALLS:
            net = part.pins[ball]
            if not net:
                continue
            bx, by = D.ball_xy(ref, ball)
            ox, oy = fanout_offset(ball)
            v = (round(bx + ox, 4), round(by + oy, 4))
            width = 0.2 if net in ("GND", "VDD", "VPP") else 0.1
            bd.track((bx, by), v, P.F_Cu, width, net)
            bd.via(v, net)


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
    bd.zone(P.In3_Cu, "VTT", 124.9, 0.6, 131.4, 17.95, 2, "VTT island")
    bd.zone(P.In6_Cu, "GND", 0, 0, W, H, 0, "GND plane 2")
    bd.zone(P.F_Cu, "VTT", 126.75, 0.9, 129.55, 17.95, 2, "VTT strip")
    bd.zone(P.F_Cu, "GND", 0, 0, W, H, 0, "GND top")
    bd.zone(P.B_Cu, "GND", 0, 0, W, H, 0, "GND bottom")
    bd.keepout_pour([P.F_Cu, P.B_Cu], 0, D.CONTACT_TOP_Y - 0.25, W, H + 1, "contacts: no pour, no vias")


STACKUP = """    (stackup
      (layer "F.SilkS" (type "Top Silk Screen"))
      (layer "F.Paste" (type "Top Solder Paste"))
      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "prepreg") (thickness 0.068) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In1.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 2" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In2.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 3" (type "prepreg") (thickness 0.2) (material "PP 1080x2") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In3.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 4" (type "core") (thickness 0.09) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In4.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 5" (type "prepreg") (thickness 0.613) (material "PP 7628x3") (epsilon_r 4.4) (loss_tangent 0.02))
      (layer "In5.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 6" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In6.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 7" (type "prepreg") (thickness 0.068) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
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
    t.SetText(f"DDR4 UDIMM 16GB 1Rx8  rev {D.REVISION}  CERN-OHL-S-2.0")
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
