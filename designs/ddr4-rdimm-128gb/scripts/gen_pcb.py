"""PCB generation for the 128 GB DDR4 RDIMM reference design.

The board mirrors the JEDEC RDIMM card: the contact band runs along the bottom
edge, the two DRAM ranks sit back to back in nine byte-lane columns, the
single 4RCD0232K register stands in the central bay and the SPD EEPROM with
its power flags sit at the right end. Every BGA ball that is not a power ball
gets a fan-out via through the interstitial sites of the package grid, and the
whole board is written as a 14 layer stackup (8 signal layers for routing,
In1/In3/In8/In10 GND, In5 VDD and In12 VPP/VTT planes) with impedance controlled widths.

All placement and ball positions come from design.py (chip_center, rcd_center,
ball_xy, rcd_ball_xy), so the board, the schematic and the netlist check agree
by construction.
"""

import math
import os
import re
import sys
import subprocess

import numpy as np
import pcbnew as P

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.join(REPO, "common", "tools"))
sys.path.insert(0, HERE)

import design as D
import project
import gen_schematic
from ddrgen.kicad import uid, find, find_all, parse
from ddrgen.viasites import dogbone, assign
from ddrgen.pinouts import ddr4_udimm_288 as EDGE
from ddrgen.pinouts import ddr4_rcd02_253 as RCD02

HW = project.HW
PCB_PATH = os.path.join(HW, f"{D.PROJECT}.kicad_pcb")
OX, OY = 50.0, 50.0
STOCK_FP = "/usr/share/kicad/footprints"
LOCAL_FP = os.path.join(D.REPO, "common", "kicad", "footprints")
W, H = D.CARD_W, D.CARD_H
# HDI laser microvias: the 0.8 mm staggered fanout pitch leaves a 0.40 mm
# midpoint half-pitch, and a 0.40 mm via keeps the track keep-out at
# INFL + VIA_D/2 + STAMP = 0.39 mm, so the threading gap collapses to 0.01 mm
# and the CA fly-by chains cannot escape the fanout fields. A 0.30 mm / 0.15 mm
# laser via drops the track keep-out to 0.34 mm, opening a 0.06 mm threading gap
# (and the via-vs-via gap from -0.14 to -0.04 mm), which unlocks the chains.
VIA_D, VIA_DRILL = 0.30, 0.15
UNCONNECTED = {}

# ------------------------------------------------------------------ layout grid

BACK = {ref for ref in D.DRAMS if D.rank_of(ref) == 1}   # back rank on B.Cu


def ball_xy(ref, ball):
    """Board position of a ball, delegated to design.py so the pad check in
    place() compares the footprint pad position against the same numbers the
    netlist check uses. The register is the single U1 in the central bay;
    the DRAM chips U16..U51 sit on the 0.8 mm x4 grid, front rank on F.Cu and
    back rank flipped onto B.Cu with the ball offsets mirrored in x."""
    if ref == "U1":
        return D.rcd_ball_xy(ball)
    return D.ball_xy(ref, ball)


def mm(v):
    # nearest nanometre: FromMM truncates, which puts a 65.225 mm site at
    # 65224999 nm and makes a track at the exact clearance fail by 1 nm
    return int(round(v * 1e6))


def pt(x, y):
    return P.VECTOR2I(mm(OX + x), mm(OY + y))


def load_schematic_netlist():
    """Net list of the four schematic sheets, read back as board nets.

    Every unconnected pad of every symbol is recorded here so the footprint
    can tie the pad to a net later. The net list is exported with kicad-cli
    and parsed with the ddrgen s-expression reader.
    """
    out = "/tmp/ddr_module_refdes_netlist.net"
    sch = os.path.join(HW, f"{D.PROJECT}.kicad_sch")
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format",
                    "kicadsexpr", "-o", out, sch], check=True, capture_output=True)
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


# ------------------------------------------------------------------ builder

class Builder:
    """The board itself: an empty 14 layer board, its nets, and the primitives
    that get added to it. Nets are created up front from design.py so the
    footprint pad loop can look them up by name."""

    def __init__(self):
        self.b = P.CreateEmptyBoard()
        # 12 copper layers: KiCad 10.0.8 cannot reload an odd copper layer
        # count, so the 11-layer plan becomes 12 (8 signal, 4 planes).
        self.b.SetCopperLayerCount(14)
        ds = self.b.GetDesignSettings()
        ds.SetBoardThickness(mm(1.40))
        self.nets = {}
        for n in D.all_nets():
            self.net(n)

    def net(self, name):
        """Create a net info item if it is not already in the map."""
        if name is None:
            return None
        if name not in self.nets:
            ni = P.NETINFO_ITEM(self.b, name)
            self.b.Add(ni)
            self.nets[name] = ni
        return self.nets[name]

    # ------------------------------------------------------------------ outline

    def seg(self, a, b, layer=P.Edge_Cuts, width=0.05):
        """One straight edge cut segment from a to b."""
        s = P.PCB_SHAPE(self.b)
        s.SetShape(P.SHAPE_T_SEGMENT)
        s.SetStart(pt(*a))
        s.SetEnd(pt(*b))
        s.SetLayer(layer)
        s.SetWidth(mm(width))
        self.b.Add(s)

    def arc(self, a, m, b, layer=P.Edge_Cuts, width=0.05):
        """Edge cut arc through midpoint m from a to b."""
        s = P.PCB_SHAPE(self.b)
        s.SetShape(P.SHAPE_T_ARC)
        s.SetArcGeometry(pt(*a), pt(*m), pt(*b))
        s.SetLayer(layer)
        s.SetWidth(mm(width))
        self.b.Add(s)

    def outline(self):
        """The MO-309 card outline: chamfered corners, two latch notches per
        side, the key notch and the contact ramps, all taken from the
        ddr4_udimm_288 card geometry so the RDIMM edge matches the UDIMM."""
        c = 1.25                      # top corner chamfers
        r = 0.75                      # notch corner radius
        nd = 1.5                      # side latch notch depth
        notches = [(H - 17.6, H - 14.6), (H - 11.0, H - 8.0)]   # y ranges
        rise = EDGE.EDGE_RISE         # contact band lift above the bottom edge
        path = []                     # ("L", point) straight, ("A", mid, end) arc

        # start at the top left chamfer and go clockwise around the card
        path += [("L", (0, c)), ("L", (c, 0)), ("L", (W - c, 0)), ("L", (W, c))]
        for y0, y1 in notches:        # right side, going down
            path += [("L", (W, y0)), ("L", (W - nd + r, y0)),
                     ("A", (W - nd + r - r * math.sin(math.pi / 4), y0 + r - r * math.cos(math.pi / 4)), (W - nd, y0 + r)),
                     ("L", (W - nd, y1 - r)),
                     ("A", (W - nd + r - r * math.sin(math.pi / 4), y1 - r + r * math.cos(math.pi / 4)), (W - nd + r, y1)),
                     ("L", (W, y1))]
        k0 = EDGE.KEY_CENTER_X - EDGE.KEY_WIDTH / 2
        k1 = EDGE.KEY_CENTER_X + EDGE.KEY_WIDTH / 2
        ktop = H - EDGE.KEY_DEPTH
        path += [("L", (W, H - rise)), ("L", (EDGE.RAMP_RIGHT[1], H - rise)), ("L", (EDGE.RAMP_RIGHT[0], H)),
                 ("L", (k1, H)), ("L", (k1, ktop + r)),
                 ("A", (EDGE.KEY_CENTER_X, ktop), (k0, ktop + r)),
                 ("L", (k0, H)), ("L", (EDGE.RAMP_LEFT[1], H)), ("L", (EDGE.RAMP_LEFT[0], H - rise)),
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

    # ------------------------------------------------------------------ footprints

    def footprint(self, part, x, y, rot=0, back=False, flip_lr=False):
        """Load a footprint from the library, place it, and tie every pad to
        a net. The ddr_modules library lives in the repo, the rest comes from
        the KiCad stock footprint directory."""
        lib, name = part.footprint.split(":")
        base = LOCAL_FP if lib == "ddr_modules" else STOCK_FP
        fp = P.FootprintLoad(os.path.join(base, lib + ".pretty"), name)
        if fp is None:
            raise RuntimeError(f"footprint not found: {part.footprint}")
        fp.SetFPID(P.LIB_ID(lib, name))
        fp.SetReference(part.ref)
        fp.SetValue(part.value)
        self.b.Add(fp)
        fp.SetPosition(pt(x, y))
        fp.SetOrientationDegrees(rot)
        if back:
            # the back rank is seen through the board: flipped left to right
            # (the DRAMs carry the JEDEC address mirroring), everything else
            # top to bottom
            fp.Flip(fp.GetPosition(),
                    P.FLIP_DIRECTION_LEFT_RIGHT if flip_lr else P.FLIP_DIRECTION_TOP_BOTTOM)
        sheet = part.sheet
        sheet_uuid = uid(D.PROJECT, "sheet", sheet)
        sym_uuid = uid(sheet, "sym", part.ref, 1)
        fp.SetPath(P.KIID_PATH(f"/{sheet_uuid}/{sym_uuid}"))
        title = {k: t for k, t, _ in gen_schematic.SHEETS}[sheet]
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

    # ------------------------------------------------------------------ tracks and vias

    def track(self, a, b, layer, width, net):
        t = P.PCB_TRACK(self.b)
        t.SetStart(pt(*a))
        t.SetEnd(pt(*b))
        t.SetLayer(layer)
        t.SetWidth(mm(width))
        t.SetNet(self.net(net))
        self.b.Add(t)

    def via(self, p, net, dia=VIA_D, drill=VIA_DRILL):
        """A through via: 0.4 mm pad, 0.2 mm drill by default, F.Cu and B.Cu
        pair. The register fan-out passes smaller sizes (0.3/0.15) because the
        0.5 x 0.65 mm interstitial sites only allow it."""
        v = P.PCB_VIA(self.b)
        v.SetPosition(pt(*p))
        v.SetLayerPair(P.F_Cu, P.B_Cu)
        v.SetWidth(mm(dia))
        v.SetDrill(mm(drill))
        v.SetNet(self.net(net))
        self.b.Add(v)
        return v

    # ------------------------------------------------------------------ zones

    def zone(self, layer, net, x0, y0, x1, y1, priority=0, name=""):
        """A pour area on one layer. Full connection on the inner layers,
        thermal relief on the outer copper layers."""
        z = P.ZONE(self.b)
        z.SetLayer(layer)
        if net:
            z.SetNet(self.net(net))
        z.SetAssignedPriority(priority)
        z.SetZoneName(name)
        inner = layer not in (P.F_Cu, P.B_Cu)
        # Inner planes: 0.10 mm clearance and min width, so a 0.3/0.15 via gets a
        # 0.275 mm radius antipad (hole clearance 0.075 + 0.20) and 0.65 mm pitch
        # fan-out rows keep a 0.10 mm copper web instead of a slot. The outer
        # pours keep 0.15.
        z.SetLocalClearance(mm(0.10 if inner else 0.15))
        z.SetMinThickness(mm(0.10 if inner else 0.15))
        if not inner:
            # no isolated copper islands on the outer GND pours
            z.SetIslandRemovalMode(P.ISLAND_REMOVAL_MODE_ALWAYS)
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
        """A rule area that blocks pours and vias, used over the contact band."""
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

    # ------------------------------------------------------------------ fan-out

# Fan-out via sites recorded during dram_fanout/rcd_fanout: (ref, ball) ->
# (x, y) in board mm, the point route.py starts every track from.
FANOUT = {}


def fanout_via(ref, ball):
    """Fan-out via site of a ball, as recorded by the fan-out pass."""
    return FANOUT[(ref, ball)]


def _prefer(b, site):
    """Cost of a site for a ball: the lower, the closer to the chip centre."""
    cx, cy = D.chip_center(b[1])
    return abs(site[0] - cx) + abs(site[1] - cy)


def _seg_dist(p, a, b):
    """Distance of point p to the segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    ll = dx * dx + dy * dy
    t = 0.0 if ll == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / ll))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


def _fallback_site(b, balls, site_net):
    """A site for a ball assign() could not place: the nearest interstitial
    point that clears every foreign ball and every assigned site, with the
    dogbone path checked the same way. None when nothing fits."""
    side, ref, ball, bx, by, net = b
    others = [q for q in balls if q[:3] != b[:3]]
    offsets = []
    for sx in (1, -1):
        for sy in (1, -1):
            for i in range(3):
                for j in range(3):
                    offsets.append((sx * (0.4 + 0.8 * i), sy * (0.4 + 0.8 * j)))
    offsets.sort(key=lambda o: o[0] * o[0] + o[1] * o[1])
    for ox, oy in offsets:
        s = (round(bx + ox, 4), round(by + oy, 4))
        if any(q[5] != net and math.hypot(s[0] - q[3], s[1] - q[4]) < 0.45
               for q in others):
            continue
        if any(math.hypot(s[0] - s2[0], s[1] - s2[1]) < 0.5 for s2 in site_net):
            continue
        pts = dogbone(bx, by, s)
        if any(q[5] != net and any(_seg_dist((q[3], q[4]), a, c) < 0.35
                                   for a, c in zip(pts, pts[1:])) for q in others):
            continue
        if any(any(_seg_dist(s2, a, c) < 0.35 for a, c in zip(pts, pts[1:]))
               for s2 in site_net):
            continue
        return s
    return None


# The back rank sits back to back on the front one (mirror symmetry about the
# card centre), so a back ball lands coincident with a front ball of a different
# net; at each coincident site the two nets contest the same interstitial via
# positions. The back-rank ground balls therefore ride the B.Cu ground pour on
# thermal relief (stitched to the In1/In7 GND planes by the front-rank ground
# through vias) instead of demanding a via of their own. Every other ball,
# front and back, gets a fan-out via. The back rank is mirrored in x, so the
# mirrored CA balls of a front/back pair land on the same spot and share one
# fan-out via (ddrgen.viasites groups them as one demand).
BACK_FANOUT_EXCLUDE = set()

# Nets whose balls may share a fan-out site and take the wider dog-bone.
SUPPLY_NETS = {"GND", "VDD", "VPP", "VTT", "VREFCA", "QVREFCA", "VDDSPD"}


def dram_fanout(bd):
    """Through vias for the DRAM balls on the 0.8 mm x4 grid. assign() in
    ddrgen.viasites matches the signal balls first, then lets the supply
    balls share a site of their own net."""
    supply = SUPPLY_NETS
    balls = []
    for ref in [f"U{i}" for i in range(16, 52)]:
        part = D.BY_REF[ref]
        side = "B" if ref in BACK else "F"
        for ball in part.pins:
            n = part.pins[ball]
            if not n:
                continue
            if side == "B" and n in BACK_FANOUT_EXCLUDE:
                continue
            bx, by = ball_xy(ref, ball)
            balls.append((side, ref, ball, bx, by, n))
    asg, site_net, still = assign(balls, supply, _prefer)
    # stacked ranks interlace their ball grids, so assign() can run out of
    # sites for the back rank: place the leftovers by hand on the first
    # interstitial point that clears every other ball and every assigned site
    for b in still:
        site = _fallback_site(b, balls, site_net)
        if site is None:
            raise SystemExit(f"fan-out: no via site for {(b[1], b[2], b[5])}")
        asg[b[:3]] = site
        site_net[site] = b[5]
    for b in balls:
        site = asg.get(b[:3])
        if site is None:
            continue
        FANOUT[(b[1], b[2])] = site
        n = b[5]
        layer = P.B_Cu if b[0] == "B" else P.F_Cu
        width = 0.2 if n in supply else 0.1
        PENDING.append((b[1], b[2], b[3], b[4], n, site, layer, width, False))
    for s, n in site_net.items():
        SITE_NET[s] = n


def rcd_fanout(bd):
    """Single register fan-out on the MO-307A dual-pitch grid (0.5 mm x,
    0.65 mm y).

    candidate_sites() in ddrgen.viasites steps by one pitch in both axes,
    which does not exist on the dual-pitch register grid, so the sites are
    computed by hand here: every ball takes the first free diagonal
    interstitial site (0.25 mm, 0.325 mm out), supply balls share a site that
    already carries their own net. The register sits alone in the central
    bay, so no 1.5-pitch sites are needed. A diagonal site sits 0.41 mm from
    the four surrounding 0.2 mm ball pads, so the standard 0.4/0.2 mm vias
    leave 0.11 mm of copper and 0.21 mm of hole clearance: both inside the
    project rules without a local exception. The supply dog-bones are 0.15 mm
    wide so they keep 0.1 mm to the neighbouring fan-out vias."""
    supply = SUPPLY_NETS
    px, py = RCD02.PITCH_X, RCD02.PITCH_Y
    part = D.BY_REF["U1"]
    used, net_of = set(), {}
    missing = []
    for ball in part.pins:
        n = part.pins[ball]
        if not n:
            continue
        bx, by = ball_xy("U1", ball)
        cs = [(round(bx + sx * px / 2, 4), round(by + sy * py / 2, 4))
              for sx in (1, -1) for sy in (1, -1)]
        site = None
        for s in cs:
            if net_of.get(s) == n:
                site = s
                break
        if site is None:
            for s in cs:
                if s not in used:
                    site = s
                    break
        if site is None:
            missing.append(("U1", ball, n))
            continue
        FANOUT[("U1", ball)] = site
        used.add(site)
        net_of.setdefault(site, n)
        width = 0.15 if n in supply else 0.1
        # straight dog-bone, deferred until the corridor pass has run
        PENDING.append(("U1", ball, bx, by, n, site, P.F_Cu, width, True))
    for s, n in net_of.items():
        SITE_NET[s] = n
    if missing:
        raise SystemExit(f"register fan-out: no site for "
                         f"{[(m[0], m[1], m[2]) for m in missing[:20]]}")


# Deferred fan-out emission: (ref, ball, bx, by, net, site, layer, width,
# straight). dram_fanout/rcd_fanout plan the sites, corridor_fix() re-places
# the sites that sit on a CA fly-by crossing lane, and emit_fanout() writes
# the dog-bones and vias once.
PENDING = []
SITE_NET = {}

# A CA fly-by crossing lane: no via site may sit within CORRIDOR_R of the
# lane centre and no dog-bone may cross it. Under the dual-branch RDIMM
# topology no chain crosses the field any more (the longest branch hop runs
# from the register to its nearest column, ~11 mm), so no lane is derived and
# the corridor pass is a no-op; the machinery stays for hop geometries above
# CORRIDOR_HOP_MIN. The lanes are the straight lines between the fan-out sites
# of consecutive branch chain nodes longer than CORRIDOR_HOP_MIN, derived from
# the planned sites themselves.
CORRIDOR_R = 0.45
CORRIDOR_HOP_MIN = 20.0
CORRIDOR_END_EXEMPT = 1.2   # a site within this of a lane end IS the lane


def _corridor_segs():
    """One representative lane per crossing chip pair, over the two symmetric
    branch chains of every CA net. The dual-branch topology leaves no hop
    above CORRIDOR_HOP_MIN, so this returns no lanes on this board."""
    by_key = {(e[0], e[1]): e for e in PENDING}
    segs, seen = [], set()
    for net in sorted(D.CA_FLYBY):
        for chain in D.ca_branches(net).values():
            order = [t for t in chain if t[0] != "J1"]
            for i in range(len(order) - 1):
                a, c = order[i], order[i + 1]
                if a not in by_key or c not in by_key:
                    continue
                pa, pc = by_key[a][5], by_key[c][5]
                if math.hypot(pa[0] - pc[0], pa[1] - pc[1]) < CORRIDOR_HOP_MIN:
                    continue
                key = (a[0], c[0])
                if key in seen:
                    continue
                seen.add(key)
                segs.append((pa, pc))
    return segs


def _site_clear(site, net, self_key, balls, pads):
    """Validation for a re-placed site against foreign sites and every real
    pad of the chips (including the unconnected pads that carry no net and
    therefore never enter PENDING). Rule minima: via 0.30 disc + 0.10
    clearance; pads take their real half extent, up to 0.20."""
    for ( bref, bball, bx, by, bnet, bsite, _l, _w, _s ) in balls:
        if (bref, bball) == self_key:
            continue
        if bnet != net and math.hypot(site[0] - bx, site[1] - by) < 0.38:
            return False
        if math.hypot(site[0] - bsite[0], site[1] - bsite[1]) < 0.43 \
                and bnet != net:
            return False
    for pref, pball, px, py, r in pads:
        if (pref, pball) == self_key:
            continue
        if math.hypot(site[0] - px, site[1] - py) < 0.15 + r + 0.10:
            return False
    return True


def _pad_list(bd):
    """Real pad centres and half extents for every chip ball, from the placed
    footprints: (ref, ball, x, y, r) in board mm."""
    out = []
    for fp in bd.b.Footprints():
        ref = fp.GetReference()
        if ref != "U1" and ref not in D.DRAMS:
            continue
        for pad in fp.Pads():
            p = pad.GetPosition()
            sz = pad.GetSize()
            r = max(sz.x, sz.y) / 2e6
            # board mm of the design frame: the placed board carries the
            # (OX, OY) placement offset, the fan-out plan does not
            out.append((ref, pad.GetPadName(),
                        p.x / 1e6 - OX, p.y / 1e6 - OY, r))
    return out


def corridor_fix(bd):
    """Re-place the fan-out sites that block a CA fly-by crossing lane so the
    router has a clear corridor for long hops. The dual-branch topology leaves
    no CA hop above the corridor threshold, so this is a no-op on this board;
    only sites that sit on a lane move, so every other route keeps its
    geometry."""
    segs = _corridor_segs()
    pads = _pad_list(bd)
    if not segs:
        print("corridor fix: no crossing lanes derived")
        return 0
    moved = 0
    for idx in range(len(PENDING)):
        e = PENDING[idx]
        ref, ball, bx, by, net, site = e[0], e[1], e[2], e[3], e[4], e[5]
        on_lane = False
        for a, c in segs:
            if _seg_dist(site, a, c) < CORRIDOR_R and \
                    math.hypot(site[0] - a[0], site[1] - a[1]) > CORRIDOR_END_EXEMPT and \
                    math.hypot(site[0] - c[0], site[1] - c[1]) > CORRIDOR_END_EXEMPT:
                on_lane = True
                break
        if not on_lane:
            continue
        # nearest lane gives the perpendicular shift direction
        best = min(segs, key=lambda ac: _seg_dist(site, ac[0], ac[1]))
        ax, ay = best[0]
        cx, cy = best[1]
        ll = (cx - ax) ** 2 + (cy - ay) ** 2
        ux, uy = (cx - ax) / math.sqrt(ll), (cy - ay) / math.sqrt(ll)
        nx, ny = -uy, ux
        cands = []
        for s in (0.5, -0.5, 0.8, -0.8, 1.1, -1.1, 1.5, -1.5, 2.0, -2.0):
            cands.append((round(site[0] + s * nx, 4), round(site[1] + s * ny, 4)))
        for sx in (1, -1):
            for sy in (1, -1):
                for i in range(3):
                    for j in range(3):
                        cands.append((round(bx + sx * (0.4 + 0.8 * i), 4),
                                      round(by + sy * (0.4 + 0.8 * j), 4)))
        new = None
        for s in cands:
            # the fan-out envelope: assign() never puts a site above
            # y = 27.2, and the J1 power landings the router drops later sit
            # at y ~ 27.75 inside the contact band -- a re-placed site must
            # stay inside the envelope or it collides with a landing via
            if s[1] > 27.2:
                continue
            if not _site_clear(s, net, (ref, ball), PENDING, pads):
                continue
            # the dog-bone itself must stay off every lane and off foreign
            # copper: 0.05 half width + 0.15 via radius + 0.10 clearance
            pts = [(bx, by), s] if e[8] else dogbone(bx, by, s)
            bad = False
            for a2, c2 in segs:
                for p1, p2 in zip(pts, pts[1:]):
                    if _seg_seg((p1, p2), (a2, c2)) < 0.33:
                        bad = True
                        break
                if bad:
                    break
            if not bad:
                for pref, pball, px, py, r in pads:
                    if (pref, pball) == (ref, ball):
                        continue
                    if any(_seg_dist((px, py), p1, p2) < e[7] / 2 + r + 0.10
                           for p1, p2 in zip(pts, pts[1:])):
                        bad = True
                        break
                if bad:
                    continue
            if not bad:
                for o in PENDING:
                    if (o[0], o[1]) == (ref, ball):
                        continue
                    if o[4] != net:
                        if any(_seg_dist((o[2], o[3]), p1, p2) < 0.30
                               for p1, p2 in zip(pts, pts[1:])):
                            bad = True
                            break
                        if any(_seg_dist(o[5], p1, p2) < 0.33
                               for p1, p2 in zip(pts, pts[1:])):
                            bad = True
                            break
                    if math.hypot(o[5][0] - s[0], o[5][1] - s[1]) < 0.43 \
                            and o[4] != net:
                        bad = True
                        break
            if not bad:
                new = s
                break
        if new is None:
            print("corridor fix: no free site for %s %s (lane stays sealed)"
                  % (ref, ball))
            continue
        PENDING[idx] = (ref, ball, bx, by, net, new, e[6], e[7], e[8])
        FANOUT[(ref, ball)] = new
        moved += 1
    print("corridor fix: %d lanes, %d sites re-placed" % (len(segs), moved))
    return moved


def _seg_seg(p1p2, a1a2):
    """Minimum distance between two segments (coarse sampling is enough at
    the sub-0.3 mm scales here)."""
    (p1, p2), (a, c) = p1p2, a1a2
    n = 12
    d = 1e9
    for i in range(n + 1):
        t = i / n
        x = p1[0] + (p2[0] - p1[0]) * t
        y = p1[1] + (p2[1] - p1[1]) * t
        d = min(d, _seg_dist((x, y), a, c))
    return d


def emit_fanout(bd):
    """Write the dog-bones and one via per site. The via comes from the
    (possibly re-placed) PENDING entry, not from the pre-corridor SITE_NET
    snapshot, so a moved site never leaves a dangling dog-bone behind."""
    seen = set()
    for ref, ball, bx, by, net, site, layer, width, straight in PENDING:
        pts = [(bx, by), site] if straight else dogbone(bx, by, site)
        for a, c in zip(pts, pts[1:]):
            bd.track(a, c, layer, width, net)
        if site in seen:
            continue
        seen.add(site)
        bd.via(site, net)


# ------------------------------------------------------------------ passives helpers

def _rect_seg_dist(px, py, hx, hy, a, c):
    """Distance of an axis-aligned pad rectangle to a track segment. The
    segment is first clipped against the rectangle (Cyrus-Beck): a segment
    that enters the rectangle has distance 0 -- the vertex-pair minimum below
    does not see it, because a crossing segment touches no corner. When the
    sets are disjoint the minimum is reached at a vertex of one of them, so
    the four rectangle corners against the segment and the two segment
    endpoints against the rectangle cover it."""
    t0, t1 = 0.0, 1.0
    dx, dy = c[0] - a[0], c[1] - a[1]
    for p, d, lo, hi in ((a[0] - px, dx, -hx, hx),
                         (a[1] - py, dy, -hy, hy)):
        if abs(d) < 1e-12:
            if p < lo or p > hi:
                return _rect_seg_disjoint(px, py, hx, hy, a, c)
            continue
        ta, tb = (lo - p) / d, (hi - p) / d
        if ta > tb:
            ta, tb = tb, ta
        t0 = max(t0, ta)
        t1 = min(t1, tb)
        if t0 > t1:
            return _rect_seg_disjoint(px, py, hx, hy, a, c)
    return 0.0


def _rect_seg_disjoint(px, py, hx, hy, a, c):
    """Vertex-pair minimum distance of a disjoint pad rectangle and segment."""
    def pt_rect(x, y):
        dx = max(abs(x - px) - hx, 0.0)
        dy = max(abs(y - py) - hy, 0.0)
        return math.hypot(dx, dy)
    def pt_seg(x, y):
        dx, dy = c[0] - a[0], c[1] - a[1]
        ll = dx * dx + dy * dy
        t = 0.0 if ll == 0 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / ll))
        return math.hypot(a[0] + t * dx - x, a[1] + t * dy - y)
    d = min(pt_rect(a[0], a[1]), pt_rect(c[0], c[1]))
    for sx in (px - hx, px + hx):
        for sy in (py - hy, py + hy):
            d = min(d, pt_seg(sx, sy))
    return d


# ------------------------------------------------------------------ passives

# In10 carries the VPP rail over the whole card; the VTT rail is cut out of it
# on these rectangles (card-local mm, x0 y0 x1 y1): the left strip, the thin
# band above the contact band, the island and corridor in the central bay, the
# top right band and the right strip. VTT_REGIONS is mutable on purpose:
# fix_vtt_regions() moves an edge when a DRAM VPP fan-out via would sit inside.
VTT_REGIONS = {
    # down to the card edge like the island, so the B.Cu/In9 finger exits of
    # DQ0_5, DQ0_1 and DQS9_P start under VTT and never cross its edge; the
    # right side sits midway between the DQS9_P and DQS9_N fingers
    "left_strip": (0.30, 0.30, 8.875, 30.95),
    "top_left": (0.30, 0.30, 71.50, 3.00),
    # the island runs down to the card edge so the B.Cu finger exits under it
    # (DPAR, DBA1) never cross its In9/B keep-out band; its sides sit midway
    # between fingers (DA2/VDD at 63.70/64.55, DBA1/DA10 at 75.60/76.45)
    "island": (64.125, 22.95, 76.025, 30.95),
    "corridor": (70.90, 0.30, 73.20, 22.95),
    "top_right": (70.90, 0.30, 133.05, 3.00),
    "right_strip": (124.95, 0.30, 133.05, 26.00),
}
VPP_BRIDGES = [(4.8, 70.10, 74.00), (6.6, 70.10, 74.00)]   # (y, x0, x1), B.Cu, 0.5 mm
VTT_LANDING = (67.95, 27.75)       # J1 pin 77 landing

# clearances used by the placement validity check (mm)
PAD_CLR = 0.12        # copper to foreign copper
HOLE_CLR = 0.22       # copper to via hole edge (project rule 0.20)
HOLE_HOLE = 0.27      # hole edge to hole edge (project rule 0.25)
EDGE_PAD = 0.35       # pad to board edge
EDGE_VIA = 0.30       # via copper to board edge
CRT_GAP = 0.05        # courtyard to courtyard
TRK_W = 0.25          # pad to via link width
X_MIN, X_MAX, Y_MAX = 1.80, 131.55, 28.10
VIA_Y_MAX = 27.95


def _in_rect(x, y, r, m=0.0):
    return r[0] - m <= x <= r[2] + m and r[1] - m <= y <= r[3] + m


_TERM_VIA = None      # (net, rect) while a strip termination is placed


def _via_region_ok(net, x, y):
    """A VTT via must sit inside a VTT rectangle shrunk by 0.35, a VPP via
    outside every rectangle grown by 0.35; the signal via of a termination in
    an end strip stays inside that strip (its B.Cu dog-bone may not cross the
    VTT/VPP split); other nets go anywhere."""
    if _TERM_VIA is not None and net == _TERM_VIA[0]:
        return _in_rect(x, y, _TERM_VIA[1], -0.35)
    if net == "VTT":
        return any(_in_rect(x, y, r, -0.35) for r in VTT_REGIONS.values())
    if net == "VPP":
        return not any(_in_rect(x, y, r, 0.35) for r in VTT_REGIONS.values())
    return True


def _ss_dist(a, b, c, d):
    """Exact distance between segments a-b and c-d."""
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2 = orient(a, b, c), orient(a, b, d)
    o3, o4 = orient(c, d, a), orient(c, d, b)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(_seg_dist(a, c, d), _seg_dist(b, c, d),
               _seg_dist(c, a, b), _seg_dist(d, a, b))


def _gap(p, q):
    """Edge to edge distance of two copper primitives: ('c', x, y, r) disc,
    ('r', x, y, hx, hy) axis aligned rectangle, ('s', a, b, hw) capsule."""
    if p[0] > q[0]:
        p, q = q, p
    kp, kq = p[0], q[0]
    if kp == "c" and kq == "c":
        return math.hypot(p[1] - q[1], p[2] - q[2]) - p[3] - q[3]
    if kp == "c" and kq == "r":
        dx = max(abs(p[1] - q[1]) - q[3], 0.0)
        dy = max(abs(p[2] - q[2]) - q[4], 0.0)
        return math.hypot(dx, dy) - p[3]
    if kp == "c" and kq == "s":
        return _seg_dist((p[1], p[2]), q[1], q[2]) - q[3] - p[3]
    if kp == "r" and kq == "r":
        dx = max(abs(p[1] - q[1]) - p[3] - q[3], 0.0)
        dy = max(abs(p[2] - q[2]) - p[4] - q[4], 0.0)
        return math.hypot(dx, dy)
    if kp == "r" and kq == "s":
        return _rect_seg_dist(p[1], p[2], p[3], p[4], q[1], q[2]) - q[3]
    return _ss_dist(p[1], p[2], q[1], q[2]) - p[3] - q[3]


def _bbox(p):
    if p[0] == "c":
        return (p[1] - p[3], p[2] - p[3], p[1] + p[3], p[2] + p[3])
    if p[0] == "r":
        return (p[1] - p[3], p[2] - p[4], p[1] + p[3], p[2] + p[4])
    a, c, hw = p[1], p[2], p[3]
    return (min(a[0], c[0]) - hw, min(a[1], c[1]) - hw,
            max(a[0], c[0]) + hw, max(a[1], c[1]) + hw)


class CopperIndex:
    """Grid hash of the copper of the board (layers 'F' and 'B'), the via
    holes ('H') and the board edge ('E'), for the placement validity check."""
    CELL = 1.0

    def __init__(self):
        self.items = []
        self.cells = {}

    def add(self, layer, net, prim):
        i = len(self.items)
        self.items.append((layer, net, prim))
        x0, y0, x1, y1 = _bbox(prim)
        c = self.CELL
        for ix in range(math.floor(x0 / c), math.floor(x1 / c) + 1):
            for iy in range(math.floor(y0 / c), math.floor(y1 / c) + 1):
                self.cells.setdefault((layer, ix, iy), []).append(i)

    def near(self, layer, prim, reach):
        x0, y0, x1, y1 = _bbox(prim)
        c = self.CELL
        seen = set()
        for ix in range(math.floor((x0 - reach) / c), math.floor((x1 + reach) / c) + 1):
            for iy in range(math.floor((y0 - reach) / c), math.floor((y1 + reach) / c) + 1):
                for i in self.cells.get((layer, ix, iy), ()):
                    if i not in seen:
                        seen.add(i)
                        yield self.items[i]


def _arc_points(a, m, c, n=8):
    """Sample the arc through three points."""
    ax, ay = a
    bx, by = m
    cx, cy = c
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return [a, c]
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay)
          + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx)
          + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    a0 = math.atan2(ay - uy, ax - ux)
    am = math.atan2(by - uy, bx - ux)
    a1 = math.atan2(cy - uy, cx - ux)
    # sweep from a0 through am to a1
    def norm(t):
        while t < 0:
            t += 2 * math.pi
        return t
    s_m, s_1 = norm(am - a0), norm(a1 - a0)
    sweep = s_1 if s_m <= s_1 else s_1 - 2 * math.pi
    return [(ux + r * math.cos(a0 + sweep * k / n), uy + r * math.sin(a0 + sweep * k / n))
            for k in range(n + 1)]


class Placer:
    """Validity check and commit for the passives placed after the fan-out.
    The copper index is read back from the board, so every fan-out dog-bone,
    via and pad is known; each accepted placement is added to it."""

    def __init__(self, bd):
        self.bd = bd
        self.idx = CopperIndex()
        self.crt = {"F": [], "B": []}
        self.tpl = {}
        self.table = []
        self.vias_added = []
        self.read_board()

    def _card(self, p):
        return (p.x / 1e6 - OX, p.y / 1e6 - OY)

    def read_board(self):
        b = self.bd.b
        for t in b.Tracks():
            net = t.GetNetname() or None
            if t.Type() == P.PCB_VIA_T:
                x, y = self._card(t.GetStart())
                r = t.GetWidth(P.F_Cu) / 2e6
                for ly in ("F", "B"):
                    self.idx.add(ly, net, ("c", x, y, r))
                self.idx.add("H", net, ("c", x, y, t.GetDrill() / 2e6))
            else:
                ly = "F" if t.GetLayer() == P.F_Cu else "B" if t.GetLayer() == P.B_Cu else None
                if ly:
                    self.idx.add(ly, net, ("s", self._card(t.GetStart()),
                                           self._card(t.GetEnd()), t.GetWidth() / 2e6))
        for fp in b.Footprints():
            for pad in fp.Pads():
                net = pad.GetNetname() or None
                bb = pad.GetBoundingBox()
                cx, cy = self._card(bb.GetCenter())
                hx, hy = bb.GetWidth() / 2e6, bb.GetHeight() / 2e6
                if pad.GetShape() == P.PAD_SHAPE_CIRCLE:
                    prim = ("c", cx, cy, max(hx, hy))
                else:
                    prim = ("r", cx, cy, hx, hy)
                for ly, lid in (("F", P.F_Cu), ("B", P.B_Cu)):
                    if pad.IsOnLayer(lid):
                        self.idx.add(ly, net, prim)
            for ly, lid in (("F", P.F_CrtYd), ("B", P.B_CrtYd)):
                box = None
                for g in fp.GraphicalItems():
                    if g.GetLayer() == lid:
                        bb = g.GetBoundingBox()
                        x0, y0 = self._card(bb.GetOrigin())
                        x1, y1 = self._card(bb.GetEnd())
                        box = (x0, y0, x1, y1) if box is None else (
                            min(box[0], x0), min(box[1], y0), max(box[2], x1), max(box[3], y1))
                if box:
                    self.crt[ly].append(box)
        # board edge, split into short pieces so the grid stays selective
        for d in b.GetDrawings():
            if d.GetLayer() != P.Edge_Cuts:
                continue
            if d.GetShape() == P.SHAPE_T_SEGMENT:
                pts = [self._card(d.GetStart()), self._card(d.GetEnd())]
            elif d.GetShape() == P.SHAPE_T_ARC:
                pts = _arc_points(self._card(d.GetStart()), self._card(d.GetArcMid()),
                                  self._card(d.GetEnd()))
            else:
                continue
            for a, c in zip(pts, pts[1:]):
                n = max(1, int(math.hypot(c[0] - a[0], c[1] - a[1]) / 2.0) + 1)
                for k in range(n):
                    p0 = (a[0] + (c[0] - a[0]) * k / n, a[1] + (c[1] - a[1]) * k / n)
                    p1 = (a[0] + (c[0] - a[0]) * (k + 1) / n, a[1] + (c[1] - a[1]) * (k + 1) / n)
                    self.idx.add("E", None, ("s", p0, p1, 0.0))

    # ------------------------------------------------------------ templates

    def template(self, part, rot, back):
        key = (part.footprint, rot, back)
        if key in self.tpl:
            return self.tpl[key]
        lib, name = part.footprint.split(":")
        base = LOCAL_FP if lib == "ddr_modules" else STOCK_FP
        fp = P.FootprintLoad(os.path.join(base, lib + ".pretty"), name)
        fp.SetPosition(pt(0, 0))
        fp.SetOrientationDegrees(rot)
        c = fp.GetPosition()
        # the back face is the front one mirrored top to bottom about the
        # footprint position (Flip needs a footprint on a board, so mirror here;
        # commit() checks the result against the placed footprint)
        sgn = -1.0 if back else 1.0
        pads = []
        for pad in fp.Pads():
            p = pad.GetPosition()
            bb = pad.GetBoundingBox()
            shape = "c" if pad.GetShape() == P.PAD_SHAPE_CIRCLE else "r"
            pads.append((pad.GetNumber(), (p.x - c.x) / 1e6, sgn * (p.y - c.y) / 1e6, shape,
                         bb.GetWidth() / 2e6, bb.GetHeight() / 2e6))
        box = None
        for g in fp.GraphicalItems():
            if g.GetLayer() == P.F_CrtYd:
                bb = g.GetBoundingBox()
                x0, y0 = (bb.GetX() - c.x) / 1e6, sgn * (bb.GetY() - c.y) / 1e6
                x1, y1 = x0 + bb.GetWidth() / 1e6, sgn * (bb.GetY() - c.y + bb.GetHeight()) / 1e6
                x0, x1, y0, y1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
                box = (x0, y0, x1, y1) if box is None else (
                    min(box[0], x0), min(box[1], y0), max(box[2], x1), max(box[3], y1))
        t = {"pads": pads, "crt": box}
        self.tpl[key] = t
        return t

    # ------------------------------------------------------------ validity

    def _check_prim(self, layer, net, prim, clr, own, edge_min):
        """Copper clearance, hole clearance and board edge of one primitive
        against the board index and against the candidate's own items."""
        for ly2, n2, p2 in self.idx.near(layer, prim, 0.4):
            if net is not None and n2 == net:
                continue
            if _gap(prim, p2) < clr:
                return False
        for ly2, n2, p2 in self.idx.near("H", prim, 0.4):
            if _gap(prim, p2) < HOLE_CLR:
                return False
        for ly2, n2, p2 in self.idx.near("E", prim, 0.6):
            if _gap(prim, p2) < edge_min:
                return False
        for ly2, n2, p2, skip_hole in own:
            if ly2 != layer or (net is not None and n2 == net):
                continue
            if _gap(prim, p2) < clr:
                return False
        return True

    def spot_ok(self, part, x, y, rot, back, vias=None, box=None, dists=(0.8, 0.7, 0.9, 0.6, 1.0),
                dirs="o"):
        """Validity of one footprint candidate with the local vias it needs.
        vias maps a pad number to the net of its via (pad to via link of
        TRK_W). Returns the placement dict or None."""
        tpl = self.template(part, rot, back)
        ly = "B" if back else "F"
        pads = []
        for num, dx, dy, shape, hx, hy in tpl["pads"]:
            px, py = x + dx, y + dy
            prim = ("c", px, py, max(hx, hy)) if shape == "c" else ("r", px, py, hx, hy)
            if px - hx < X_MIN or px + hx > X_MAX or py + hy > Y_MAX:
                return None
            if box and (px - hx < box[0] or px + hx > box[2] or py - hy < box[1] or py + hy > box[3]):
                return None
            pads.append((num, px, py, prim, part.pins.get(num)))
        if tpl["crt"]:
            c0 = tpl["crt"]
            r = (x + c0[0], y + c0[1], x + c0[2], y + c0[3])
            for o in self.crt[ly]:
                if (r[0] < o[2] + CRT_GAP and o[0] < r[2] + CRT_GAP
                        and r[1] < o[3] + CRT_GAP and o[1] < r[3] + CRT_GAP):
                    return None
        own = []      # (layer, net, prim, _) of the candidate itself
        for num, px, py, prim, net in pads:
            if not self._check_prim(ly, net, prim, PAD_CLR, own, EDGE_PAD):
                return None
        for num, px, py, prim, net in pads:
            own.append((ly, net, prim, False))
        cx = sum(p[1] for p in pads) / len(pads)
        cy = sum(p[2] for p in pads) / len(pads)
        out_vias, out_tracks = [], []
        for num, vnet in (vias or {}).items():
            pad = next(p for p in pads if p[0] == num)
            ux, uy = pad[1] - cx, pad[2] - cy
            n = math.hypot(ux, uy) or 1.0
            ux, uy = ux / n, uy / n
            dirs_l = [(ux, uy)]
            if dirs == "any":
                dirs_l += [(-uy, ux), (uy, -ux), (-ux, -uy)]
            placed = None
            for dux, duy in dirs_l:
                for d in dists:
                    vx, vy = pad[1] + dux * d, pad[2] + duy * d
                    if vy > VIA_Y_MAX or not _via_region_ok(vnet, vx, vy):
                        continue
                    if self._via_ok(vx, vy, vnet, ly, pad, own):
                        placed = (vx, vy, vnet)
                        break
                if placed:
                    break
            if not placed:
                return None
            vx, vy, vnet = placed
            seg = ("s", (pad[1], pad[2]), (vx, vy), TRK_W / 2)
            vp = ("c", vx, vy, VIA_D2 / 2)
            for l2 in ("F", "B"):
                own.append((l2, vnet, vp, False))
            own.append((ly, vnet, seg, True))
            out_vias.append((vx, vy, vnet))
            out_tracks.append(((pad[1], pad[2]), (vx, vy), vnet))
        return {"x": x, "y": y, "rot": rot, "back": back, "vias": out_vias,
                "tracks": out_tracks, "pads": [(p[0], p[1], p[2]) for p in pads]}

    def _via_ok(self, vx, vy, vnet, ly, pad, own):
        vp = ("c", vx, vy, VIA_D2 / 2)
        hole = ("c", vx, vy, VIA_DRILL2 / 2)
        seg = ("s", (pad[1], pad[2]), (vx, vy), TRK_W / 2)
        for l2 in ("F", "B"):
            if not self._check_prim(l2, vnet, vp, PAD_CLR, own, EDGE_VIA):
                return False
        # hole against every copper item on both layers (the own link ends in it)
        for l2 in ("F", "B"):
            for ly2, n2, p2 in self.idx.near(l2, hole, 0.4):
                if _gap(hole, p2) < HOLE_CLR:
                    return False
        for ly2, n2, p2 in self.idx.near("H", hole, 0.4):
            if _gap(hole, p2) < HOLE_HOLE:
                return False
        for l2, n2, p2, is_link in own:
            if is_link:
                continue
            if _gap(hole, p2) < HOLE_CLR:
                return False
        # the pad to via link
        if not self._check_prim(ly, vnet, seg, PAD_CLR, own, EDGE_VIA):
            return False
        for ly2, n2, p2 in self.idx.near("H", seg, 0.4):
            if _gap(seg, p2) < HOLE_CLR:
                return False
        return True

    # ------------------------------------------------------------ commit

    def commit(self, part, pl, note=""):
        bd = self.bd
        back = pl["back"]
        ly = "B" if back else "F"
        lid = P.B_Cu if back else P.F_Cu
        bd.footprint(part, pl["x"], pl["y"], rot=pl["rot"], back=back)
        tpl = self.template(part, pl["rot"], back)
        fpl = next(f for f in bd.b.Footprints() if f.GetReference() == part.ref)
        for pd in fpl.Pads():
            t0 = next(t for t in tpl["pads"] if t[0] == pd.GetNumber())
            q = self._card(pd.GetPosition())
            assert abs(q[0] - pl["x"] - t0[1]) < 2e-3 and abs(q[1] - pl["y"] - t0[2]) < 2e-3, \
                (part.ref, pd.GetNumber(), q, pl["x"] + t0[1], pl["y"] + t0[2])
        for num, dx, dy, shape, hx, hy in tpl["pads"]:
            px, py = pl["x"] + dx, pl["y"] + dy
            prim = ("c", px, py, max(hx, hy)) if shape == "c" else ("r", px, py, hx, hy)
            self.idx.add(ly, part.pins.get(num), prim)
        if tpl["crt"]:
            c0 = tpl["crt"]
            self.crt[ly].append((pl["x"] + c0[0], pl["y"] + c0[1], pl["x"] + c0[2], pl["y"] + c0[3]))
        for a, c, net in pl["tracks"]:
            bd.track(a, c, lid, TRK_W, net)
            self.idx.add(ly, net, ("s", a, c, TRK_W / 2))
        for vx, vy, net in pl["vias"]:
            bd.via((vx, vy), net, VIA_D2, VIA_DRILL2)
            for l2 in ("F", "B"):
                self.idx.add(l2, net, ("c", vx, vy, VIA_D2 / 2))
            self.idx.add("H", net, ("c", vx, vy, VIA_DRILL2 / 2))
            self.vias_added.append((vx, vy, net))
        self.table.append((part.ref, part.value, pl["x"], pl["y"], ly, note))

    def add_track_item(self, layer, net, a, c, hw):
        self.idx.add(layer, net, ("s", a, c, hw))

    # ------------------------------------------------------------ search

    def search(self, part, back, cands, rots, vias=None, box=None, dists=(0.8, 0.7, 0.9, 0.6, 1.0),
               dirs="o"):
        for x, y in cands:
            for rot in rots:
                pl = self.spot_ok(part, round(x, 3), round(y, 3), rot, back, vias, box, dists, dirs)
                if pl:
                    return pl
        return None


# via of the local passives: 0.4 / 0.2 mm, the project default
VIA_D2, VIA_DRILL2 = 0.40, 0.20


def _disc_points(cx, cy, r0, r1, step=0.1):
    """Grid points of the annulus r0..r1 around (cx, cy), nearest first."""
    n = int(math.ceil(r1 / step))
    pts = []
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            d = math.hypot(i * step, j * step)
            if r0 <= d <= r1:
                pts.append((d, round(cx + i * step, 3), round(cy + j * step, 3)))
    pts.sort()
    return [(x, y) for _, x, y in pts]


def _rect_points(box, margin, step=0.1):
    x0, y0, x1, y1 = box[0] - margin, box[1] - margin, box[2] + margin, box[3] + margin
    nx, ny = int((x1 - x0) / step), int((y1 - y0) / step)
    return [(round(x0 + i * step, 3), round(y0 + j * step, 3))
            for j in range(ny + 1) for i in range(nx + 1)]


def _facing_rots(pl, part, back, toward):
    """Rotations 0/180 ordered so that pad 1 sits on the `toward` side (+1 = +x)."""
    out = []
    for rot in (0, 180):
        t = pl.template(part, rot, back)
        p1 = next(p for p in t["pads"] if p[0] == "1")
        out.append((0 if p1[1] * toward > 0 else 1, rot))
    return [r for _, r in sorted(out)]


STRIPS = {
    # side: (box of the pad extents, columns of part centres, toward the field)
    "L": ((1.80, 3.40, 8.10, 27.80), (7.2, 4.7), +1),
    "R": ((125.20, 3.40, 131.55, 25.60), (126.0, 128.5), -1),
}
SLOT_PITCH = 1.2


def _slots(side, back, target_y):
    """Grid slots of a strip for one face: two columns, rows every 1.2 mm
    (the back face rows are offset by half a pitch so the through vias of the
    two faces interleave), ordered by distance of the row to target_y."""
    box, cols, _ = STRIPS[side]
    y0 = box[1] + 0.35 + (SLOT_PITCH / 2 if back else 0.0)
    rows = []
    k = 0
    while y0 + k * SLOT_PITCH <= box[3]:
        rows.append(round(y0 + k * SLOT_PITCH, 3))
        k += 1
    out = [(abs(y - target_y) + 0.35 * ci, c, y) for ci, c in enumerate(cols) for y in rows]
    out.sort()
    return [(c, y) for _, c, y in out]


def _end_site_y(ref, ball):
    return FANOUT[(ref, ball)][1]


def place_passives(bd):
    """Place the 64 CA terminations, the 4 clock terminations, the VTT / VPP /
    reference capacitors, the ZQ resistors and the ALERT pull-up, one at a time
    through Placer.spot_ok. Runs after emit_fanout so the fan-out copper is
    known. Each CA termination first tries a dog-bone via on pad 1 (signal net)
    next to the VTT via on pad 2, so the fly-by chain can end on a via that the
    router reaches on any layer; only if that fails it falls back to the VTT via
    on pad 2 alone."""
    pl = Placer(bd)
    fails = []

    def put(part, res, note=""):
        if res is None:
            fails.append(part.ref)
            print("NO SPOT for", part.ref, part.value, note)
            return False
        pl.commit(part, res, note)
        return True

    # ---- VDD vias of the 48 decoupling caps C1..C48: pad 1 gets a via and a
    # 0.25 mm link, outside the VTT rectangles grown by 0.35 so the VTT band
    # keeps its copper
    n_vdd = 0
    for cp in D.PARTS:
        if not (cp.ref.startswith("C") and int(cp.ref[1:]) <= len(D.CAP_XY)):
            continue
        fpc = next(f for f in bd.b.Footprints() if f.GetReference() == cp.ref)
        pd = next(q for q in fpc.Pads() if q.GetNumber() == "1")
        px, py = pl._card(pd.GetPosition())
        pad = ("1", px, py)
        cands = sorted(((math.hypot(dx / 10, dy / 10), px + dx / 10, py + dy / 10)
                        for dx in range(-20, 21) for dy in range(-20, 21)
                        if math.hypot(dx / 10, dy / 10) >= 0.6), key=lambda c: c[0])
        done = None
        # second pass (end caps whose only room is inside the strip): the via
        # may knock one hole in the VTT copper
        for avoid in (True, False):
            for _d, vx, vy in cands:
                vx, vy = round(vx, 3), round(vy, 3)
                if vy > VIA_Y_MAX or (avoid and any(_in_rect(vx, vy, r, 0.35)
                                                    for r in VTT_REGIONS.values())):
                    continue
                if pl._via_ok(vx, vy, "VDD", "F", pad, []):
                    done = (vx, vy)
                    break
            if done:
                break
        if done and any(_in_rect(done[0], done[1], r, 0.35) for r in VTT_REGIONS.values()):
            print("VDD via of %s inside a VTT rectangle at %s" % (cp.ref, done))
        if done is None:
            fails.append(cp.ref)
            print("NO VDD VIA SPOT for", cp.ref)
            continue
        bd.track((px, py), done, P.F_Cu, TRK_W, "VDD")
        pl.idx.add("F", "VDD", ("s", (px, py), done, TRK_W / 2))
        bd.via(done, "VDD", VIA_D2, VIA_DRILL2)
        for l2 in ("F", "B"):
            pl.idx.add(l2, "VDD", ("c", done[0], done[1], VIA_D2 / 2))
        pl.idx.add("H", "VDD", ("c", done[0], done[1], VIA_DRILL2 / 2))
        n_vdd += 1
    print("decoupling cap VDD vias: %d" % n_vdd)

    # ---- d) ZQ resistors, within 5 mm of the DRAM ZQ ball (B9) on the face of the DRAM
    for ref, chip in D.ZQ_RESISTORS:
        part = D.BY_REF[ref]
        if chip == "U1":
            bx, by = D.rcd_ball_xy("A8")
            back = False
        else:
            bx, by = ball_xy(chip, "B9")
            back = chip in BACK
        res = None
        # a back face ZQ resistor beside the register (the x mirrored rank puts
        # the ZQ ball of the chip next to U1 there) goes on the far side of the
        # ball from U1: between the ball and the register fan-out its pad has
        # no escape
        rx, ry = D.rcd_center()
        near_u1 = back and math.hypot(bx - rx, by - ry) < 10.0
        for rmax in (5.0, 5.5, 6.0):
            cands = _disc_points(bx, by, 0.0, rmax)
            if near_u1:
                cands = [c for c in cands if abs(c[0] - rx) >= abs(bx - rx) + 0.4]
            res = pl.search(part, back, cands, (90, 270, 0, 180), vias={"2": "GND"}, dirs="any",
                            dists=(0.65, 0.8, 0.95, 0.6))
            if res:
                break
        put(part, res, f"ZQ {chip} d={math.hypot(res['x'] - bx, res['y'] - by):.1f}" if res else chip)

    # ---- a) 64 x 39R terminations in the end strips
    rank0 = {"CS0_n", "CKE0", "ODT0"}
    term_table = []
    for side in ("L", "R"):
        box, cols, toward = STRIPS[side]
        mine = [t for t in D.TERMINATIONS if t[2] == side]
        face = {}
        shared = []
        for t in mine:
            sig = t[1].split("_", 1)[1]
            if sig in rank0:
                face[t[0]] = False
            elif sig in {"CS1_n", "CKE1", "ODT1"}:
                face[t[0]] = True
            else:
                shared.append(t)
        shared.sort(key=lambda t: (_end_site_y(t[3], t[4]), t[1]))
        for i, t in enumerate(shared):
            face[t[0]] = bool(i % 2)
        for back in (False, True):
            group = [t for t in mine if face[t[0]] == back]
            group.sort(key=lambda t: (_end_site_y(t[3], t[4]), t[1]))
            for ref, net, sd, end_ref, end_ball in group:
                part = D.BY_REF[ref]
                ty = _end_site_y(end_ref, end_ball)
                rots = _facing_rots(pl, part, back, toward)
                # grid exhausted (the strip is shared with the SPD and the
                # back rank fan-out): fine search over the whole strip
                fine = [(box[0] + 0.8 + 0.1 * i, box[1] + 0.35 + 0.1 * j)
                        for i in range(int((box[2] - box[0] - 1.6) / 0.1) + 1)
                        for j in range(int((box[3] - box[1] - 0.7) / 0.1) + 1)]
                fine.sort(key=lambda p: abs(p[1] - ty) + 0.05 * abs(p[0] - cols[0]))
                # first pass: a dog-bone via on pad 1 as well, so the fly-by
                # chain can end on a via reachable on any layer
                global _TERM_VIA
                _TERM_VIA = (net, VTT_REGIONS["right_strip" if side == "R" else "left_strip"])
                res = pl.search(part, back, _slots(side, back, ty), rots[:1],
                                vias={"1": net, "2": "VTT"}, box=box, dirs="any")
                if res is None:
                    res = pl.search(part, back, _slots(side, back, ty), rots,
                                    vias={"1": net, "2": "VTT"}, box=box, dirs="any",
                                    dists=(0.8, 0.7, 0.9, 0.6, 1.0))
                if res is None:
                    res = pl.search(part, back, fine, rots,
                                    vias={"1": net, "2": "VTT"}, box=box, dirs="any")
                if res is None:
                    # no room for the pad 1 via: fall back to the VTT via only,
                    # with the part 1.5 mm off the inner strip edge, so the
                    # signal pad escape changes layer under VTT instead of
                    # crossing the VTT/VPP split on B.Cu (si_audit check 1)
                    inner = box[0] if side == "R" else box[2]

                    def deep(pts):
                        return [q for q in pts if abs(q[0] - inner) >= 1.5]
                    res = pl.search(part, back, deep(_slots(side, back, ty)), rots[:1],
                                    vias={"2": "VTT"}, box=box)
                    if res is None:
                        res = pl.search(part, back, deep(_slots(side, back, ty)), rots,
                                        vias={"2": "VTT"}, box=box,
                                        dists=(0.8, 0.7, 0.9, 0.6, 1.0))
                    if res is None:
                        res = pl.search(part, back, deep(fine), rots, vias={"2": "VTT"}, box=box)
                    if res is None:
                        res = pl.search(part, back, fine, rots, vias={"2": "VTT"}, box=box)
                _TERM_VIA = None
                if put(part, res, net):
                    term_table.append((ref, net, res["x"], res["y"], side, "B" if back else "F"))
                    for vx, vy, vnet in res["vias"]:
                        if vnet == net:
                            FANOUT[(ref, "1")] = (vx, vy)

    # ---- b) clock terminations: face of the clock rank, no local via
    for ref, k, side, end_ref in D.CLOCK_TERMINATIONS:
        part = D.BY_REF[ref]
        back = D.rank_of(end_ref) == 1
        box, cols, toward = STRIPS[side]
        ball = next(b for b, n in D.BY_REF[end_ref].pins.items() if n == f"Y{k}_P")
        ty = _end_site_y(end_ref, ball)
        cands = [(c, y) for _, c, y in sorted(
            (abs(y - ty) + 0.35 * ci, c, y) for ci, c in enumerate(cols)
            for y in [round(box[1] + 0.35 + 0.1 * j, 3) for j in range(int((box[3] - box[1]) / 0.1))])]
        res = pl.search(part, back, cands, _facing_rots(pl, part, back, toward), box=box)
        if res is None:
            # the x mirrored back rank moves its fan-out vias: retry on a
            # denser column set across the strip
            xs = [round(box[0] + 0.8 + 0.25 * j, 3) for j in range(int((box[2] - box[0] - 1.6) / 0.25) + 1)]
            cands = [(c, y) for _, c, y in sorted(
                (abs(y - ty) + 0.05 * abs(c - cols[0]), c, y) for c in xs
                for y in [round(box[1] + 0.35 + 0.1 * j, 3) for j in range(int((box[3] - box[1]) / 0.1))])]
            res = pl.search(part, back, cands, _facing_rots(pl, part, back, toward), box=box)
        put(part, res, f"Y{k}")

    # ---- c) VTT capacitors, 4 x 100n + 1 x 1u per end, F.Cu, VTT via at pad 1, GND via at pad 2
    for end in ("L", "R"):
        box, cols, toward = STRIPS[end]
        caps = [c for c in D.VTT_CAPS if c[2] == end]
        for i, (ref, val, _e) in enumerate(caps):
            part = D.BY_REF[ref]
            ty = box[1] + 3.0 + (box[3] - box[1] - 6.0) * (i + 0.5) / len(caps)
            # pad 1 (VTT) outboard, pad 2 (GND) towards the field
            rots = _facing_rots(pl, part, False, -toward)
            cands = _rect_points(box, 0.0, 0.1)
            cands.sort(key=lambda p: abs(p[1] - ty) + 0.2 * abs(p[0] - cols[0]))
            res = pl.search(part, False, cands, rots + [90, 270],
                            vias={"1": "VTT", "2": "GND"}, box=box, dirs="any",
                            dists=(0.7, 0.8, 0.65, 0.9, 1.0))
            put(part, res, "VTT cap")

    # ---- e) ALERT pull-up above U1, pad 2 VDD via
    part = D.BY_REF[D.ALERT_PULLUP]
    band = (60.0, 3.2, 80.0, 8.5)
    cands = _rect_points(band, 0.0, 0.1)
    cands.sort(key=lambda p: abs(p[0] - 66.675) + abs(p[1] - 6.0))
    res = pl.search(part, False, cands, (0, 180, 90, 270), vias={"2": "VDD"}, box=(59.5, 2.8, 80.5, 9.0),
                    dirs="any", dists=(0.65, 0.8, 0.95))
    put(part, res, "ALERT pull-up")

    # ---- f) QVREFCA / VREFCA capacitors near U1 R7 / R10, else above U1
    near = {}
    for ref, val in D.QVREFCA_CAPS:
        near[ref] = D.rcd_ball_xy("R7")
    for ref, val in D.VREFCA_CAPS:
        near[ref] = D.rcd_ball_xy("R10")
    for ref, (bx, by) in near.items():
        part = D.BY_REF[ref]
        res = None
        for rmax in (6.0, 6.5, 7.0):
            cands = [(x, y) for x, y in _disc_points(bx, by, 0.0, rmax)
                     if not any(_in_rect(x, y, r, 1.0) for r in VTT_REGIONS.values())]
            res = pl.search(part, False, cands, (90, 270, 0, 180), vias={"2": "GND"}, dirs="any",
                            dists=(0.65, 0.8, 0.95))
            if res:
                break
        if res is None:
            cands = _rect_points(band, 0.0, 0.1)
            cands.sort(key=lambda p: abs(p[0] - bx) + abs(p[1] - 6.0))
            res = pl.search(part, False, cands, (90, 270, 0, 180), vias={"2": "GND"},
                            box=(59.5, 2.8, 80.5, 9.0), dirs="any", dists=(0.65, 0.8, 0.95))
        put(part, res, "ref cap")

    # ---- g) VPP capacitors above U1, VPP via at pad 1 (VPP area), GND via at pad 2
    for ref, val in D.VPP_CAPS:
        part = D.BY_REF[ref]
        cands = _rect_points(band, 0.0, 0.1)
        cands.sort(key=lambda p: abs(p[0] - 66.675) + abs(p[1] - 6.0))
        res = pl.search(part, False, cands, (0, 180, 90, 270), vias={"1": "VPP", "2": "GND"},
                        box=(59.5, 2.8, 80.5, 9.0), dirs="any", dists=(0.7, 0.8, 0.65, 0.9, 1.0))
        put(part, res, "VPP cap")

    # ---- h) VDDSPD decoupling (si audit F2: the rail had zero caps): 100 n
    # at U15 pin 8 (SPD EEPROM), 100 n at register ball N12, 1 u bulk beside
    # the N12 one. Pad 2 gets the GND via, pad 1 stays on the surface and the
    # router stitches it into the VDDSPD tree (J1 contact / U1.N12 / U15.8).
    # No VTT-rectangle exclusion here (unlike block f): both anchors sit
    # inside U1 / U15 courtyards and beside dense fan-out, and filtering the
    # VTT rects leaves zero candidates. A GND via over the In10 VTT pour is
    # DRC-safe -- the zone fill backs off foreign-net vias -- and the committed
    # board already carries 93 of them inside the VTT rectangles. The U15
    # anchor is read from the placed footprint so it survives placement
    # changes; the N12 ball position comes from design.py.
    u15_8 = None
    for fp in bd.b.GetFootprints():
        if fp.GetReference() == "U15":
            for pad in fp.Pads():
                if pad.GetPadName() == "8":
                    q = pad.GetPosition()
                    u15_8 = (round(q.x / 1e6 - OX, 3), round(q.y / 1e6 - OY, 3))
    n12 = D.rcd_ball_xy("N12")
    for i, (ref, val) in enumerate(D.VDDSPD_CAPS):
        part = D.BY_REF[ref]
        ax, ay = u15_8 if i == 0 else n12
        res = None
        for rmax in (1.5, 2.5, 4.0, 6.0, 8.0):
            cands = _disc_points(ax, ay, 0.0, rmax)
            res = pl.search(part, False, cands, (90, 270, 0, 180), vias={"2": "GND"},
                            dirs="any", dists=(0.65, 0.8, 0.95))
            if res:
                break
        put(part, res, "VDDSPD cap")

    print("CA far-end terminations placed: %d / 64" % len(term_table))
    print("%-5s %-9s %8s %7s %s %s" % ("ref", "net", "x", "y", "side", "face"))
    for ref, net, x, y, side, face in sorted(term_table, key=lambda r: (r[4], r[5], r[3])):
        print("%-5s %-9s %8.3f %7.3f %s    %s" % (ref, net, x, y, side, face))
    print("passives placed: %d, local vias: %d, failures: %s" % (len(pl.table), len(pl.vias_added), fails))
    if fails:
        raise SystemExit("placement failed for " + ", ".join(fails))
    return pl


def fix_vtt_regions(bd, label):
    """Assert that no VPP via lies inside a VTT rectangle grown by 0.3 mm and
    that no VTT via lies outside them. A VPP via inside moves the nearest
    rectangle edge by the minimum needed (printed)."""
    vias = []
    for t in bd.b.Tracks():
        if t.Type() == P.PCB_VIA_T:
            p = t.GetStart()
            vias.append((p.x / 1e6 - OX, p.y / 1e6 - OY, t.GetNetname()))
    changed = True
    while changed:
        changed = False
        for vx, vy, net in vias:
            if net != "VPP":
                continue
            for name, r in list(VTT_REGIONS.items()):
                if not _in_rect(vx, vy, r, 0.3):
                    continue
                opts = []
                for edge, new in (("x0", vx + 0.31), ("x1", vx - 0.31), ("y0", vy + 0.31), ("y1", vy - 0.31)):
                    nr = {"x0": (new, r[1], r[2], r[3]), "x1": (r[0], r[1], new, r[3]),
                          "y0": (r[0], new, r[2], r[3]), "y1": (r[0], r[1], r[2], new)}[edge]
                    if nr[2] - nr[0] >= 1.0 and nr[3] - nr[1] >= 1.0:
                        amt = abs((r[{"x0": 0, "x1": 2, "y0": 1, "y1": 3}[edge]]) - new)
                        opts.append((amt, edge, nr))
                amt, edge, nr = min(opts)
                print("VTT region %s: edge %s moved %.3f mm, %s -> %s (VPP via at %.3f, %.3f)"
                      % (name, edge, amt, tuple(round(v, 3) for v in r),
                         tuple(round(v, 3) for v in nr), vx, vy))
                VTT_REGIONS[name] = nr
                changed = True
                break
            if changed:
                break
    nv = sum(1 for v in vias if v[2] == "VPP")
    bad_vpp = [v for v in vias if v[2] == "VPP"
               and any(_in_rect(v[0], v[1], r, 0.3) for r in VTT_REGIONS.values())]
    vtt = [v for v in vias if v[2] == "VTT"]
    bad_vtt = [v for v in vtt if not any(_in_rect(v[0], v[1], r) for r in VTT_REGIONS.values())]
    print("VTT/VPP region check (%s): %d VPP vias, %d inside a grown VTT rectangle; "
          "%d VTT vias, %d outside the rectangles" % (label, nv, len(bad_vpp), len(vtt), len(bad_vtt)))
    for v in bad_vpp + bad_vtt:
        print("  VIOLATION", v)
    assert not bad_vpp and not bad_vtt, "VTT/VPP region assertion failed"


def vtt_resistance(bd):
    """DC resistance of the VTT copper on In10 from the J1 pin 77 landing to
    the farthest termination via of each side, in squares along the
    rectangles (via perforation ignored)."""
    rs = 1.72e-8 / 0.0152e-3          # ohm per square, 15.2 um copper
    R = VTT_REGIONS
    lx, ly = VTT_LANDING
    vias = []
    for t in bd.b.Tracks():
        if t.Type() == P.PCB_VIA_T and t.GetNetname() == "VTT":
            p = t.GetStart()
            vias.append((p.x / 1e6 - OX, p.y / 1e6 - OY))
    il, ls, tl = R["island"], R["left_strip"], R["top_left"]
    cor0 = R["corridor"]
    cx0 = (cor0[0] + cor0[2]) / 2
    tl_y = (tl[1] + tl[3]) / 2
    sq_up = (math.hypot(cx0 - lx, il[1] - ly) / ((il[2] - il[0]) * 0.67)
             + (il[1] - tl_y) / (cor0[2] - cor0[0]))
    left = {}
    for vx, vy in vias:
        if _in_rect(vx, vy, ls):
            left[(vx, vy)] = (sq_up + (cx0 - vx) / (tl[3] - tl[1])
                              + (vy - tl_y) / (ls[2] - ls[0]))
    cor, tr, rsr = R["corridor"], R["top_right"], R["right_strip"]
    cx = (cor[0] + cor[2]) / 2
    tr_y = (tr[1] + tr[3]) / 2
    sq_isl = math.hypot(cx - lx, il[1] - ly) / (il[3] - il[1] + 0.0 or 1.0)
    right = {}
    for vx, vy in vias:
        if _in_rect(vx, vy, rsr):
            sq = (math.hypot(cx - lx, il[1] - ly) / ((il[2] - il[0]) * 0.67)
                  + (il[1] - tr_y) / (cor[2] - cor[0])
                  + (vx - cx) / (tr[3] - tr[1])
                  + (vy - tr_y) / (rsr[2] - rsr[0]))
            right[(vx, vy)] = sq
    out = {}
    for name, d in (("left", left), ("right", right)):
        if d:
            far = max(d, key=d.get)
            out[name] = (d[far] * rs * 1e3, far, d[far])
    print("VTT R left/right = %s / %s mOhm (target <= 50 each; squares %s)" % (
        ("%.1f" % out["left"][0]) if "left" in out else "n/a",
        ("%.1f" % out["right"][0]) if "right" in out else "n/a",
        {k: round(v[2], 1) for k, v in out.items()}))
    return out


def vpp_bridges(bd):
    """Two B.Cu VPP bridges across the VTT corridor, 0.5 mm wide, a via at each end."""
    for y, x0, x1 in VPP_BRIDGES:
        bd.track((x0, y), (x1, y), P.B_Cu, 0.5, "VPP")
        bd.via((x0, y), "VPP", VIA_D2, VIA_DRILL2)
        bd.via((x1, y), "VPP", VIA_D2, VIA_DRILL2)
    print("VPP bridges: %d tracks, %d vias" % (len(VPP_BRIDGES), 2 * len(VPP_BRIDGES)))




def place(bd):
    """Place every part footprint: the single register in the central bay on
    the front, the two DRAM ranks in their byte-lane columns (front rank on
    F.Cu, back rank flipped onto B.Cu), and the SPD EEPROM at the right end."""
    bd.footprint(D.BY_REF["U1"], *D.rcd_center(), rot=0)
    for ref in [f"U{i}" for i in range(16, 52)]:
        bd.footprint(D.BY_REF[ref], *D.chip_center(ref), rot=0,
                     back=(ref in BACK), flip_lr=(ref in BACK))
        # the back DRAMs are flipped left to right (JEDEC address mirroring):
        # every pad must sit at the mirrored ball position of design.py
        for pad in next(f for f in bd.b.Footprints() if f.GetReference() == ref).Pads():
            bx, by = ball_xy(ref, pad.GetNumber())
            q = pad.GetPosition()
            assert abs(q.x / 1e6 - OX - bx) < 0.005 and abs(q.y / 1e6 - OY - by) < 0.005, \
                (ref, pad.GetNumber(), q.x / 1e6 - OX, q.y / 1e6 - OY, bx, by)
    # rotated 90 deg: the 5.7 mm pad span then runs vertically, so the pads
    # stay clear of the right-edge latch notch and the courtyard clears the
    # lane 7 column (see design.py SPD_XY)
    bd.footprint(D.BY_REF["U15"], *D.SPD_XY, rot=90)
    # edge connector in the contact band: front pads on F.Cu, back pads on
    # B.Cu at the same x (pin 145 behind pin 1), pad tops at CONTACT_TOP_Y
    bd.footprint(D.BY_REF["J1"], 0, H)
    # decoupling row along the lower spine (design.py CAP_XY): the band below
    # the DRAM fan-out carries no signal copper, so the pads block no corridor
    for p in D.PARTS:
        if p.ref.startswith("C") and int(p.ref[1:]) <= len(D.CAP_XY):
            bd.footprint(p, *D.CAP_XY[int(p.ref[1:]) - 1], rot=0)


def power_stitching(bd):
    """GND stitching along the lower power spine: GND through vias tie the
    outer pours to the In1/In7 planes. They sit in the empty band below the
    fan-out (y = 0.9 mm, 9 mm apart, clear of the 0.25 mm edge and 0.25 mm
    hole-to-hole rules) so neither the stitching nor the decoupling row blocks
    a routing corridor. VDD lives on In4 only, so no buried VDD vias."""
    n = 0
    for k in range(15):
        bd.via((3.0 + 9.0 * k, 0.9), "GND")
        n += 1
    print("power stitching: %d GND vias along the lower spine" % n)

def edge_fence(bd, pitch=3.0, finger_clear=1.0):
    """GND via fence just inside the card outline, outside the finger band:
    one 0.4/0.2 GND through via every `pitch` mm of outline (check 8c allows
    5 mm), at least 0.9 mm inside the edge and clear of existing copper and
    holes. A candidate is searched on a small ring around the ideal spot."""
    edges = []
    for d in bd.b.GetDrawings():
        if d.GetLayer() != P.Edge_Cuts:
            continue
        a, c = d.GetStart(), d.GetEnd()
        if d.GetShape() == P.SHAPE_T_ARC:
            # Tessellate the arc into chords of at most 0.25 mm. Treating an arc
            # as its straight chord underestimates proximity near the bulge: the
            # key notch arc (centre (KEY_CENTER_X, ktop + r), r = 0.75) let a
            # fence via sit 0.094 mm from the milled edge -- a real DFM defect
            # the fab exposes. seg_d/edge_d/inside all read `edges`, so the
            # densification fixes the candidate search, the free() guard and the
            # inside test at once. The sweep direction is the one whose midpoint
            # agrees with the arc's own midpoint.
            ctr = d.GetCenter()
            r = d.GetRadius() / 1e6
            cx, cy = ctr.x / 1e6 - OX, ctr.y / 1e6 - OY
            ax, ay = a.x / 1e6 - OX, a.y / 1e6 - OY
            bx, by = c.x / 1e6 - OX, c.y / 1e6 - OY
            th0 = math.atan2(ay - cy, ax - cx)
            th1 = math.atan2(by - cy, bx - cx)
            try:
                mid = d.GetArcMid()
                mx, my = mid.x / 1e6 - OX, mid.y / 1e6 - OY
            except Exception:
                mx = my = None
            best = None
            for sgn in (1.0, -1.0):
                dth = (th1 - th0) * sgn
                while dth < 0:
                    dth += 2 * math.pi
                if mx is None:
                    err = 0.0
                else:
                    thm = th0 + sgn * dth / 2
                    err = math.hypot(cx + r * math.cos(thm) - mx,
                                     cy + r * math.sin(thm) - my)
                if best is None or err < best[0]:
                    best = (err, sgn, dth)
            sgn, dth = best[1], best[2]
            n = max(2, int(math.ceil(r * dth / 0.25)))
            pts = [(cx + r * math.cos(th0 + sgn * dth * k / n),
                    cy + r * math.sin(th0 + sgn * dth * k / n))
                   for k in range(n + 1)]
            for p, q in zip(pts, pts[1:]):
                edges.append((p[0], p[1], q[0], q[1]))
        else:
            edges.append((a.x / 1e6 - OX, a.y / 1e6 - OY,
                          c.x / 1e6 - OX, c.y / 1e6 - OY))
    pts_f = [(pad.GetPosition().x / 1e6 - OX, pad.GetPosition().y / 1e6 - OY)
             for fp in bd.b.GetFootprints() if fp.GetReference() == "J1" for pad in fp.Pads()]
    fy = min(y for _, y in pts_f) - finger_clear
    fxs = [x for x, _ in pts_f]
    fx0, fx1 = min(fxs) - 1.5, max(fxs) + 1.5

    def seg_d(px, py, e):
        x0, y0, x1, y1 = e
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
        return math.hypot(px - x0 - t * dx, py - y0 - t * dy)

    def edge_d(px, py):
        return min(seg_d(px, py, e) for e in edges)

    def inside(px, py):
        n = 0
        for x0, y0, x1, y1 in edges:
            if (y0 > py) != (y1 > py) and px < x0 + (py - y0) / (y1 - y0) * (x1 - x0):
                n += 1
        return n % 2 == 1
    pads, trks, vias, gnd_v = [], [], [], []
    for fp in bd.b.GetFootprints():
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            pads.append((bb.GetLeft() / 1e6 - OX, bb.GetTop() / 1e6 - OY,
                         bb.GetRight() / 1e6 - OX, bb.GetBottom() / 1e6 - OY))
    for t in bd.b.GetTracks():
        a, c = t.GetStart(), t.GetEnd()
        if t.GetClass() == "PCB_VIA":
            vias.append((a.x / 1e6 - OX, a.y / 1e6 - OY, t.GetWidth(P.F_Cu) / 2e6))
            if t.GetNetname() == "GND":
                gnd_v.append((a.x / 1e6 - OX, a.y / 1e6 - OY))
        else:
            trks.append((a.x / 1e6 - OX, a.y / 1e6 - OY, c.x / 1e6 - OX, c.y / 1e6 - OY, t.GetWidth() / 2e6))

    via_ymax = D.CONTACT_TOP_Y - 0.25 - 0.45      # clear of the contact band rule area

    def free(px, py):
        if edge_d(px, py) < 0.9 or not inside(px, py) or py > via_ymax:
            return False
        r = 0.2
        for x0, y0, x1, y1 in pads:
            dx = max(x0 - px, 0, px - x1)
            dy = max(y0 - py, 0, py - y1)
            if math.hypot(dx, dy) < r + 0.25:
                return False
        for x0, y0, x1, y1, hw in trks:
            if seg_d(px, py, (x0, y0, x1, y1)) < r + hw + 0.25:
                return False
        for vx, vy, vr in vias:
            if math.hypot(px - vx, py - vy) < r + vr + 0.25:
                return False
        return True
    loop = []
    for x0, y0, x1, y1 in edges:
        L = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(L / 0.25))
        for k in range(n):
            loop.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    placed = []
    ring = [(r * math.cos(a * math.pi / 12), r * math.sin(a * math.pi / 12))
            for r in (0.9, 1.2, 1.6, 2.0, 2.5) for a in range(24)]
    existing = list(gnd_v)
    n = 0
    for fac, lim in ((0.9, pitch), (0.5, 4.2)):
        for (px, py) in loop:
            if py >= fy and fx0 <= px <= fx1:
                continue
            if any(math.hypot(px - qx, py - qy) < lim * fac for qx, qy in placed + existing):
                continue
            best = None
            for dx, dy in ring:
                cx, cy = px + dx, py + dy
                if free(cx, cy):
                    d = math.hypot(dx, dy)
                    if best is None or d < best[0]:
                        best = (d, cx, cy)
            if best:
                bd.via((best[1], best[2]), "GND", VIA_D2, VIA_DRILL2)
                vias.append((best[1], best[2], VIA_D2 / 2))
                placed.append((best[1], best[2]))
                n += 1
    print("edge fence: %d GND vias (pitch %.1f mm)" % (n, pitch))


def zones(bd):
    """Power planes on the inner layers and ground pours on the outer copper,
    with a pour/via keep-out over the contact band. In1/In7 are GND, In4 is VDD
    and In10 is VPP over the whole card (priority 0) with the VTT rectangles of
    VTT_REGIONS cut out of it (priority 1)."""
    bd.zone(P.In1_Cu, "GND", 0, 0, W, H, 0, "GND plane")
    bd.zone(P.In5_Cu, "VDD", 0, 0, W, H, 0, "VDD plane")
    bd.zone(P.In3_Cu, "GND", 0, 0, W, H, 0, "GND plane 3")
    bd.zone(P.In8_Cu, "GND", 0, 0, W, H, 2, "GND plane 8")
    bd.zone(P.In10_Cu, "GND", 0, 0, W, H, 0, "GND plane 10")
    bd.zone(P.In12_Cu, "VPP", 0, 0, W, H, 0, "VPP plane")
    # the touching rectangles are one VTT zone (separate zones of one net that
    # touch or overlap raise zones_intersect): the outlines are unioned
    zv = bd.zone(P.In12_Cu, "VTT", *VTT_REGIONS["left_strip"], 1, "VTT rail")
    ol = zv.Outline()
    for name, (x0, y0, x1, y1) in VTT_REGIONS.items():
        if name == "left_strip":
            continue
        ol.NewOutline()
        idx = ol.OutlineCount() - 1
        for (x, y) in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            ol.Append(mm(OX + x), mm(OY + y), idx)
    ol.Simplify()
    bd.zone(P.F_Cu, "GND", 0, 0, W, H, 0, "GND top")
    bd.zone(P.B_Cu, "GND", 0, 0, W, H, 0, "GND bottom")
    # the contact band rule area spans the J1 pads (plus 0.5 mm), not the
    # full width: the two bottom corners beside the fingers stay open for the
    # edge GND fence (si_audit check 8c, 5 mm largest gap)
    jx = [x for fp in bd.b.GetFootprints() if fp.GetReference() == "J1" for pad in fp.Pads()
          for x in (pad.GetBoundingBox().GetLeft() / 1e6 - OX,
                    pad.GetBoundingBox().GetRight() / 1e6 - OX)]
    kx0, kx1 = (min(jx) - 0.5, max(jx) + 0.5) if jx else (0, W)
    bd.keepout_pour([P.F_Cu, P.B_Cu], kx0, D.CONTACT_TOP_Y - 0.25, kx1, H + 1,
                    "contacts: no pour, no vias")


# 12 copper layers, 1.40 mm board: eight signal layers (F, In2, In3, In5, In6,
# In8, In9, B) carry the routing; In1/In3/In8/In10 GND, In5 VDD and In12 VPP/VTT are the planes,
# so every signal layer has a plane reference on one side. KiCad 10.0.8 cannot
# reload an odd copper layer count, hence 12 and not the 11 of the plan.
# Dielectric sum 1.178 mm + copper 0.222 mm = 1.400 mm.
LAYER_NAMES = (('In1.Cu" signal', 'In1.Cu" power "GND"'),
               ('In2.Cu" signal', 'In2.Cu" signal "SIG2"'),
               ('In3.Cu" signal', 'In3.Cu" power "GND3"'),
               ('In4.Cu" signal', 'In4.Cu" signal "SIG4"'),
               ('In5.Cu" signal', 'In5.Cu" power "VDD"'),
               ('In6.Cu" signal', 'In6.Cu" signal "SIG6"'),
               ('In7.Cu" signal', 'In7.Cu" signal "SIG7"'),
               ('In8.Cu" signal', 'In8.Cu" power "GND8"'),
               ('In9.Cu" signal', 'In9.Cu" signal "SIG9"'),
               ('In10.Cu" signal', 'In10.Cu" power "GND10"'),
               ('In11.Cu" signal', 'In11.Cu" signal "SIG11"'),
               ('In12.Cu" signal', 'In12.Cu" power "VPP"'))
STACKUP = """    (stackup
      (layer "F.SilkS" (type "Top Silk Screen"))
      (layer "F.Paste" (type "Top Solder Paste"))
      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "prepreg") (thickness 0.075) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In1.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 2" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In2.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 3" (type "prepreg") (thickness 0.075) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In3.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 4" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In4.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 5" (type "prepreg") (thickness 0.075) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In5.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 6" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In6.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 7" (type "prepreg") (thickness 0.075) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In7.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 8" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In8.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 9" (type "prepreg") (thickness 0.075) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In9.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 10" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In10.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 11" (type "prepreg") (thickness 0.075) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In11.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 12" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In12.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 13" (type "prepreg") (thickness 0.075) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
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
    """Replace the empty stackup section with the 14-layer RDIMM stackup and
    name the inner layers after what they carry."""
    s = open(path).read()
    s = re.sub(r"\n\s*\(stackup.*?\n\s*\)\n(?=\s*\(pad_to_mask_clearance|\s*\(allow_soldermask|\s*\(tenting|\s*\(pcbplotparams|\s*\(aux_axis)",
               "\n", s, flags=re.S)
    s = s.replace("(setup\n", "(setup\n" + STACKUP, 1)
    for old, new in LAYER_NAMES:
        s = s.replace(old, new, 1)
    open(path, "w").write(s)


def dump_fanout():
    """Write the fan-out via sites to hardware/fanout.json so route.py can
    start every track from them without rebuilding the board."""
    import json
    data = {f"{ref}|{ball}": [x, y] for (ref, ball), (x, y) in FANOUT.items()}
    path = os.path.join(HW, "fanout.json")
    with open(path, "w") as f:
        json.dump(data, f)
    print("fan-out sites written to", path)


def strip_component_silk(bd):
    """No component silkscreen: every footprint field (reference, value, ...)
    is hidden and the footprint graphics and texts on F.SilkS/B.SilkS (outlines,
    pin 1 marks, contact numbers) are removed. The board title is not a
    footprint item and stays."""
    silk = (P.F_SilkS, P.B_SilkS)
    n_items = 0
    for fp in bd.b.Footprints():
        for f in fp.GetFields():
            f.SetVisible(False)
        for item in list(fp.GraphicalItems()):
            if item.GetLayer() in silk:
                fp.Remove(item)
                n_items += 1
    print("component silkscreen removed: %d footprint silk items, all fields hidden"
          % n_items)


def main():
    """Build the board end to end: project files, netlist check, outline,
    placement, fan-out, planes, silkscreen, save, and stackup patch."""
    project.write_pro()
    project.write_dru()
    load_schematic_netlist()
    bd = Builder()
    bd.outline()
    place(bd)
    dram_fanout(bd)          # plan sites only, emission deferred
    rcd_fanout(bd)
    corridor_fix(bd)         # re-place sites blocking the CA crossing lanes
    emit_fanout(bd)
    power_stitching(bd)
    fix_vtt_regions(bd, "after fan-out")
    zones(bd)
    vpp_bridges(bd)
    place_passives(bd)
    dump_fanout()          # after place_passives: also the termination pad 1 vias
    fix_vtt_regions(bd, "final")
    edge_fence(bd)
    vtt_resistance(bd)
    print("fan-out vias: %d sites" % len(set(FANOUT.values())))
    strip_component_silk(bd)
    t = P.PCB_TEXT(bd.b)
    t.SetText(f"{D.TITLE}  rev {D.REVISION}  CERN-OHL-S-2.0")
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
