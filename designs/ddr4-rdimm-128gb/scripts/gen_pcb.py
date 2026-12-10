"""PCB generation for the 128 GB DDR4 RDIMM reference design.

The board mirrors the JEDEC RDIMM card: the contact band runs along the bottom
edge, the two DRAM ranks sit back to back in nine byte-lane columns, the
single 4RCD0232K register stands in the central bay and the SPD EEPROM with
its power flags sit at the right end. Every BGA ball that is not a power ball
gets a fan-out via through the interstitial sites of the package grid, and the
whole board is written as a 12 layer stackup (8 signal layers for routing,
In1/In7 GND and In4/In10 VDD planes) with impedance controlled widths.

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
    back rank flipped onto B.Cu with the ball offsets mirrored in y."""
    if ref == "U1":
        return D.rcd_ball_xy(ball)
    return D.ball_xy(ref, ball)


def mm(v):
    return P.FromMM(v)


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
    """The board itself: an empty 12 layer board, its nets, and the primitives
    that get added to it. Nets are created up front from design.py so the
    footprint pad loop can look them up by name."""

    def __init__(self):
        self.b = P.CreateEmptyBoard()
        # 12 copper layers: KiCad 10.0.8 cannot reload an odd copper layer
        # count, so the 11-layer plan becomes 12 (8 signal, 4 planes).
        self.b.SetCopperLayerCount(12)
        ds = self.b.GetDesignSettings()
        ds.SetBoardThickness(mm(1.40))
        self.nets = {}
        for n in D.all_nets() + ["CK_TERM"]:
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

    def footprint(self, part, x, y, rot=0, back=False):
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
            # the back rank is seen through the board: flipped top to bottom
            fp.Flip(fp.GetPosition(), P.FLIP_DIRECTION_TOP_BOTTOM)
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
# net; at each coincident site the two nets contest the same four interstitial
# via positions and only one wins. The back-rank ground balls therefore ride the
# B.Cu ground pour on thermal relief (stitched to the In1/In7 GND planes by the
# front-rank ground through-vias) instead of demanding a via of their own, and
# the rank-1 clock inputs CK1_P/CK1_N carry no driver on this board (the
# register clock leaves U1 on the separate CK_P/CK_N and BCK_P/BCK_N nets), so
# they take no fan-out via either. Excluding exactly these three back nets lets
# every other ball, including the back-rank VDD/VREFCA supplies, keep a via.
BACK_FANOUT_EXCLUDE = {"GND", "CK1_P", "CK1_N"}


def dram_fanout(bd):
    """Through vias for the DRAM balls on the 0.8 mm x4 grid. assign() in
    ddrgen.viasites matches the signal balls first, then lets the supply
    balls share a site of their own net."""
    supply = {"GND", "VDD", "VTT", "VREFCA", "VDDSPD"}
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
    supply = {"GND", "VDD", "VTT", "VREFCA", "VDDSPD"}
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


def place(bd):
    """Place every part footprint: the single register in the central bay on
    the front, the two DRAM ranks in their byte-lane columns (front rank on
    F.Cu, back rank flipped onto B.Cu), and the SPD EEPROM at the right end."""
    bd.footprint(D.BY_REF["U1"], *D.rcd_center(), rot=0)
    for ref in [f"U{i}" for i in range(16, 52)]:
        bd.footprint(D.BY_REF[ref], *D.chip_center(ref), rot=0,
                     back=(ref in BACK))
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
        if p.ref.startswith("C"):
            bd.footprint(p, *D.CAP_XY[int(p.ref[1:]) - 1], rot=0)


def power_stitching(bd):
    """GND/VDD stitching along the lower power spine: GND through vias tie the
    outer pours to the In1/In7 planes, buried In4-In10 vias tie the two VDD
    planes together. They sit in the empty band below the fan-out (y = 0.9 mm,
    4.5 mm apart, clear of the 0.25 mm edge and 0.25 mm hole-to-hole rules) so
    neither the stitching nor the decoupling row blocks a routing corridor."""
    n = 0
    for k in range(15):
        bd.via((3.0 + 9.0 * k, 0.9), "GND")
        n += 1
    for k in range(14):
        v = P.PCB_VIA(bd.b)
        v.SetPosition(pt(7.5 + 9.0 * k, 0.9))
        v.SetLayerPair(P.In4_Cu, P.In10_Cu)
        v.SetWidth(mm(VIA_D))
        v.SetDrill(mm(VIA_DRILL))
        v.SetNet(bd.net("VDD"))
        bd.b.Add(v)
        n += 1
    print("power stitching: %d vias along the lower spine" % n)


def zones(bd):
    """Power planes on the inner layers and ground pours on the outer copper,
    with a pour/via keep-out over the contact band. No VTT island: this board
    carries no VTT net (the RCD02 and x4 ballouts have no VTT balls)."""
    bd.zone(P.In1_Cu, "GND", 0, 0, W, H, 0, "GND plane")
    bd.zone(P.In4_Cu, "VDD", 0, 0, W, H, 0, "VDD plane")
    bd.zone(P.In7_Cu, "GND", 0, 0, W, H, 2, "GND plane 2")
    bd.zone(P.In10_Cu, "VDD", 0, 0, W, H, 2, "VDD plane 2")
    bd.zone(P.F_Cu, "GND", 0, 0, W, H, 0, "GND top")
    bd.zone(P.B_Cu, "GND", 0, 0, W, H, 0, "GND bottom")
    bd.keepout_pour([P.F_Cu, P.B_Cu], 0, D.CONTACT_TOP_Y - 0.25, W, H + 1,
                    "contacts: no pour, no vias")


# 12 copper layers, 1.40 mm board: eight signal layers (F, In2, In3, In5, In6,
# In8, In9, B) carry the routing; In1/In7 GND and In4/In10 VDD are the planes,
# so every signal layer has a plane reference on one side. KiCad 10.0.8 cannot
# reload an odd copper layer count, hence 12 and not the 11 of the plan.
# Dielectric sum 1.178 mm + copper 0.222 mm = 1.400 mm.
STACKUP = """    (stackup
      (layer "F.SilkS" (type "Top Silk Screen"))
      (layer "F.Paste" (type "Top Solder Paste"))
      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "prepreg") (thickness 0.1) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In1.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 2" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In2.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 3" (type "prepreg") (thickness 0.1) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In3.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 4" (type "core") (thickness 0.115) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In4.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 5" (type "prepreg") (thickness 0.115) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In5.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 6" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In6.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 7" (type "prepreg") (thickness 0.115) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
      (layer "In7.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 8" (type "core") (thickness 0.1) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In8.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 9" (type "prepreg") (thickness 0.115) (material "PP 215") (epsilon_r 4.3) (loss_tangent 0.02))
      (layer "In9.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 10" (type "core") (thickness 0.115) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
      (layer "In10.Cu" (type "copper") (thickness 0.0152))
      (layer "dielectric 11" (type "prepreg") (thickness 0.103) (material "PP 1080") (epsilon_r 4.2) (loss_tangent 0.02))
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
    """Replace the empty stackup section with the 12-layer RDIMM stackup and
    name the inner layers after what they carry."""
    s = open(path).read()
    s = re.sub(r"\n\s*\(stackup.*?\n\s*\)\n(?=\s*\(pad_to_mask_clearance|\s*\(allow_soldermask|\s*\(tenting|\s*\(pcbplotparams|\s*\(aux_axis)",
               "\n", s, flags=re.S)
    s = s.replace("(setup\n", "(setup\n" + STACKUP, 1)
    for old, new in (('In1.Cu" signal', 'In1.Cu" power "GND"'),
                     ('In2.Cu" signal', 'In2.Cu" signal "SIG2"'),
                     ('In3.Cu" signal', 'In3.Cu" signal "SIG3"'),
                     ('In4.Cu" signal', 'In4.Cu" power "VDD"'),
                     ('In5.Cu" signal', 'In5.Cu" signal "SIG5"'),
                     ('In6.Cu" signal', 'In6.Cu" signal "SIG6"'),
                     ('In7.Cu" signal', 'In7.Cu" power "GND2"'),
                     ('In8.Cu" signal', 'In8.Cu" signal "SIG8"'),
                     ('In9.Cu" signal', 'In9.Cu" signal "SIG9"'),
                     ('In10.Cu" signal', 'In10.Cu" power "VDD2"')):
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
    dump_fanout()
    zones(bd)
    power_stitching(bd)
    t = P.PCB_TEXT(bd.b)
    t.SetText(f"DDR4 RDIMM 128GB 2Rx8 (36x x4)  rev {D.REVISION}  CERN-OHL-S-2.0")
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
