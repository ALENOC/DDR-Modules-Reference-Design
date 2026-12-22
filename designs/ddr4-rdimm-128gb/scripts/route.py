"""Grid router for the DDR4 RDIMM 128GB board.

A deterministic A* router on a 0.05 mm grid over the eight signal layers of
the 12 copper stackup (F.Cu, In2.Cu, In4.Cu, In6.Cu, In7.Cu, In9.Cu, In11.Cu,
B.Cu; In1/In7 GND and In4/In10 VDD are planes). Written for this card, not as
a general autorouter:

  * the register U1 sits in the central bay and drives the command/address
    fly-by nets under the RDIMM dual-branch topology: each CA net is a pair
    of symmetric branches out of U1 (one through the chip columns left of
    the bay, one through the columns right), each ordered fly-by from the
    register outward, one segment at a time, and a segment may not touch
    earlier segments of the same net, so no T branches;
  * the DRAM-only nets (bank bits and die address without a register ball)
    and the per rank nets (CK, CS) are chains over their chips the same way;
  * the byte lane data nets are point to point trees between the four
    fan-out vias of one lane column (both package ranks share the bus);
  * the SPD bus and VDDSPD are small trees between U1 and the EEPROM U15;
  * the U15 ground pad lands on the GND planes through a stub to the nearest
    GND via;
  * clearance is checked against real copper geometry (pads, tracks, vias,
    board edge) so the result passes KiCad DRC with the project rules.

The chains run on the six inner signal layers only: the outer copper stays
free for the fan-out dog-bones and for hand tuning. The result is a first
routing pass; length matching is tuned by hand afterwards.
"""

import heapq
import math
import os
import re
import sys
import time

import numpy as np
import pcbnew as P

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
import negotiate  # noqa: E402
import gen_pcb  # noqa: E402
import project  # noqa: E402

GRID = 0.05
OX, OY = gen_pcb.OX, gen_pcb.OY
# twelve layer card: In1/In7 GND and In4/In10 VDD are planes; the eight signal
# layers below carry the routing. LAYERS holds them in stack order; the
# indices below refer to this list, not to the KiCad layer enum.
LAYERS = [P.F_Cu, P.In2_Cu, P.In4_Cu, P.In6_Cu, P.In7_Cu, P.In9_Cu, P.In11_Cu,
          P.B_Cu]
INNER = [1, 2, 3, 4, 5, 6]       # the chains live on the inner signal layers
CLR = 0.10                       # copper clearance (net classes)
TW = 0.10                        # routed track width
TW_CLK = 0.127                   # routed width of the clock pairs (project.DDR_CLK:
                                 # coupled Zdiff 80-83 ohm vs the 82 ohm termination)
# exact via-to-via spacing rules (centre distance): 0.425 = 0.075 hole radius
# + 0.20 hole clearance + 0.15 pad radius for vias of different nets;
# 0.40 = 0.25 hole to hole + 0.15 hole diameter for vias of the same net.
VIA_SPACE_OTHER = 0.425
VIA_SPACE_SAME = 0.40
# keep-out around foreign copper for a track centre. The 0.05 mm grid is fine
# enough that the fan-out vias (0.4 mm, 0.8 mm staggered pitch) leave a
# 0.05 mm threading gap at the lane midpoints, which is exactly the copper
# clearance: no extra margin fits, so none is added.
INFL = CLR + TW / 2              # 0.15 mm
# slack on every keep-out stamp: the grid quantisation lets a track centre sit
# up to one cell outside the disc, so the stamps carry extra radius. It must
# stay at or below 0.04: the fan-out via field threads at a 0.40 mm midpoint
# (0.8 mm staggered pitch), and a stamp above that closes the last threading
# gap on every lane. Residual mask leaks are not a DRC risk any more: every
# commit goes through the exact copper check and is rejected instead.
STAMP = 0.04
VIA_COST = 12.0
NEG_OUTER = 0.4          # extra cost per cell on the outer coppers in the negotiated pass
NEG_TIME_CAP = 2400.0    # seconds, negotiation loop
NEG_MAX_IT = int(os.environ.get("RDIMM_NEG_MAXIT", "160"))  # dry-run cap (RDIMM_NEG_MAXIT)
NEG_WIDE_AFTER = 8       # consecutive conflicting iterations before a hop is re-routed in the wide box
SWAP_MAX_TEAR = 6        # maximum number of committed hops torn up for one open hop
SWAP_HALO = 4            # cells of 0.05 mm, conflict distance of the swap repair
# layer sets tried by the swap repair, one corridor per set: None = all eight
# signal layers, the pairs are In2/In3, In5/In6, In8/In9
SWAP_LAYER_SETS = [None, (1, 2), (3, 4), (5, 6), (1, 2, 3, 4, 5, 6)]
# maximum number of torn hops in the final mini negotiation of the swap repair
SWAP_NEG_MAX_TEAR = 20
NEG_NEIGH_MM = 0.6       # mm, dilation radius of the overused cells for the neighbour rip-up
NEG_NEIGH_FAC = 3        # neighbour candidates per conflicting hop
VOID_MASKS = None        # per layer reference plane voids, set in main
DETOUR_REL, DETOUR_ABS = 1.3, 3.0     # soft detour: beyond max(1.3 x, + 3 mm) of the static shortest path
DETOUR_COST = 0.4        # extra cost per cell outside that ellipse
if os.environ.get("RDIMM_DETOUR"):   # "rel,abs,cost": variant runs (run3fp.sh)
    DETOUR_REL, DETOUR_ABS, DETOUR_COST = (float(v) for v in os.environ["RDIMM_DETOUR"].split(","))
# CA nets (register to DRAM chains, si_audit check 3) can take a tighter cap:
# (rel, abs, cost), None keeps the global values
DETOUR_CA = None
if os.environ.get("RDIMM_DETOUR_CA"):
    DETOUR_CA = tuple(float(v) for v in os.environ["RDIMM_DETOUR_CA"].split(","))
CA_NET = re.compile(r"Q[AB]_|QRST|QPAR")
# the same for the data nets (DQ/DQS lanes, si_audit check 4) and the clock
# pairs (check 5), and RDIMM_WIDE_CAP=1 keeps the cap on the wide box retry of
# a long standing conflict (otherwise that retry runs uncapped)
DETOUR_DATA = DETOUR_CLK = None
if os.environ.get("RDIMM_DETOUR_DATA"):
    DETOUR_DATA = tuple(float(v) for v in os.environ["RDIMM_DETOUR_DATA"].split(","))
if os.environ.get("RDIMM_DETOUR_CLK"):
    DETOUR_CLK = tuple(float(v) for v in os.environ["RDIMM_DETOUR_CLK"].split(","))
WIDE_CAP = os.environ.get("RDIMM_WIDE_CAP", "0") == "1"
DATA_NET = re.compile(r"DQS?\d|CB\d")
CLK_NET = re.compile(r"Y\d_[PN]$")
PREF_COST = 0.5          # DQ lane pair: extra cost per cell off the preferred layers
# SI and EMI rules (task 3e): costs in cell-step units (one cell = 0.05 mm)
W_VOID = 2.0             # per cell of a track over a void of its reference plane
W_BROAD = float(os.environ.get("RDIMM_W_BROAD", "1.0"))   # per cell with another net's track within 0.1 mm on the adjacent layer of its pair
W_OWN = float(os.environ.get("RDIMM_W_OWN", "0.0"))  # per cell within 0.3 mm of another hop of the same net (opt in)
OWN_JOIN = 0.5           # mm, disc around each hop end where that cost is off (the hops join there)
W_CP = 0.5               # per cell with another net's track within 0.3 mm centre spacing, same layer
PAIR_PEN = 0.9           # per cell outside the corridor of the P hop (DQS N hops)
PAIR_REACH = 0.55        # mm, DQS pair corridor half width (centre distance to P)
# Clock pairs Y0..Y3 travel as a real coupled pair: the corridor is tightened to
# 0.25 mm (at 0.55 the N leg ran up to 0.55 mm from P and 97 % of Y0 stayed
# uncoupled; si_audit check 5 counts samples within 0.40 mm as coupled) and the
# out-of-corridor penalty is raised to 1.2 so soft retries still hug the P leg.
# DQS keeps the old 0.55/0.9 so its convergence does not change.
PAIR_PEN_CLK = 1.2
PAIR_REACH_CLK = 0.25
PAIR_JOIN = 1.2          # mm, disc around each N endpoint that stays open inside the
                         # hard pair corridor (the N via sits about 0.8 mm from the P via)
PAIR_FIX_TOL = 0.25      # mm, P/N length difference per hop that triggers the pair leg repair
PAIR_LEG_BUDGET_S = 900   # seconds, time budget of the pair leg repair
PAIR_LEG_GAIN = 0.3        # mm, smallest P/N difference drop a rerouted leg must bring
PAIR_PAIR_DIRECT = 5.0     # mm, gap below which shortening one leg is tried
                           # alone; above it both legs are re-negotiated P-first
                           # (run 1: no single-leg reroute closed a >= 5 mm gap)
VIA_GND_VDD = 6.0        # extra cost of a via between a GND and a VDD referenced layer
VIA_TO_VPP = 4.0         # extra cost of a via to or from In9/B (allowed in courtyards only)
# si_audit check 2: a change between a layer over In1 GND (F, In2) and one over
# In7 GND (In6, In8) needs a GND via within 1.0 mm. With RDIMM_GG=1 such a
# change away from the GND vias of the placed board costs GG_PEN (negotiated
# pass, cell units; one via cost in the single net A*), and so does a hop end
# on the other group at a via whose fixed fan-out copper sits on one group.
GG_ON = os.environ.get("RDIMM_GG", "0") == "1"
GG_PEN = float(os.environ.get("RDIMM_GG_PEN", "60")) if GG_ON else 0.0
GG_REACH = 0.95          # mm, GND via centre to signal via centre (the audit allows 1.0)
# RDIMM_RELAX_REPAIR=1: the open repair stages after the negotiation (rip-up
# rounds, swap repair, tree attach, open rescue) run with the GND to GND
# penalty and the opt-in detour caps off, so closing an open is as free as in
# the plain router; only the hops those stages touch lose the preferences.
RELAX_REPAIR = os.environ.get("RDIMM_RELAX_REPAIR", "0") == "1"
_RELAX_SAVED = []
BAND9 = 0.35             # mm, In9/B keep-out each side of a VPP/VTT boundary of In10
ESC_PASSIVE = 1.2        # mm, escape disc around a B.Cu passive pad (In9/B via allowed)
ESC_J1 = 3.5             # mm, escape band above the J1 B.Cu fingers
CAP_REL, CAP_ABS = 1.3, 3.0     # detour cap: max(1.3 x straight, straight + 3 mm)
REF_OF = [1, 1, 3, 5, 8, 8, 10, 12]   # reference plane (In index) of each LAYERS entry
EDGE_CLR = 0.25
EDGE_IN = 0.35           # inner track centre to Edge.Cuts: the 0.25 copper rule
                         # plus the widest track half (TW_CLK/2 = 0.0635) plus
                         # slack - run 1 kept centres at 0.25, so the 0.127 clock
                         # copper landed 0.1865 from the edge (7 edge violations)
EDGE_STRIP_MM = 2.5      # mm, width of the edge strip where the plane fill
                         # outline keep-out applies to inner track centres
EDGE_OUT = 0.58          # outer signal track centre to card edge: 0.5 mm + half track + slack
# contact band: the pour/via keep-out over the gold fingers. No via may be
# placed inside it (KiCad rule area), so a track leaves a finger pad upwards
# and reaches a via only below this line.
BAND_TOP = D.CONTACT_TOP_Y - 0.25          # 28.40 mm, keep-out zone top
VIA_BAND_Y = BAND_TOP - 0.30               # via centres stay below this
RELEASE_PAD = 1.6                          # endpoint release radius for pad
                                           # endpoints (covers the finger pad
                                           # keep-out box half diagonal)
RELEASE_HALO = 4                           # cells of 0.05 mm, 0.2 mm >= 0.075
                                           # hole radius + 0.20 hole clearance
                                           # + 0.05 half track - 0.15 via copper
                                           # radius: the release disc may not
                                           # open the clearance ring of foreign
                                           # copper
REQ_SLACK = 0.0                            # margin on the emit-time check; 0
# keeps the exact check at true clearance, so a track landing exactly on the
# 0.10 mm boundary is accepted (KiCad flags gap < clearance, not <=) instead of
# being thrown away as an open. Anything below true clearance is still rejected.
CHECK_EPS = 1e-7                           # mm; float-noise absorption on the
# emit-time check, 1000x below KiCad's 1 nm resolution, so it never lets a real
# shortfall through but accepts a track sitting exactly on the boundary.
# direction cost factors per layer: (horizontal, vertical, diagonal). Adjacent
# inner layers are made orthogonal (one prefers horizontal, the next vertical)
# so a pair of layers routing the same net at a via change runs H then V instead
# of two parallel runs stacking crosstalk: In2/In3, In5/In6, In8/In9. The outer
# copper keeps its factors for completeness.
DIRCOST = [(1.0, 1.0, 1.0),        # F.Cu
           (1.0, 1.2, 1.1),        # In2 horizontal
           (1.2, 1.0, 1.1),        # In3 vertical
           (1.0, 1.2, 1.1),        # In5 horizontal
           (1.2, 1.0, 1.1),        # In6 vertical
           (1.0, 1.2, 1.1),        # In8 horizontal
           (1.2, 1.0, 1.1),        # In9 vertical
           (1.15, 1.0, 1.1)]       # B.Cu

NX = int(math.ceil(D.CARD_W / GRID)) + 1
NY = int(math.ceil(D.CARD_H / GRID)) + 1

E = gen_pcb.EDGE

# 8-connected grid moves: (dy, dx)
MOVES = [(0, 1), (0, -1), (1, 0), (-1, 0),
         (1, 1), (1, -1), (-1, 1), (-1, -1)]


def c2mm(i):
    """Board mm of a grid cell centre."""
    return OX + i * GRID


def mm2c(v):
    """Grid cell of a board mm coordinate."""
    return int(round((v - OX) / GRID))


def disk(r_cells):
    out = []
    R = int(math.ceil(r_cells))
    for dy in range(-R, R + 1):
        for dx in range(-R, R + 1):
            if dx * dx + dy * dy <= r_cells * r_cells + 1e-9:
                out.append((dy, dx))
    return out


def release_mask(noc, code, ey, ex, rr, halo):
    """Cells of the release disc around endpoint (ey, ex) of radius rr (cells)
    that may be opened: inside the disc and farther than halo cells from any
    copper of another net (noc != 0 and noc != code). Cells outside the window
    are ignored. Returns a bool array of the shape of noc; all work stays in
    the disc box (grown by halo for the foreign copper test)."""
    H, W = noc.shape
    out = np.zeros((H, W), bool)
    dy0, dy1 = max(0, ey - rr), min(H - 1, ey + rr)
    dx0, dx1 = max(0, ex - rr), min(W - 1, ex + rr)
    if dy1 < dy0 or dx1 < dx0:
        return out
    yy, xx = np.mgrid[dy0:dy1 + 1, dx0:dx1 + 1]
    disc = ((yy - ey) ** 2 + (xx - ex) ** 2) <= rr * rr
    # foreign copper within halo of the disc box
    gy0, gy1 = max(0, dy0 - halo), min(H - 1, dy1 + halo)
    gx0, gx1 = max(0, dx0 - halo), min(W - 1, dx1 + halo)
    sub = noc[gy0:gy1 + 1, gx0:gx1 + 1]
    ys, xs = np.nonzero((sub != 0) & (sub != code))
    if len(ys):
        bh, bw = dy1 - dy0 + 1, dx1 - dx0 + 1
        ys = ys + gy0 - dy0
        xs = xs + gx0 - dx0
        blocked = np.zeros((bh, bw), bool)
        for dy, dx in disk(halo):
            y2, x2 = ys + dy, xs + dx
            ok = (y2 >= 0) & (y2 < bh) & (x2 >= 0) & (x2 < bw)
            blocked[y2[ok], x2[ok]] = True
        disc &= ~blocked
    out[dy0:dy1 + 1, dx0:dx1 + 1] = disc
    return out


def erode(mask, offsets):
    out = mask.copy()
    H, W = mask.shape
    for dy, dx in offsets:
        if dy == 0 and dx == 0:
            continue
        sh = np.zeros_like(mask)
        ys = slice(max(0, -dy), H - max(0, dy))
        yd = slice(max(0, dy), H - max(0, -dy))
        xs = slice(max(0, -dx), W - max(0, dx))
        xd = slice(max(0, dx), W - max(0, -dx))
        sh[ys, xs] = mask[yd, xd]
        out &= sh
    return out


class Board:
    """The generated board as seen by the router: existing copper per layer
    (fan-out dog-bones, vias, pads) rasterised into keep-out masks, plus the
    net code of every item so foreign copper can be told from our own."""

    def __init__(self, path):
        self.path = path
        self.b = P.LoadBoard(path)
        self.nets = {}
        nl = self.b.GetNetInfo()
        for i in range(nl.GetNetCount()):
            ni = nl.GetNetItem(i)
            self.nets[ni.GetNetname()] = ni
        # Two via-barrel keep-out variants (Option 1, two blocked masks). occ
        # carries the 0.325 mm signal value every 0.10 mm net needs from a barrel;
        # occ_clk carries the 0.3385 mm clock value the 0.127 mm DDR_CLK pairs
        # need from ANY barrel (verify line 623: req = width/2 + ihalf, so a
        # 0.127 track needs 0.0635 + 0.275 = 0.3385, a 0.10 track 0.05 + 0.275 =
        # 0.325). Tracks/pads are identical in both; only the existing-via discs
        # differ. The Router builds blocked / blocked_clk and picks per net, so
        # the clock A* can never route 0.0135 mm short of a signal barrel.
        self.occ = [np.zeros((NY, NX), dtype=bool) for _ in LAYERS]
        self.occ_clk = [np.zeros((NY, NX), dtype=bool) for _ in LAYERS]
        self.net_of = [np.zeros((NY, NX), dtype=np.int16) for _ in LAYERS]
        # wider keep-out discs for the A* via test (see _add)
        self.via_keep = [np.zeros((NY, NX), dtype=bool) for _ in LAYERS]
        self._rasterise()

    def _window(self, x0, x1, y0, y1):
        """Cell-centre coordinate grids for a cell window, clipped to the board."""
        x0 = max(0, x0)
        y0 = max(0, y0)
        x1 = min(NX - 1, x1)
        y1 = min(NY - 1, y1)
        if x1 < x0 or y1 < y0:
            return None, None, None, None
        xs = (np.arange(x0, x1 + 1) * GRID + OX)[None, :]
        ys = (np.arange(y0, y1 + 1) * GRID + OY)[:, None]
        return xs, ys, x0, y0

    def _apply(self, li, x0, y0, m, netcode, via, occ_dst=None):
        if via:
            self.via_keep[li][y0:y0 + m.shape[0], x0:x0 + m.shape[1]] |= m
        else:
            dst = self.occ if occ_dst is None else occ_dst
            reg = dst[li][y0:y0 + m.shape[0], x0:x0 + m.shape[1]]
            reg |= m
            # net_of is the shared netcode map; stamp it only on the signal pass
            if netcode is not None and occ_dst is None:
                nreg = self.net_of[li][y0:y0 + m.shape[0], x0:x0 + m.shape[1]]
                nreg[:] = np.where(m, netcode, nreg)

    def _add(self, li, pts_mm, width, netcode, hole_r=None):
        # Exact sub-cell keep-out: every cell is tested against the true item
        # geometry, not a disc snapped to the grid. Off-grid copper (fan-out
        # vias at arbitrary mm positions) would otherwise get a mask centre up
        # to half a cell diagonal (0.035 mm) away from the real item, which is
        # enough to leak the emit-time clearance check by a few microns.
        r = INFL + width / 2 + STAMP
        if hole_r is not None:
            # Existing via barrel: the binding rule for a track is the hole
            # clearance (drill radius + 0.20 + half track). occ keeps the 0.325 mm
            # 0.10-track value, occ_clk the 0.3385 mm 0.127-track value the clock
            # needs from ANY barrel (verify line 623 keys off the routed width).
            # Run 1 kept every barrel at 0.325 and emitted the clock 0.0135 short
            # (199 hole_clearance DRC); run 2 widened EVERY barrel to 0.3385 and
            # stalled the CA/QB fan-out at ~90-95 conflicts. Two masks let the
            # Router give the clock the 0.3385 barrel and the 0.10 nets the 0.325
            # lane width, exactly like K_TT_CLK / K_TV_CLK.
            r_sig = max(INFL + width / 2, hole_r + 0.20 + TW / 2 - 1e-6)
            r_clk = max(INFL + width / 2, hole_r + 0.20 + TW_CLK / 2 - 1e-6)
        # A new via is a disc of radius VIA_D/2, not a track centre: its keep-out
        # against this item is wider (via radius + clearance + item half width).
        # occ/blocked stay track sized for track routing; via_keep carries the
        # wider disc so the A* via test does not drop a via onto foreign copper.
        rv = VIA_D / 2 + CLR + width / 2 + STAMP
        for a, c in zip(pts_mm, pts_mm[1:]):
            # (radius, occ destination, is-via) stamps for this segment. A track
            # or pad stamps both occ and occ_clk identically plus the via_keep
            # disc; an existing via stamps occ at 0.325 and occ_clk at 0.3385.
            if hole_r is None:
                stamps = ((r, None, False), (rv, None, True))
            else:
                stamps = ((r_sig, None, False), (r_clk, self.occ_clk, False))
            for rad, dst, via in stamps:
                R = int(math.ceil(rad / GRID))
                x0, x1, y0, y1 = (min(mm2c(a[0]), mm2c(c[0])) - R,
                                  max(mm2c(a[0]), mm2c(c[0])) + R,
                                  min(mm2c(a[1]), mm2c(c[1])) - R,
                                  max(mm2c(a[1]), mm2c(c[1])) + R)
                xs, ys, x0, y0 = self._window(x0, x1, y0, y1)
                if xs is None:
                    continue
                dx, dy = c[0] - a[0], c[1] - a[1]
                ll = dx * dx + dy * dy
                if ll == 0:
                    d2 = (xs - a[0]) ** 2 + (ys - a[1]) ** 2
                else:
                    t = ((xs - a[0]) * dx + (ys - a[1]) * dy) / ll
                    t = np.clip(t, 0.0, 1.0)
                    d2 = (xs - (a[0] + t * dx)) ** 2 + (ys - (a[1] + t * dy)) ** 2
                self._apply(li, x0, y0, d2 <= rad * rad + 1e-12,
                            netcode, via, occ_dst=dst)
                if hole_r is None and not via:
                    # track/pad keep-out is identical in both masks; mirror it
                    self._apply(li, x0, y0, d2 <= rad * rad + 1e-12,
                                netcode, False, occ_dst=self.occ_clk)

    def _add_viakeep(self, li, pts_mm, width):
        rv = VIA_D / 2 + CLR + width / 2 + STAMP
        a = pts_mm[0]
        R = int(math.ceil(rv / GRID))
        xs, ys, x0, y0 = self._window(mm2c(a[0]) - R, mm2c(a[0]) + R, mm2c(a[1]) - R, mm2c(a[1]) + R)
        if xs is None:
            return
        d2 = (xs - a[0]) ** 2 + (ys - a[1]) ** 2
        self._apply(li, x0, y0, d2 <= rv * rv + 1e-12, None, True)

    def _add_rect(self, li, cx, cy, hx, hy, netcode):
        """Keep-out of a rectangular pad: exact distance from each cell centre
        to the pad rectangle, so off-grid pad centres (the edge connector
        fingers) get a mask that hugs the true copper instead of a snapped
        box."""
        rt = INFL + STAMP
        rv = VIA_D / 2 + CLR + STAMP
        for rad, via in ((rt, False), (rv, True)):
            R = int(math.ceil(rad / GRID))
            x0, x1, y0, y1 = (mm2c(cx - hx) - R, mm2c(cx + hx) + R,
                              mm2c(cy - hy) - R, mm2c(cy + hy) + R)
            xs, ys, x0, y0 = self._window(x0, x1, y0, y1)
            if xs is None:
                continue
            dx = np.maximum(np.abs(xs - cx) - hx, 0.0)
            dy = np.maximum(np.abs(ys - cy) - hy, 0.0)
            self._apply(li, x0, y0, dx * dx + dy * dy <= rad * rad + 1e-12,
                        netcode, via)

    def _rasterise(self):
        # Tracks() also yields the vias: they are PCB_VIA, a track subclass.
        # A through via barrel is copper on every layer it spans, so its
        # keep-out is stamped on all eight signal layers, not just F/B.
        for t in self.b.Tracks():
            if t.Type() == P.PCB_VIA_T:
                p = t.GetStart()
                pt_mm = [(p.x / 1e6, p.y / 1e6)] * 2
                w = t.GetWidth(P.F_Cu) / 1e6
                hr = t.GetDrillValue() / 1e6 / 2
                for li in range(len(LAYERS)):
                    self._add(li, pt_mm, w, t.GetNetCode(), hole_r=hr)
                    # the wider new-via keep-out keeps the generic radius
                    self._add_viakeep(li, pt_mm, w)
            elif t.GetLayer() in LAYERS:
                self._add(LAYERS.index(t.GetLayer()),
                          [(t.GetStart().x / 1e6, t.GetStart().y / 1e6),
                           (t.GetEnd().x / 1e6, t.GetEnd().y / 1e6)],
                          t.GetWidth() / 1e6, t.GetNetCode())
        for fp in self.b.Footprints():
            for pad in fp.Pads():
                # GetLayer() reports the footprint layer for every pad; ask
                # per copper instead, or the back-rank and back-finger pads
                # land on the wrong keep-out layer
                li = next((i for i in range(len(LAYERS)) if pad.IsOnLayer(LAYERS[i])), None)
                if li is None:
                    continue
                # rectangular keep-out from the real pad extent, rotation
                # included (GetSize is the unrotated pad frame: a part turned
                # by 90 degrees would get its box on the wrong axis); a round
                # pad comes back square and the square of the radius covers
                # the circle everywhere (conservative at corners)
                bb = pad.GetBoundingBox()
                self._add_rect(li, bb.GetCenter().x / 1e6, bb.GetCenter().y / 1e6,
                               bb.GetWidth() / 1e6 / 2, bb.GetHeight() / 1e6 / 2,
                               pad.GetNetCode())


def _sample_arc(a, m, b, n=16):
    """Sample the circular arc through points a, m, b into n+1 points, walking
    the direction that actually passes through m."""
    ax, ay = a
    mx, my = m
    bx, by = b
    d = 2.0 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my))
    if abs(d) < 1e-12:
        return [a, m, b]
    ux = ((ax * ax + ay * ay) * (my - by) + (mx * mx + my * my) * (by - ay)
          + (bx * bx + by * by) * (ay - my)) / d
    uy = ((ax * ax + ay * ay) * (bx - mx) + (mx * mx + my * my) * (ax - bx)
          + (bx * bx + by * by) * (mx - ax)) / d
    rad = math.hypot(ax - ux, ay - uy)
    a0 = math.atan2(ay - uy, ax - ux)
    am = math.atan2(my - uy, mx - ux)
    ab = math.atan2(by - uy, bx - ux)
    two_pi = 2.0 * math.pi
    ccw = (ab - a0) % two_pi
    if (am - a0) % two_pi <= ccw:
        return [(ux + rad * math.cos(a0 + ccw * i / n),
                 uy + rad * math.sin(a0 + ccw * i / n)) for i in range(n + 1)]
    cw = (a0 - ab) % two_pi
    return [(ux + rad * math.cos(a0 - cw * i / n),
             uy + rad * math.sin(a0 - cw * i / n)) for i in range(n + 1)]


def card_outline():
    """The MO-309 card outline as a dense ordered polygon in board mm. It
    mirrors gen_pcb.Builder.outline() but samples every arc, so the curved
    contact profile (latch notches, key notch, ramps) is captured exactly.
    KiCad 10 Drawings() drops the gr_arc items, so tracing them would leave the
    notch openings inside the keep-out mask and let copper sit on the arc."""
    W, H = D.CARD_W, D.CARD_H
    c, r, nd = 1.25, 0.75, 1.5
    rise = E.EDGE_RISE
    notches = [(H - 17.6, H - 14.6), (H - 11.0, H - 8.0)]
    k0 = E.KEY_CENTER_X - E.KEY_WIDTH / 2
    k1 = E.KEY_CENTER_X + E.KEY_WIDTH / 2
    ktop = H - E.KEY_DEPTH
    s45 = math.sin(math.pi / 4)
    c45 = math.cos(math.pi / 4)
    path = [("L", (0, c)), ("L", (c, 0)), ("L", (W - c, 0)), ("L", (W, c))]
    for y0, y1 in notches:
        path += [("L", (W, y0)), ("L", (W - nd + r, y0)),
                 ("A", (W - nd + r - r * s45, y0 + r - r * c45), (W - nd, y0 + r)),
                 ("L", (W - nd, y1 - r)),
                 ("A", (W - nd + r - r * s45, y1 - r + r * c45), (W - nd + r, y1)),
                 ("L", (W, y1))]
    path += [("L", (W, H - rise)), ("L", (E.RAMP_RIGHT[1], H - rise)),
             ("L", (E.RAMP_RIGHT[0], H)), ("L", (k1, H)), ("L", (k1, ktop + r)),
             ("A", (E.KEY_CENTER_X, ktop), (k0, ktop + r)),
             ("L", (k0, H)), ("L", (E.RAMP_LEFT[1], H)),
             ("L", (E.RAMP_LEFT[0], H - rise)), ("L", (0, H - rise))]
    for y0, y1 in reversed(notches):
        path += [("L", (0, y1)), ("L", (nd - r, y1)),
                 ("A", (nd - r + r * s45, y1 - r + r * c45), (nd, y1 - r)),
                 ("L", (nd, y0 + r)),
                 ("A", (nd - r + r * s45, y0 + r - r * c45), (nd - r, y0)),
                 ("L", (0, y0))]
    path += [("L", (0, c))]
    pts = [path[0][1]]
    cur = path[0][1]
    for step in path[1:]:
        if step[0] == "L":
            if step[1] != cur:
                pts.append(step[1])
            cur = step[1]
        else:
            pts.extend(_sample_arc(cur, step[1], step[2])[1:])
            cur = step[2]
    return [(OX + x, OY + y) for x, y in pts]


def edge_free(board, clr=None):
    """Cells that are inside the card and at least EDGE_CLR away from the
    edge cuts. The outline is rebuilt analytically from the MO-309 geometry
    with every arc sampled (card_outline), then the inside mask is eroded by
    EDGE_CLR."""
    pts = card_outline()
    # vectorised ray-cast point in polygon over the whole grid
    xs = (np.arange(NX) * GRID + OX)[None, :]
    ys = (np.arange(NY) * GRID + OY)[:, None]
    inside = np.zeros((NY, NX), dtype=bool)
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        cond = (ys >= min(y0, y1)) & (ys < max(y0, y1)) & (y1 != y0)
        if not cond.any():
            continue
        t = (ys - y0) / (y1 - y0)
        xcross = x0 + t * (x1 - x0)
        inside ^= cond & (xs < xcross)
    return erode(inside, disk((EDGE_CLR if clr is None else clr) / GRID))


def _seg_seg_dist(a1, b1, a2, b2):
    """Minimum distance between segments a1-b1 and a2-b2 (zero when they cross)."""
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2 = orient(a1, b1, a2), orient(a1, b1, b2)
    o3, o4 = orient(a2, b2, a1), orient(a2, b2, b1)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(_pt_seg_dist(a1, a2, b2), _pt_seg_dist(b1, a2, b2),
               _pt_seg_dist(a2, a1, b1), _pt_seg_dist(b2, a1, b1))


def _pt_seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    ll = dx * dx + dy * dy
    if ll == 0:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / ll))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


class CopperIndex:
    """Every piece of copper on the board as exact geometry, bucketised for
    fast bbox queries. The router commits a segment only after this index
    confirms copper clearance against all foreign copper, so the emitted
    board cannot contain a clearance or shorting violation even when the
    rasterised keep-out masks leak under congestion."""

    BUCKET = 2.0

    def __init__(self):
        self.items = [[] for _ in LAYERS]     # (x0,y0,x1,y1,half,code,kind)
        self.buckets = [dict() for _ in LAYERS]

    def add_seg(self, li, a, b, half, code, kind):
        # the true endpoints are kept, not their min/max corners: a "\" diagonal
        # item would come back as the mirrored "/" segment and the check would
        # measure the wrong geometry (false rejects on every diagonal stub)
        it = (a[0], a[1], b[0], b[1], half, code, kind)
        self.items[li].append(it)
        bk = self.buckets[li]
        h = half + 0.01
        x0, x1 = min(a[0], b[0]), max(a[0], b[0])
        y0, y1 = min(a[1], b[1]), max(a[1], b[1])
        for gy in range(int(math.floor((y0 - h) / self.BUCKET)),
                        int(math.floor((y1 + h) / self.BUCKET)) + 1):
            for gx in range(int(math.floor((x0 - h) / self.BUCKET)),
                            int(math.floor((x1 + h) / self.BUCKET)) + 1):
                bk.setdefault((gx, gy), []).append(it)

    def add_pad(self, li, cx, cy, hx, hy, code):
        # the four edges of the pad rectangle as zero-length segments
        for a, b in (((cx - hx, cy - hy), (cx + hx, cy - hy)),
                     ((cx - hx, cy + hy), (cx + hx, cy + hy)),
                     ((cx - hx, cy - hy), (cx - hx, cy + hy)),
                     ((cx + hx, cy - hy), (cx + hx, cy + hy))):
            self.add_seg(li, a, b, 0.0, code, 0)

    def query(self, li, x0, y0, x1, y1):
        bk = self.buckets[li]
        out = {}
        for gy in range(int(math.floor(y0 / self.BUCKET)),
                        int(math.floor(y1 / self.BUCKET)) + 1):
            for gx in range(int(math.floor(x0 / self.BUCKET)),
                            int(math.floor(x1 / self.BUCKET)) + 1):
                for it in bk.get((gx, gy), ()):
                    out[id(it)] = it
        return list(out.values())

    def verify(self, li, pts, code, width):
        """(worst margin, worst item) of a polyline run to foreign copper.
        The margin is distance minus the required copper clearance; negative
        means a violation. kind 0 items are track segments and pad edges (the
        item half width joins the requirement), kind 1 items are via barrels
        of the hole-rule radius (drill/2 + 0.20 clearance)."""
        worst = (1e9, None)
        x0 = min(p[0] for p in pts) - 1.0
        x1 = max(p[0] for p in pts) + 1.0
        y0 = min(p[1] for p in pts) - 1.0
        y1 = max(p[1] for p in pts) + 1.0
        for it in self.query(li, x0, y0, x1, y1):
            ax, ay, bx, by, ihalf, icode, kind = it
            if icode == code:
                continue
            # kind 1 (via barrel) carries the hole-clearance rule inside its
            # radius already, so no extra clearance is added on top of it
            req = width / 2 + ihalf + (0.0 if kind == 1 else CLR) + REQ_SLACK
            ix0, ix1 = min(ax, bx), max(ax, bx)
            iy0, iy1 = min(ay, by), max(ay, by)
            for a, b in zip(pts, pts[1:]):
                # cheap bbox rejection before the exact distance
                if (max(a[0], b[0]) + req < ix0
                        or ix1 + req < min(a[0], b[0])
                        or max(a[1], b[1]) + req < iy0
                        or iy1 + req < min(a[1], b[1])):
                    continue
                if kind == 1:
                    d = _pt_seg_dist((ax, ay), a, b)
                else:
                    d = _seg_seg_dist(a, b, (ax, ay), (bx, by))
                if d - req < worst[0]:
                    worst = (d - req, it)
        return worst

    def add_run(self, li, pts, code, width):
        for a, b in zip(pts, pts[1:]):
            self.add_seg(li, a, b, width / 2, code, 0)

    def add_via(self, li, p, code, dia=None, drill=None):
        # The board hole-clearance rule (0.20 mm from the drill edge) is the
        # binding one for foreign copper with the router via: drill radius +
        # 0.20 exceeds the pad radius, so a via barrel is indexed at that
        # radius and the clearance term is folded into it (see verify, kind 1).
        # A larger board via (the 0.4/0.2 passive vias) is indexed at the
        # larger of its hole term and its copper radius + 0.10.
        dia = VIA_D if dia is None else dia
        drill = VIA_DRILL if drill is None else drill
        r = max(drill / 2 + 0.20, dia / 2 + 0.10)
        for l2 in range(len(LAYERS)):
            self.add_seg(l2, p, p, r, code, 1)


def vtt_link_mask(b):
    """Cells where a router via must not go: the VTT zone of In10 (the real
    outline, after gen_pcb moved its edges) grown by 0.35 mm, minus the two
    end strips, where the terminations need vias. Even-odd fill of the
    rectilinear outline, then a dilation."""
    inside = np.zeros((NY, NX), dtype=bool)
    ys = (np.arange(NY) * GRID + OY)[:, None]
    xs = (np.arange(NX) * GRID + OX)[None, :]
    for z in b.Zones():
        if z.GetNetname() != "VTT" or not z.IsOnLayer(P.In12_Cu):
            continue
        o = z.Outline()
        for k in range(o.OutlineCount()):
            ch = o.Outline(k)
            pts = [(ch.CPoint(j).x / 1e6, ch.CPoint(j).y / 1e6)
                   for j in range(ch.PointCount())]
            par = np.zeros((NY, NX), dtype=bool)
            for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
                if y1 == y2:
                    continue
                cond = (y1 <= ys) != (y2 <= ys)
                xint = x1 + (ys - y1) * (x2 - x1) / (y2 - y1)
                par ^= cond & (xs < xint)
            inside |= par
    if not inside.any():
        return inside
    off = disk(0.35 / GRID)
    grown = ~erode(~inside, off)
    for name in ("left_strip", "right_strip"):
        x0, y0, x1, y1 = gen_pcb.VTT_REGIONS[name]
        r = ((xs >= OX + x0) & (xs <= OX + x1) & (ys >= OY + y0) & (ys <= OY + y1))
        grown &= ~r
    # the J1 escape strip of the island (card y 26.0 to the contact band at
    # 28.4): a B.Cu finger under the island can leave B.Cu only through a via
    # there. The strip lies below and beside the pin 77 VTT landing, off the
    # landing to corridor current path, and the island stays continuous.
    x0, _y0, x1, _y1 = gen_pcb.VTT_REGIONS["island"]
    r = ((xs >= OX + x0) & (xs <= OX + x1) & (ys >= OY + 26.0) & (ys <= OY + 28.4))
    grown &= ~r
    return grown


def hop_cap(a, c):
    """Longest allowed routed length (mm) of a CA or clock hop."""
    d = math.hypot(a[0] - c[0], a[1] - c[1])
    return max(CAP_REL * d, d + CAP_ABS)


def path_len_mm(path):
    n = 0.0
    for k in range(1, len(path)):
        if path[k][0] == path[k - 1][0]:
            n += math.hypot(path[k][1] - path[k - 1][1], path[k][2] - path[k - 1][2]) * GRID
    return n


def courtyard_boxes(b):
    """Courtyard boxes (board mm) of the register and the DRAM packages."""
    out = []
    for fp in b.Footprints():
        ref = fp.GetReference()
        if not (ref == "U1" or (ref.startswith("U") and ref[1:].isdigit() and 16 <= int(ref[1:]) <= 51)):
            continue
        for lay in (P.F_CrtYd, P.B_CrtYd):
            c = fp.GetCourtyard(lay)
            if c.OutlineCount():
                bb = c.BBox()
                out.append((bb.GetLeft() / 1e6, bb.GetTop() / 1e6,
                            bb.GetRight() / 1e6, bb.GetBottom() / 1e6))
                break
    return out


def _box_mask(boxes, grow=0.0):
    m = np.zeros((NY, NX), dtype=bool)
    for x0, y0, x1, y1 in boxes:
        xa, xb = max(0, mm2c(x0 - grow)), min(NX - 1, mm2c(x1 + grow))
        ya, yb = max(0, mm2c(y0 - grow)), min(NY - 1, mm2c(y1 + grow))
        m[ya:yb + 1, xa:xb + 1] = True
    return m


def vtt_region_mask(b):
    """Cells inside the In10 VTT zone outline (even-odd fill)."""
    inside = np.zeros((NY, NX), dtype=bool)
    ys = (np.arange(NY) * GRID + OY)[:, None]
    xs = (np.arange(NX) * GRID + OX)[None, :]
    for z in b.Zones():
        if z.GetNetname() != "VTT" or not z.IsOnLayer(P.In12_Cu):
            continue
        o = z.Outline()
        for k in range(o.OutlineCount()):
            ch = o.Outline(k)
            pts = [(ch.CPoint(j).x / 1e6, ch.CPoint(j).y / 1e6) for j in range(ch.PointCount())]
            par = np.zeros((NY, NX), dtype=bool)
            for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
                if y1 == y2:
                    continue
                cond = (y1 <= ys) != (y2 <= ys)
                xint = x1 + (ys - y1) * (x2 - x1) / (y2 - y1)
                par ^= cond & (xs < xint)
            inside |= par
    return inside


def gg_relax(on):
    """Switch the SI preferences off (on=True) for an open repair stage, or
    back to their configured values."""
    global GG_PEN, DETOUR_CA, DETOUR_DATA, DETOUR_CLK, WIDE_CAP
    if on:
        _RELAX_SAVED.append((GG_PEN, DETOUR_CA, DETOUR_DATA, DETOUR_CLK, WIDE_CAP))
        GG_PEN, DETOUR_CA, DETOUR_DATA, DETOUR_CLK, WIDE_CAP = 0.0, None, None, None, False
        print("relaxed repair: GND to GND penalty and detour caps off", flush=True)
    elif _RELAX_SAVED:
        GG_PEN, DETOUR_CA, DETOUR_DATA, DETOUR_CLK, WIDE_CAP = _RELAX_SAVED.pop()
        print("relaxed repair: preferences back on", flush=True)


def gg_masks(board, v9):
    """(gg_ok, gg_attach) for si_audit check 2. gg_ok: cells within GG_REACH
    of a GND via of the board (all True when RDIMM_GG is off). gg_attach:
    via cell (y, x) -> signal layer indices a hop should not end on there,
    because the fixed fan-out copper of the via sits on the other GND group
    and no GND via is in reach."""
    ok = np.ones((NY, NX), dtype=bool)
    if not GG_ON:
        return ok, {}
    # the routers of the repair passes are rebuilt over the same board: keep
    # the result while the board holds the same vias
    n_via = sum(1 for t in board.b.Tracks() if t.Type() == P.PCB_VIA_T)
    cache = getattr(board, "_gg_cache", None)
    if cache is not None and cache[0] == n_via:
        return cache[1], cache[2]
    ok[:] = False
    rr = int(math.ceil(GG_REACH / GRID))
    yy, xx = np.ogrid[-rr:rr + 1, -rr:rr + 1]
    disc = (yy * yy + xx * xx) * GRID * GRID <= GG_REACH * GG_REACH
    sig_vias = []
    for t in board.b.Tracks():
        if t.Type() != P.PCB_VIA_T:
            continue
        x, y = t.GetPosition().x / 1e6, t.GetPosition().y / 1e6
        if t.GetNetname() == "GND":
            cx, cy = mm2c(x), mm2c(y)
            ya, yb, xa, xb = cy - rr, cy + rr + 1, cx - rr, cx + rr + 1
            dy0, dx0 = max(0, -ya), max(0, -xa)
            ya, xa = max(ya, 0), max(xa, 0)
            yb, xb = min(yb, NY), min(xb, NX)
            if ya < yb and xa < xb:
                ok[ya:yb, xa:xb] |= disc[dy0:dy0 + yb - ya, dx0:dx0 + xb - xa]
        elif t.GetNetname() and t.GetNetname() not in gen_pcb.SUPPLY_NETS:
            sig_vias.append((t.GetNetname(), x, y))
    fixed = _fixed_ends(board)
    rad = VIA_D / 2 + 0.06
    attach = {}
    for net, x, y in sig_vias:
        cx, cy = mm2c(x), mm2c(y)
        fl = {li for li, ex, ey in fixed.get(net, ()) if math.hypot(ex - x, ey - y) <= rad}
        ban = set()
        if not ok[cy, cx]:
            if fl & GG_A:
                ban |= GG_B
            if fl & GG_B:
                ban |= GG_A
            # a B.Cu stub alone (VPP reference): hops on both GND groups would
            # meet at the via (In2 next to In6/In8), keep them off F/In2. With
            # an F.Cu stub too (front and back ball on one via) In6/In8 are
            # already out and In2 sits next to F.
            if fl & {6, 7} and not fl & GG_A:
                ban |= GG_A
        if not v9[cy, cx] and fl:
            # outside the courtyards and pad escapes no change to or from
            # In9/B: a hop end there stays in the reference group of the stub
            if fl & {6, 7}:
                ban |= set(range(6))
            else:
                ban |= {6, 7}
        if ban:
            attach[(cy, cx)] = frozenset(ban)
    print("gg masks: %d cells in reach of a GND via, %d fan-out vias with a banned end group"
          % (int(ok.sum()), len(attach)), flush=True)
    board._gg_cache = (n_via, ok, attach)
    return ok, attach


def si_masks(b):
    """(band9, via9, field): the In9/B keep-out band at the VPP/VTT boundary,
    the cells where a via may change to or from In9/B (register and DRAM
    courtyards plus the escape of B.Cu pads), and the BGA field boxes."""
    inside = vtt_region_mask(b)
    off = disk(BAND9 / GRID)
    band = (~erode(~inside, off)) & ~erode(inside, off) if inside.any() else np.zeros((NY, NX), bool)
    boxes = courtyard_boxes(b)
    via9 = _box_mask(boxes)
    ys = (np.arange(NY) * GRID + OY)[:, None]
    xs = (np.arange(NX) * GRID + OX)[None, :]
    for fp in b.Footprints():
        ref = fp.GetReference()
        if ref == "U1" or (ref.startswith("U") and ref[1:].isdigit() and 16 <= int(ref[1:]) <= 51):
            continue
        for pad in fp.Pads():
            if not pad.IsOnLayer(P.B_Cu) or pad.IsOnLayer(P.F_Cu):
                continue
            bb = pad.GetBoundingBox()
            cx, cy = bb.GetCenter().x / 1e6, bb.GetCenter().y / 1e6
            if ref == "J1":
                r = ESC_J1
                via9 |= (abs(xs - cx) <= r) & (ys <= cy) & (ys >= cy - r)
            else:
                via9 |= (xs - cx) ** 2 + (ys - cy) ** 2 <= ESC_PASSIVE ** 2
    field = _box_mask(boxes, 1.0)
    return band, via9, field


def ref_void_masks(path):
    """Per LAYERS entry: cells where the reference plane has no copper in the
    fill of the board at `path` (static voids: edges, fan-out antipads)."""
    from PIL import Image, ImageDraw
    fb = P.LoadBoard(path)
    P.ZONE_FILLER(fb).Fill(fb.Zones())
    lid = {1: P.In1_Cu, 3: P.In3_Cu, 5: P.In5_Cu, 8: P.In8_Cu, 10: P.In10_Cu, 12: P.In12_Cu}
    cover = {}
    for k, lay in lid.items():
        img = Image.new("L", (NX, NY), 0)
        dr = ImageDraw.Draw(img)
        for z in fb.Zones():
            if z.GetIsRuleArea() or not z.IsOnLayer(lay):
                continue
            ps = z.GetFilledPolysList(lay)
            for i in range(ps.OutlineCount()):
                dr.polygon([((p.x / 1e6 - OX) / GRID, (p.y / 1e6 - OY) / GRID)
                            for p in ps.COutline(i).CPoints()], fill=255)
                for h in range(ps.HoleCount(i)):
                    dr.polygon([((p.x / 1e6 - OX) / GRID, (p.y / 1e6 - OY) / GRID)
                                for p in ps.CHole(i, h).CPoints()], fill=0)
        cover[k] = np.array(img) > 0
    return [~cover[REF_OF[li]] for li in range(len(LAYERS))]


def fill_edge_blocks(void_masks, reach=0.37, close_mm=1.0):
    """Per LAYERS entry: cells a track centre may not use because it would sit
    closer than 0.3 mm (plus half a track and slack) to the outline of its
    reference plane fill. The fill is closed over voids narrower than close_mm
    (via antipads), the same way si_audit check 8 measures it, so what stays
    blocked is the card edge strip and the wide voids."""
    h = int(round(close_mm / GRID / 2))
    def shifts(m, op):
        out = m.copy()
        for ax in (0, 1):
            acc = out.copy()
            for d in range(1, h + 1):
                for sg in (1, -1):
                    sh = np.roll(out, sg * d, axis=ax)
                    acc = (acc | sh) if op == "max" else (acc & sh)
            out = acc
        return out
    cache = {}
    blocks = []
    for li in range(len(LAYERS)):
        k = REF_OF[li]
        if li in (0, 7):
            blocks.append(np.zeros((NY, NX), dtype=bool))
            continue
        if k not in cache:
            cover = ~void_masks[li]
            closed = shifts(shifts(cover, "max"), "min")
            cache[k] = ~erode(closed, disk(reach / GRID))
        blocks.append(cache[k])
    return blocks


class Router:
    """A* segment router over the six inner signal layers.

    Foreign copper (pads, fan-out dog-bones, existing vias, board edge) is
    pre-rasterised per layer into keep-out masks. A segment may change layer
    only through a new via, which must clear every layer at its site. Copper
    already routed for the same net is blocked too, except within the endpoint
    radius, so chain segments never T-branch onto each other; reference nets
    in RELAX_NETS lift that rule for their own copper."""

    def __init__(self, board, fanout):
        self.b = board.b
        self.board = board
        self.fanout = fanout                 # (ref, ball) -> (x, y) mm
        self.edge = edge_free(board)
        # edge keep-out blocks track centres on every layer
        self.blocked = [board.occ[li] | ~self.edge for li in range(len(LAYERS))]
        # a new via needs the same margin on all eight signal layers
        self.via_block = [self.blocked[li] for li in range(len(LAYERS))]
        self.routes = []                     # (layer, [(x_cell, y_cell),...], net)
        self.vias = []                       # ((x_cell, y_cell), net)
        self.commit_log = []                 # (net, path) in commit order, for rip-up
        self.own = [np.zeros((NY, NX), dtype=bool) for _ in LAYERS]
        # Combined keep-out for the via clearance test: a new via is allowed at
        # a cell only when no signal layer carries foreign or own copper within
        # the wider via disc (VIA_D/2 + clearance + item half width). OR-ing the
        # per-layer masks once lets the A* test a cell with two array lookups
        # instead of one per layer per candidate. via_any is the static foreign
        # keep-out (Board.via_keep); own_any is the router's own copper at the
        # same wider radius, kept in step with stamp().
        self.via_any = np.zeros((NY, NX), dtype=bool)
        for li in range(len(LAYERS)):
            self.via_any |= board.via_keep[li]
        # no via in the VTT link copper of In10 (a drill cuts the narrow
        # rail): the end strips stay open, the terminations need them
        self.via_any |= vtt_link_mask(board.b)
        # a via centre keeps the edge rule plus its own radius (and one grid
        # step of slack) from the card outline, notch arcs included
        self.via_any |= ~edge_free(board, EDGE_CLR + VIA_D / 2 + GRID)
        self.own_any = np.zeros((NY, NX), dtype=bool)
        # In9/B: keep-out band at every VPP/VTT boundary of In10 (no track may
        # cross it), and the only places where a via may change to or from them
        self.band9, self.via9, self.field = si_masks(board.b)
        self.gg_ok, self.gg_attach = gg_masks(board, self.via9)
        # outer signal copper keeps 0.5 mm (plus half a track and slack) from the card edge,
        # except at the J1 fingers and their exits (si_audit check 8b)
        wide = edge_free(board, EDGE_OUT)
        jy = [pad.GetPosition().y / 1e6 for fp in board.b.Footprints() if fp.GetReference() == "J1"
              for pad in fp.Pads()]
        jx = [pad.GetPosition().x / 1e6 for fp in board.b.Footprints() if fp.GetReference() == "J1"
              for pad in fp.Pads()]
        ysg = (np.arange(NY) * GRID + OY)[:, None]
        xsg = (np.arange(NX) * GRID + OX)[None, :]
        fz = (ysg >= min(jy) - 1.0) & (xsg >= min(jx) - 1.5) & (xsg <= max(jx) + 1.5)
        for li in (0, 7):
            self.blocked[li] = self.blocked[li] | (~wide & ~fz)
        for li in (6, 7):
            self.blocked[li] = self.blocked[li] | self.band9
        # inner signal layers: track centres stay EDGE_IN (0.35 mm) from the
        # card edge - the 0.25 copper rule plus the widest track half
        # (TW_CLK/2 = 0.0635) plus slack; run 1 kept centres at 0.25 and the
        # 0.127 clock copper landed 0.1865 from the edge (DQ7_2/SA2 at the
        # right notch). Inner copper also stays reach=0.37 clear of the plane
        # fill outline near the edge: the live DRU trims every pour 0.5 mm
        # from the milled edge, and a centre over the trim void would fail
        # check 1 (bevel void runs) or check 8a. Only the strip within
        # EDGE_STRIP_MM of the outline is blocked, so the wide inner voids
        # (the In10 VTT cutouts) stay open for short crossings - plane_repair
        # handles those; the J1 escape band stays open as on the outer layers.
        inner_free = edge_free(board, EDGE_IN)
        for li in range(1, len(LAYERS) - 1):
            self.blocked[li] = self.blocked[li] | ~inner_free
        if VOID_MASKS is not None:
            strips = fill_edge_blocks(VOID_MASKS, reach=0.37, close_mm=1.0)
            near = ~edge_free(board, EDGE_STRIP_MM)
            for li in range(1, len(LAYERS) - 1):
                self.blocked[li] = self.blocked[li] | (strips[li] & near & ~fz)

        # Clock variant of the obstacle grid (Option 1). occ_clk carries the same
        # tracks/pads/edge as occ but every existing-via disc at the 0.3385 mm
        # clock value, so blocked_clk = blocked | occ_clk adds exactly the extra
        # clock barrel rings (occ_clk >= occ, blocked >= occ). The A* uses
        # blocked_clk for the 8 CLOCK_NETS and blocked for everything else, in
        # the primary negotiation and in every repair / pair_leg_reroute stage,
        # so a clock hop can never be routed 0.0135 mm short of a signal barrel.
        self.blocked_clk = [self.blocked[li] | board.occ_clk[li]
                            for li in range(len(LAYERS))]

        # exact-geometry copper index for the emit-time clearance check
        self.copper = CopperIndex()
        self._index_board(board)

    def _index_board(self, board):
        """Rasterise every board item into the copper index: tracks, via
        barrels on all signal layers, and pads as their rectangle edges."""
        for t in board.b.Tracks():
            if t.Type() == P.PCB_VIA_T:
                p = (t.GetStart().x / 1e6, t.GetStart().y / 1e6)
                self.copper.add_via(0, p, t.GetNetCode(),
                                    t.GetWidth(P.F_Cu) / 1e6, t.GetDrillValue() / 1e6)
            elif t.GetLayer() in LAYERS:
                a = (t.GetStart().x / 1e6, t.GetStart().y / 1e6)
                b = (t.GetEnd().x / 1e6, t.GetEnd().y / 1e6)
                self.copper.add_seg(LAYERS.index(t.GetLayer()), a, b,
                                    t.GetWidth() / 1e6 / 2, t.GetNetCode(), 0)
        for fp in board.b.Footprints():
            for pad in fp.Pads():
                li = next((i for i in range(len(LAYERS)) if pad.IsOnLayer(LAYERS[i])), None)
                if li is None:
                    continue
                # exact pad rectangle for the check, rotation included; a
                # round pad comes back square and covers the circle
                bb = pad.GetBoundingBox()
                self.copper.add_pad(li, bb.GetCenter().x / 1e6,
                                    bb.GetCenter().y / 1e6,
                                    bb.GetWidth() / 1e6 / 2,
                                    bb.GetHeight() / 1e6 / 2,
                                    pad.GetNetCode())

    def netcode(self, name):
        return self.board.nets[name].GetNetCode()

    def _endpoint_cells(self, pt_mm):
        return mm2c(pt_mm[0]), mm2c(pt_mm[1])

    def route_segment(self, net, a_mm, b_mm, radius=0.45, layers=INNER,
                      relax=False, pad_x=6.0, pad_y=4.0, max_expand=None,
                      start_layer=None, end_layer=None,
                      radius_a=None, radius_b=None, allow=None):
        """One net segment from a to b (board mm). Returns the path as a list
        of (layer_index, x_cell, y_cell) or None when no path exists.
        `layers` restricts the search to a subset of LAYERS; the SPD bus runs
        straight on F.Cu because the EEPROM pads carry no fan-out vias.
        `relax` lets the segment cross copper the router already placed for
        the same net: reference nets such as VREFCA are not fly-by timing
        critical, so T branches onto their own earlier segments are fine and
        a long chain cannot box itself in. Foreign copper still blocks.
        `pad_x`/`pad_y` set the search-box padding around the endpoints; the
        retry pass widens them so a long run can detour around a full package
        field. `max_expand` caps the A* pop count so a hopeless segment in a
        congested box cannot spin for minutes. `start_layer`/`end_layer` pin
        the segment to one signal layer at that endpoint (an edge connector
        finger pad lives on F.Cu or B.Cu and has no via of its own).
        `radius_a`/`radius_b` override the endpoint release disc per end; a
        finger pad needs the wider RELEASE_PAD disc to climb out of its own
        keep-out box."""
        lset = list(layers)
        ax, ay = self._endpoint_cells(a_mm)
        bx, by = self._endpoint_cells(b_mm)
        rad_a = int(math.ceil((radius if radius_a is None else radius_a) / GRID))
        rad_b = int(math.ceil((radius if radius_b is None else radius_b) / GRID))
        band_y = mm2c(OY + VIA_BAND_Y)      # card-local line, board-mm grid
        # bounding box of the search, padded so detours around obstacles fit
        x0 = max(0, min(ax, bx) - int(pad_x / GRID))
        x1 = min(NX - 1, max(ax, bx) + int(pad_x / GRID))
        y0 = max(0, min(ay, by) - int(pad_y / GRID))
        y1 = min(NY - 1, max(ay, by) + int(pad_y / GRID))
        h, w = y1 - y0 + 1, x1 - x0 + 1
        code = self.netcode(net)
        # clock pairs route at TW_CLK (0.127) and need the 0.3385 mm barrel
        # keep-out; every other net routes at TW (0.10) with the 0.325 mm value
        blk = self.blocked_clk if net in CLOCK_NETS else self.blocked
        # free cells inside the search box only: no foreign copper, inside
        # the edge margin, and not own copper (own copper of this net is
        # passable when relax). The endpoint release opens a disc around each
        # endpoint so the segment can land on its fan-out via or pad, but it
        # must not open a *different* net's copper: in a dense fan-out field
        # that disc would otherwise reach neighbouring vias and let the track
        # short them. Cells carrying another net's code stay blocked.
        free = []
        for li in lset:
            noc = self.board.net_of[li][y0:y1 + 1, x0:x1 + 1]
            own = self.own[li][y0:y1 + 1, x0:x1 + 1]
            if relax:
                own = own & (noc != code)
            othernet = (noc != 0) & (noc != code)
            fr = ~(blk[li][y0:y1 + 1, x0:x1 + 1] | own)
            # the clearance halo applies to pad endpoints only (explicit
            # release radius): around a fan-out via in a BGA field it would
            # close every escape the exact check accepts
            for (ex, ey, rr, hl) in ((ax, ay, rad_a, RELEASE_HALO if radius_a is not None else 0),
                                     (bx, by, rad_b, RELEASE_HALO if radius_b is not None else 0)):
                fr |= release_mask(noc, code, ey - y0, ex - x0, rr, hl)
            if allow is not None:
                fr &= allow[li][y0:y1 + 1, x0:x1 + 1]
            free.append(fr)
        INF = float("inf")
        g = np.full((len(lset), h, w), INF)
        came = {}
        heap = []
        ban_a = self.gg_attach.get((ay, ax), ())
        ban_b = self.gg_attach.get((by, bx), ())
        gg_pen = VIA_COST if (GG_ON and GG_PEN > 0) else 0.0
        for k in range(len(lset)):
            if start_layer is not None and lset[k] != start_layer:
                continue
            if free[k][ay - y0, ax - x0]:
                g0 = gg_pen if lset[k] in ban_a else 0.0
                g[k, ay - y0, ax - x0] = g0
                heapq.heappush(heap, (g0 + GRID * (abs(ay - by) + abs(ax - bx)), k, ay, ax))
        found = None
        closed = set()
        n_exp = 0
        while heap:
            if max_expand is not None and n_exp >= max_expand:
                break
            n_exp += 1
            f, k, y, x = heapq.heappop(heap)
            key = (k, y, x)
            if key in closed:
                continue
            closed.add(key)
            if (y, x) == (by, bx) and (end_layer is None or lset[k] == end_layer):
                found = key
                break
            for dy, dx in MOVES:
                ny, nx = y + dy, x + dx
                if not (y0 <= ny <= y1 and x0 <= nx <= x1):
                    continue
                if not free[k][ny - y0, nx - x0]:
                    continue
                diag = dx != 0 and dy != 0
                step = (math.sqrt(2.0) if diag else 1.0) * GRID \
                    * DIRCOST[lset[k]][2 if diag else (1 if dy else 0)]
                ng = g[k, y - y0, x - x0] + step
                if ban_b and (ny, nx) == (by, bx) and lset[k] in ban_b:
                    ng += gg_pen
                if ng < g[k, ny - y0, nx - x0] - 1e-9:
                    g[k, ny - y0, nx - x0] = ng
                    came[(k, ny, nx)] = (k, y, x)
                    heapq.heappush(heap, (ng + GRID * (abs(ny - by) + abs(nx - bx)), k, ny, nx))
            # layer change through a new via: the site must clear every layer,
            # including copper the router itself already placed. The combined
            # keep-out masks make this one test per cell instead of one per
            # layer per candidate layer. No via inside the contact band: the
            # rule area over the gold fingers forbids them.
            if y >= band_y:
                continue
            if not (self.via_any[y, x] or self.own_any[y, x]):
                base0 = g[k, y - y0, x - x0] + VIA_COST
                for k2 in range(len(lset)):
                    if k2 == k:
                        continue
                    if (lset[k] >= 6 or lset[k2] >= 6) and not self.via9[y, x]:
                        continue
                    base = base0
                    if gg_pen and not self.gg_ok[y, x] and (
                            (lset[k] in GG_A and lset[k2] in GG_B) or (lset[k] in GG_B and lset[k2] in GG_A)):
                        base += gg_pen
                    if ban_b and (y, x) == (by, bx) and lset[k2] in ban_b:
                        base += gg_pen
                    if base < g[k2, y - y0, x - x0] - 1e-9:
                        g[k2, y - y0, x - x0] = base
                        came[(k2, y, x)] = ("via", k2, k, y, x)
                        heapq.heappush(heap, (base + GRID * (abs(y - by) + abs(x - bx)), k2, y, x))
        if found is None:
            return None
        # walk back to the start, collecting cells per layer
        path = []
        node = found
        while node is not None:
            if isinstance(node[0], str):        # via hop marker
                _, _k_new, k_old, py, px = node
                path.append((lset[k_old], py, px))
                node = came.get((k_old, py, px))
                continue
            k, y, x = node
            path.append((lset[k], y, x))
            node = came.get(node)
            if node is None and (y, x) != (ay, ax):
                return None
        path.reverse()
        return path

    def stamp(self, path, net):
        """Mark the cells of a routed segment as own copper, inflated by the
        keep-out ring, so later segments of other nets keep clearance and
        segments of the same net cannot T-branch onto it (except inside the
        endpoint radius, where the connection is meant). A layer change in the
        path is a through via: its barrel is copper on every signal layer, so
        the via keep-out is stamped on all of them."""
        code = self.netcode(net)
        # the ring follows the routed width of the net: the clock pairs carry
        # TW_CLK, so their copper is wider than the default TW and the stamp
        # must model the real half width (run 1 stamped 0.10 while emit wrote
        # 0.127, leaving every clock hop 0.0135 mm short of the rules)
        w = tw_of(net)
        # 0.2 mm centre distance to any later track of another net: copper
        # clearance 0.1 plus both track half widths, plus the stamp slack
        cells = disk((INFL + w / 2 + STAMP) / GRID)
        # the same track copper as a new via disc sees it: via radius + clearance
        # + track half width, wider than the track-vs-track ring above
        vcells_t = disk((VIA_D / 2 + CLR + w / 2 + STAMP) / GRID)
        for li, y, x in path:
            for dy, dx in cells:
                yy, xx = y + dy, x + dx
                if 0 <= yy < NY and 0 <= xx < NX:
                    self.own[li][yy, xx] = True
                    self.board.net_of[li][yy, xx] = code
            for dy, dx in vcells_t:
                yy, xx = y + dy, x + dx
                if 0 <= yy < NY and 0 <= xx < NX:
                    self.own_any[yy, xx] = True
        # a layer change is a through via: barrel copper on every signal layer
        via_cells = disk((INFL + VIA_D / 2 + STAMP) / GRID)
        vcells_v = disk((VIA_D / 2 + CLR + VIA_D / 2 + STAMP) / GRID)
        for i in range(1, len(path)):
            if path[i][0] != path[i - 1][0]:
                _li, y, x = path[i]
                for dy, dx in via_cells:
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < NY and 0 <= xx < NX:
                        for l2 in range(len(LAYERS)):
                            self.own[l2][yy, xx] = True
                            self.board.net_of[l2][yy, xx] = code
                for dy, dx in vcells_v:
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < NY and 0 <= xx < NX:
                        self.own_any[yy, xx] = True

    def simplify(self, path):
        """Drop collinear cells, keep corners and layer changes."""
        out = [path[0]]
        for i in range(1, len(path) - 1):
            pl, py, px = path[i - 1]
            cl, cy, cx = path[i]
            nl, ny, nx = path[i + 1]
            if (cl, cy, cx) != (nl, ny, nx):
                out.append(path[i])          # layer change: keep
            elif (cy - py, cx - px) != (ny - cy, nx - cx):
                out.append(path[i])          # corner: keep
        out.append(path[-1])
        return out

    def commit(self, net, path):
        """Turn a cell path into tracks and vias on the board and stamp own
        copper. Layer changes become new through vias at the change cell."""
        pts = [(c2mm(x), c2mm(y)) for _l, y, x in path]
        layers = [LAYERS[li] for li, _y, _x in path]
        run = [pts[0]]
        run_layer = layers[0]
        for i in range(1, len(path)):
            if layers[i] != layers[i - 1]:
                if len(run) >= 2:
                    self.routes.append((run_layer, self.simplify_pts(run), net))
                self.vias.append((path[i][1], path[i][2], net))
                run = [pts[i]]
                run_layer = layers[i]
            else:
                run.append(pts[i])
        if len(run) >= 2:
            self.routes.append((run_layer, self.simplify_pts(run), net))

    def commit_checked(self, net, path, seg_idx=None):
        """Verify a cell path against the exact copper index, then commit,
        stamp, and index it. Returns (ok, worst_margin, worst_item). A path
        that fails the check is not committed, so the emitted board cannot
        carry a clearance or shorting violation even where the rasterised
        keep-out masks leak under congestion."""
        code = self.netcode(net)
        pts = [(c2mm(x), c2mm(y)) for _l, y, x in path]
        layers = [LAYERS[li] for li, _y, _x in path]
        runs = []
        run = [pts[0]]
        run_layer = layers[0]
        via_cells = []
        for i in range(1, len(path)):
            if layers[i] != layers[i - 1]:
                if len(run) >= 2:
                    runs.append((run_layer, self.simplify_pts(run)))
                via_cells.append((path[i][1], path[i][2]))
                run = [pts[i]]
                run_layer = layers[i]
            else:
                run.append(pts[i])
        if len(run) >= 2:
            runs.append((run_layer, self.simplify_pts(run)))
        worst = (1e9, None)
        # the committing net's own routed width: the clock pairs carry TW_CLK,
        # so verifying them at TW would under-rate their half width by 0.0135
        # and let a too-close clock through to the emit-time (drc_gate) check
        w_own = tw_of(net)
        for li_l, rp in runs:
            m, it = self.copper.verify(LAYERS.index(li_l), rp, code, w_own)
            if m < worst[0]:
                worst = (m, it)
        for yc, xc in via_cells:
            p = (c2mm(xc), c2mm(yc))
            for li in range(len(LAYERS)):
                m, it = self.copper.verify(li, [p, p], code, VIA_D)
                if m < worst[0]:
                    worst = (m, it)
        # vias of one net are blind to verify(): keep their holes apart too
        for yc, xc in via_cells:
            vx, vy = c2mm(xc), c2mm(yc)
            for (y2, x2, n2) in self.vias:
                d = math.hypot(c2mm(x2) - vx, c2mm(y2) - vy)
                lim = VIA_SPACE_SAME if n2 == net else VIA_SPACE_OTHER
                if d < lim - CHECK_EPS:
                    return False, -1.0, "via spacing %s d=%.4f" % (n2, d)
        # CHECK_EPS is far below KiCad's 1 nm resolution, so it only absorbs
        # float noise on a track that lands exactly on the clearance boundary
        # (true gap 0.10 mm, which KiCad passes); a genuine shortfall of a
        # nanometre or more is still rejected.
        if worst[0] < -CHECK_EPS:
            return False, worst[0], worst[1]
        self.commit(net, path)
        self.stamp(path, net)
        for li_l, rp in runs:
            self.copper.add_run(LAYERS.index(li_l), rp, code, tw_of(net))
        for yc, xc in via_cells:
            self.copper.add_via(0, (c2mm(xc), c2mm(yc)), code)
        self.commit_log.append((net, path, seg_idx))
        return True, worst[0], worst[1]

    def commit_unchecked(self, net, path, seg_idx=None):
        """Commit a previously verified path without re-checking: used to replay
        kept segments into a rebuilt router during a rip-up round."""
        code = self.netcode(net)
        pts = [(c2mm(x), c2mm(y)) for _l, y, x in path]
        layers = [LAYERS[li] for li, _y, _x in path]
        runs = []
        run = [pts[0]]
        run_layer = layers[0]
        via_cells = []
        for i in range(1, len(path)):
            if layers[i] != layers[i - 1]:
                if len(run) >= 2:
                    runs.append((run_layer, self.simplify_pts(run)))
                via_cells.append((path[i][1], path[i][2]))
                run = [pts[i]]
                run_layer = layers[i]
            else:
                run.append(pts[i])
        if len(run) >= 2:
            runs.append((run_layer, self.simplify_pts(run)))
        self.commit(net, path)
        self.stamp(path, net)
        for li_l, rp in runs:
            self.copper.add_run(LAYERS.index(li_l), rp, code, tw_of(net))
        for yc, xc in via_cells:
            self.copper.add_via(0, (c2mm(xc), c2mm(yc)), code)
        self.commit_log.append((net, path, seg_idx))

    @staticmethod
    def simplify_pts(pts):
        """Merge collinear runs. The deltas are compared after rounding to
        1 nm: c2mm(i) = OX + i * GRID leaves last-bit float noise in the mm
        coordinates, so exact tuple comparison sees every collinear cell as a
        corner and no run ever merges. True steps are multiples of the 0.05 mm
        grid (or sqrt(2) times it for diagonals), far above the noise."""
        out = [pts[0]]
        for i in range(1, len(pts) - 1):
            (x0, y0), (x1, y1), (x2, y2) = pts[i - 1], pts[i], pts[i + 1]
            d1 = (round(x1 - x0, 6), round(y1 - y0, 6))
            d2 = (round(x2 - x1, 6), round(y2 - y1, 6))
            if d1 != d2:
                out.append(pts[i])
        out.append(pts[-1])
        return out


# ---------------------------------------------------------------- net plan

POWER_SKIP = {"GND", "VDD", "VPP", "VTT"}   # planes carry these
# reference nets are not fly-by timing critical: their chains may cross their
# own earlier copper instead of snaking around it
RELAX_NETS = {"QVREFCA", "VREFCA"}
SINGLE_REF_SKIP = True                          # nets on one part need no track
CLOCK_NETS = {f"Y{k}_{s}" for k in range(4) for s in "PN"}
CHAIN_NETS = set(D.CA_FLYBY) | CLOCK_NETS       # fly-by chains, protected from rip-up


def tw_of(net):
    """Routed track width of a net: the clock pairs carry TW_CLK (project.DDR_CLK
    0.127 mm), everything else the default TW. The fan-out and the J1 escapes
    keep TW: a width step there is legal copper and keeps the 0.8 mm staggered
    fan-out sites as placed."""
    return TW_CLK if net in CLOCK_NETS else TW
PASSIVE_RELEASE = 0.9                           # endpoint release radius, 0402 pad
SPD_NETS = {"SA0", "SA1", "SA2", "SCL", "SDA", "VDDSPD"}


def net_order(net, pins):
    """Chain order for a data net: the edge connector first (the controller
    side source), then the DRAMs, package rank 0 before rank 1; one endpoint
    per part."""
    by_ref = {}
    for ref, pin in pins:
        by_ref.setdefault(ref, (ref, pin))
    refs = [r for r in by_ref if r not in ("J1", "U1")]
    refs.sort(key=lambda r: (D.rank_of(r) if r in D.DRAMS else 0, r))
    head = [r for r in ("J1", "U1") if r in by_ref]
    return [by_ref[r] for r in head + refs]


def pad_sites(b):
    """Pad centres of every part that has no fan-out site (the edge connector
    J1, the 0402 passives, the SPD EEPROM): (ref, pin) -> (x, y, layer index)
    in board mm. The layer is the copper the SMD pad lives on."""
    out = {}
    for fp in b.Footprints():
        ref = fp.GetReference()
        if ref == "U1" or ref in D.DRAMS:
            continue
        for pad in fp.Pads():
            li = next((i for i in range(len(LAYERS)) if pad.IsOnLayer(LAYERS[i])), None)
            if li is None:
                continue
            p = pad.GetPosition()
            out[(ref, pad.GetPadName())] = (p.x / 1e6, p.y / 1e6, li)
    return out


def j1_pad_sites(board):
    """Pad centres of the edge connector: pin number -> (x, y, layer index),
    in board mm. Front fingers (1-144) live on F.Cu, back fingers (145-288)
    on B.Cu, pin 145 directly behind pin 1."""
    return {pin: v for (ref, pin), v in pad_sites(board.b).items() if ref == "J1"}


# J1 signal finger escapes (RDIMM_J1_ESC=1): every signal finger gets a fixed
# track out of the contact band and a through via on one of two rows above it,
# and its chains end on that via (any layer) instead of on the finger pad. The
# finger exits stop competing for the outer layers over the band.
J1_ESC = os.environ.get("RDIMM_J1_ESC", "0") == "1"
J1_ESC_DY = 0.45         # mm, second via row above the landing row
J1_ESC_SITES = {}        # ("J1", pin) -> (x, y) board mm of the escape via
ESC_VIA_CLR = 0.28       # mm, via centre to other copper edge (hole clearance 0.2 + drill/2 + slack)
ESC_TRK_CLR = 0.11       # mm, track edge to other copper edge


def _esc_pt_seg(p, a, c):
    dx, dy = c[0] - a[0], c[1] - a[1]
    ll = dx * dx + dy * dy
    t = 0.0 if ll == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / ll))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


def _esc_seg_seg(a, b, c, d):
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    d1, d2 = cross(c, d, a), cross(c, d, b)
    d3, d4 = cross(a, b, c), cross(a, b, d)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)):
        return 0.0
    return min(_esc_pt_seg(a, c, d), _esc_pt_seg(b, c, d), _esc_pt_seg(c, a, b), _esc_pt_seg(d, a, b))


def _esc_box_seg(bb, a, c):
    """Distance from segment a-c to an axis aligned box (x0, y0, x1, y1)."""
    x0, y0, x1, y1 = bb
    inside = lambda p: x0 <= p[0] <= x1 and y0 <= p[1] <= y1
    if inside(a) or inside(c):
        return 0.0
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return min(_esc_seg_seg(a, c, corners[k], corners[(k + 1) % 4]) for k in range(4))


def j1_signal_escapes(board):
    """Fixed escapes of the J1 signal fingers (see J1_ESC). The landing row of
    the plane fingers sits OY + VIA_BAND_Y - 0.35; a front signal finger takes
    the spot straight above it on that row when free, every other signal
    finger a spot half a pitch to the side on the row J1_ESC_DY higher, with
    a 45 degree jog just above the finger. Spots and tracks that do not clear
    the copper already on the board are skipped (that finger keeps its pad
    endpoint). Returns {("J1", pin): (x, y)}."""
    if not J1_ESC:
        return {}
    j1 = next(f for f in board.b.Footprints() if f.GetReference() == "J1")
    nets = D.net_pins()
    vy0 = OY + VIA_BAND_Y - 0.35
    vy1 = vy0 - J1_ESC_DY
    hw = TW / 2
    vr = VIA_D / 2
    vias, segs, boxes = [], [], []
    for t in board.b.Tracks():
        n = t.GetNetname()
        if t.Type() == P.PCB_VIA_T:
            vias.append((t.GetPosition().x / 1e6, t.GetPosition().y / 1e6, n))
        elif t.GetLayer() in LAYERS:
            segs.append((t.GetLayer(), (t.GetStart().x / 1e6, t.GetStart().y / 1e6),
                         (t.GetEnd().x / 1e6, t.GetEnd().y / 1e6), t.GetWidth() / 2e6, n))
    for fp in board.b.Footprints():
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            box = (bb.GetLeft() / 1e6, bb.GetTop() / 1e6, bb.GetRight() / 1e6, bb.GetBottom() / 1e6)
            lays = [l for l in LAYERS if pad.IsOnLayer(l)]
            boxes.append((box, lays, pad.GetNetname()))

    def via_ok(x, y, net):
        for vx, vy, vn in vias:
            d = math.hypot(vx - x, vy - y)
            if d < (VIA_SPACE_SAME if vn == net else VIA_SPACE_OTHER) + 0.02:
                return False
        for lay, a, c, w, n in segs:
            if n != net and _esc_pt_seg((x, y), a, c) - w < ESC_VIA_CLR:
                return False
        for box, lays, n in boxes:
            if n != net and lays and _esc_box_seg(box, (x, y), (x, y)) < ESC_VIA_CLR:
                return False
        return True

    def track_ok(lay, pts, net, own_pad):
        for a, c in zip(pts, pts[1:]):
            for vx, vy, vn in vias:
                if vn != net and _esc_pt_seg((vx, vy), a, c) - hw < ESC_VIA_CLR:
                    return False
            for l2, p, q, w, n in segs:
                if l2 == lay and n != net and _esc_seg_seg(a, c, p, q) - hw - w < ESC_TRK_CLR:
                    return False
            for box, lays, n in boxes:
                if lay in lays and n != net and box is not own_pad and _esc_box_seg(box, a, c) - hw < ESC_TRK_CLR:
                    return False
        return True

    fingers = []
    for pad in j1.Pads():
        net = pad.GetNetname()
        if not net or net in POWER_SKIP or net.startswith("unconnected"):
            continue
        refs = {r for r, _ in nets.get(net, [])}
        if refs <= {"J1"}:
            continue
        lay = P.F_Cu if pad.IsOnLayer(P.F_Cu) else P.B_Cu
        bb = pad.GetBoundingBox()
        box = (bb.GetLeft() / 1e6, bb.GetTop() / 1e6, bb.GetRight() / 1e6, bb.GetBottom() / 1e6)
        own = next(b_ for b_ in boxes if b_[0] == box and b_[2] == net)[0]
        fingers.append((0 if lay == P.F_Cu else 1, pad.GetPosition().x / 1e6, pad.GetPadName(),
                        pad.GetPosition().y / 1e6, box[1], lay, net, pad, own))
    fingers.sort(key=lambda f: (f[0], f[1]))
    out = {}
    half = 0.425
    for side, x, pin, yc, top, lay, net, pad, own in fingers:
        cands = []
        straight = ((x, vy0), [(x, yc), (x, vy0)])
        right = ((x + half, vy1), [(x, yc), (x, top), (x + half, top - half), (x + half, vy1)])
        left = ((x - half, vy1), [(x, yc), (x, top), (x - half, top - half), (x - half, vy1)])
        cands = [straight, right, left] if side == 0 else [right, left, straight]
        for (vx, vy), pts in cands:
            if not via_ok(vx, vy, net) or not track_ok(lay, pts, net, own):
                continue
            ni = board.nets[net]
            for a, c in zip(pts, pts[1:]):
                t = P.PCB_TRACK(board.b)
                t.SetStart(P.VECTOR2I(int(round(a[0] * 1e6)), int(round(a[1] * 1e6))))
                t.SetEnd(P.VECTOR2I(int(round(c[0] * 1e6)), int(round(c[1] * 1e6))))
                t.SetLayer(lay)
                t.SetWidth(int(round(TW * 1e6)))
                t.SetNet(ni)
                board.b.Add(t)
                segs.append((lay, a, c, hw, net))
            add_via(board.b, ni, (vx, vy))
            vias.append((vx, vy, net))
            out[("J1", pin)] = (vx, vy)
            break
    return out


def _endpoint(ref, pin, fanout, pads):
    """(x, y, layer, release) of one chain endpoint. A fan-out via site is
    reachable on any signal layer (layer None); a pad (finger, passive,
    EEPROM) is pinned to its copper with its own release radius. The CA
    terminations carry a dog-bone via on pad 1, so for them the fan-out via
    wins over the pad and the chain ends on a via reachable on any layer."""
    if ref.startswith("R") and (ref, pin) in fanout:
        vx, vy = fanout[(ref, pin)]
        return (vx, vy, None, None)
    if ref == "J1" and (ref, pin) in J1_ESC_SITES:
        vx, vy = J1_ESC_SITES[(ref, pin)]
        return (vx, vy, None, None)
    site = pads.get((ref, pin))
    if site is not None:
        return (site[0], site[1], site[2],
                RELEASE_PAD if ref == "J1" else PASSIVE_RELEASE)
    site = fanout.get((ref, pin))
    if site is None:
        return None
    return (site[0], site[1], None, None)


def plan_nets(fanout, pads):
    """(net, family, label, endpoints) for every chain the router handles,
    plus the list of nets that ended up without a plan. Families: CA (fly-by
    chains of the register driven nets, one per populated side, ending at the
    termination pad 1), CLK (the four clock pairs, P and N ending on pads 1
    and 2 of the clock termination), PULL (DRAM_ALERT_n pull-up stub), QVREF
    (register reference tree), ZQ, DATA (J1 to the two DRAM sites), HOST
    (J1 to U1), SPD (J1, U15 and U1 in the shorter chain order)."""
    nets = D.net_pins()
    out = []
    planned = set()
    bad = set()
    term = {t[1]: t[0] for t in D.TERMINATIONS}

    def add(net, fam, label, nodes):
        pts = [_endpoint(r, p, fanout, pads) for r, p in nodes]
        if any(q is None for q in pts) or len(pts) < 2:
            bad.add(net)
            return
        out.append((net, fam, label, pts, list(nodes)))
        planned.add(net)

    for net in D.CA_FLYBY:
        br = D.ca_branches(net)
        for side in ("L", "R"):
            if side not in br:
                continue
            nodes = list(br[side])
            if net in term:
                nodes.append((term[net], "1"))
            add(net, "CA", side, nodes)
        if net == "DRAM_ALERT_n":
            add(net, "PULL", "", [next(iter(br.values()))[0], (D.ALERT_PULLUP, "1")])
    for k in range(4):
        _side, cp, cn = D.clock_branches(k)
        tref = next(t[0] for t in D.CLOCK_TERMINATIONS if t[1] == k)
        add(f"Y{k}_P", "CLK", _side, cp + [(tref, "1")])
        add(f"Y{k}_N", "CLK", _side, cn + [(tref, "2")])
    for rr, chip in D.ZQ_RESISTORS:
        net = f"ZQ_{chip}"
        ball = next(p for r, p in nets[net] if r == chip)
        add(net, "ZQ", "", [(chip, ball), (rr, "1")])
    br = D.ca_branches("QVREFCA")
    for side in ("L", "R"):
        if side in br:
            add("QVREFCA", "QVREF", side, br[side])
    for ref, _v in D.QVREFCA_CAPS:
        add("QVREFCA", "QVREF", "cap", [br["L"][0], (ref, "1")])
    for net in sorted(nets):
        if net in POWER_SKIP or net in planned or net in bad or net == "QVREFCA":
            continue
        pins = nets[net]
        refs = {r for r, _ in pins}
        if net == "VREFCA":
            cap = next(p for p in pins if p[0].startswith("C"))
            add(net, "HOST", "", [("J1", next(p for r, p in pins if r == "J1")),
                                  next(p for p in pins if p[0] == "U1"), cap])
        elif net in SPD_NETS:
            # one chain through all three parts, in the order with the shorter
            # total length: the EEPROM pad is pinned to F.Cu, the route may
            # leave it through a via on any layer
            by = {r: (r, p) for r, p in pins}
            def _len(order):
                q = [_endpoint(r, p, fanout, pads) for r, p in order]
                if any(x is None for x in q):
                    return float("inf")
                return sum(math.hypot(q[k][0] - q[k + 1][0], q[k][1] - q[k + 1][1])
                           for k in range(len(q) - 1))
            orders = [[by[r] for r in o] for o in (("J1", "U15", "U1"), ("J1", "U1", "U15"))
                      if all(r in by for r in o)]
            add(net, "SPD", "", min(orders, key=_len) if orders else
                [p for p in net_order(net, pins) if p[0] in ("J1", "U1")])
            if net == "VDDSPD":
                # the VDDSPD decoupling caps join the tree as one chain each
                # from their anchor pad (gen_pcb places C66 at U15 pin 8 and
                # C67/C68 at U1 ball N12), the same pattern QVREFCA uses for
                # its caps; without this the caps stay unconnected (run 1)
                for i, (cref, _cv) in enumerate(D.VDDSPD_CAPS):
                    anchor = ("U15", "8") if i == 0 else ("U1", "N12")
                    if (_endpoint(*anchor, fanout, pads) is not None
                            and _endpoint(cref, "1", fanout, pads) is not None):
                        add(net, "SPD", "cap", [anchor, (cref, "1")])
        elif dq_lane(net) is not None and "J1" in refs:
            add(net, "DATA", "", net_order(net, pins))
        elif refs == {"J1", "U1"}:
            add(net, "HOST", "", net_order(net, pins))
    unplanned = sorted(n for n, p in nets.items()
                       if n not in POWER_SKIP and len(p) >= 2
                       and (n not in planned or n in bad))
    return out, unplanned


def plan_summary(chains, unplanned):
    fam = {}
    for net, f, label, pts, _nodes in chains:
        d = fam.setdefault(f, [0, 0, set()])
        d[0] += 1
        d[1] += len(pts)
        d[2].add(net)
    print("plan summary: %d chains" % len(chains))
    for f in ("CLK", "CA", "PULL", "QVREF", "ZQ", "DATA", "HOST", "SPD"):
        if f in fam:
            n, e, nn = fam[f]
            print("  %-5s %4d chains over %3d nets, %5d endpoints (%.1f per chain), "
                  "%d hops" % (f, n, len(nn), e, e / n, e - n))
    print("unplanned: %s" % (", ".join(unplanned) if unplanned else "none"))


# ---------------------------------------------------------------- output

VIA_D, VIA_DRILL = gen_pcb.VIA_D, gen_pcb.VIA_DRILL


def load_fanout(hw):
    """The fan-out via sites written by gen_pcb: "ref|ball" -> (x, y) in board
    mm. The registry stores card-local mm, so the board offset is added here;
    everything else in the router works in board mm."""
    import json
    with open(os.path.join(hw, "fanout.json")) as f:
        raw = json.load(f)
    return {tuple(k.split("|")): (v[0] + OX, v[1] + OY) for k, v in raw.items()}


def u15_pad_sites(board):
    """Pad centres of the SPD EEPROM, in board mm, by pad name."""
    out = {}
    for fp in board.b.Footprints():
        if fp.GetReference() != "U15":
            continue
        for pad in fp.Pads():
            p = pad.GetPosition()
            out[pad.GetPadName()] = (p.x / 1e6, p.y / 1e6)
    return out


def add_via(b, ni, p_mm):
    v = P.PCB_VIA(b)
    v.SetPosition(P.VECTOR2I(int(round(p_mm[0] * 1e6)), int(round(p_mm[1] * 1e6))))
    v.SetLayerPair(P.F_Cu, P.B_Cu)
    v.SetWidth(int(round(VIA_D * 1e6)))
    v.SetDrill(int(round(VIA_DRILL * 1e6)))
    v.SetNet(ni)
    b.Add(v)


def emit(board, router):
    """Write the routed tracks and new vias into the board as KiCad items."""
    b = board.b
    n_tracks = 0
    for layer, pts, net in router.routes:
        ni = board.nets[net]
        w = int(round(tw_of(net) * 1e6))
        for a, c in zip(pts, pts[1:]):
            t = P.PCB_TRACK(b)
            t.SetStart(P.VECTOR2I(int(round(a[0] * 1e6)), int(round(a[1] * 1e6))))
            t.SetEnd(P.VECTOR2I(int(round(c[0] * 1e6)), int(round(c[1] * 1e6))))
            t.SetLayer(layer)
            t.SetWidth(w)
            t.SetNet(ni)
            b.Add(t)
            n_tracks += 1
    n_vias = 0
    for y_cell, x_cell, net in router.vias:
        add_via(b, board.nets[net], (c2mm(x_cell), c2mm(y_cell)))
        n_vias += 1
    return n_tracks, n_vias


STRAIGHT_MAX_DEV = 1.0     # mm, how far a skipped corner may sit off the new segment
STRAIGHT_MAX_CAND = 60     # candidate corners tried per step, farthest first
STRAIGHT_NEAR = 0.15       # mm, a new segment closer than this to another same net
                           # segment (no shared end) must cross it at STRAIGHT_NEAR_ANGLE or more
STRAIGHT_NEAR_ANGLE = 30.0
STRAIGHT_MIN_ANGLE = 20.0  # degrees, smallest angle a new segment may make with any
                           # same net segment at its ends (smaller ones make copper slivers)
STRAIGHT_BS_TOL = 0.3      # mm, extra broadside overlap a straightened segment may
                           # take over the staircase corners it replaces


def _seg_dev(pts, i, j):
    """Largest distance of the corners pts[i+1..j-1] from the segment
    pts[i]-pts[j]: how far the straight jump strays from the staircase."""
    a, b = pts[i], pts[j]
    dx, dy = b[0] - a[0], b[1] - a[1]
    ll = dx * dx + dy * dy
    if ll == 0.0:
        return 0.0
    worst = 0.0
    for k in range(i + 1, j):
        p = pts[k]
        t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / ll
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        d = math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])
        if d > worst:
            worst = d
    return worst


def _seg_cells_free(blocked, a, b):
    """True when every keep-out cell the segment a-b crosses is free. The
    segment is sampled every GRID / 2 mm, half a cell, so no cell of the grid
    is missed; a sample outside the NY x NX grid is not free."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    steps = max(1, int(math.ceil(math.hypot(dx, dy) / (GRID / 2))))
    for s in range(steps + 1):
        t = s / steps
        cy = mm2c(a[1] + t * dy)
        cx = mm2c(a[0] + t * dx)
        if cy < 0 or cy >= NY or cx < 0 or cx >= NX:
            return False
        if blocked[cy, cx]:
            return False
    return True


def _angle_ok(dirs, p, q):
    """True when segment p -> q leaves p at STRAIGHT_MIN_ANGLE or more from
    every same net segment direction already ending at p (exact overlaps,
    angle near 0, are allowed: they add no new copper outline)."""
    a = math.atan2(q[1] - p[1], q[0] - p[0])
    for b in dirs.get((round(p[0], 4), round(p[1], 4)), ()):
        d = abs(math.degrees(a - b)) % 360.0
        d = min(d, 360.0 - d)
        if 0.05 < d < STRAIGHT_MIN_ANGLE:
            return False
    return True


def _seg_dist(a, b, c, d):
    """Distance between segments a-b and c-d (mm)."""
    return _seg_seg_dist(a, b, c, d)


def _near_ok(same, p, q):
    """True when segment p -> q keeps STRAIGHT_NEAR from every same net
    segment of `same` that does not share an end with it, unless it crosses
    that segment at STRAIGHT_NEAR_ANGLE or more: shallow near contacts of one
    net leave copper slivers in the outline."""
    a1 = math.atan2(q[1] - p[1], q[0] - p[0])
    x0, x1 = min(p[0], q[0]) - STRAIGHT_NEAR, max(p[0], q[0]) + STRAIGHT_NEAR
    y0, y1 = min(p[1], q[1]) - STRAIGHT_NEAR, max(p[1], q[1]) + STRAIGHT_NEAR
    kp = (round(p[0], 4), round(p[1], 4))
    kq = (round(q[0], 4), round(q[1], 4))
    for (c, d) in same:
        if max(c[0], d[0]) < x0 or min(c[0], d[0]) > x1 or max(c[1], d[1]) < y0 or min(c[1], d[1]) > y1:
            continue
        kc = (round(c[0], 4), round(c[1], 4))
        kd = (round(d[0], 4), round(d[1], 4))
        if kc in (kp, kq) or kd in (kp, kq) or kc == kd:
            continue
        if _seg_dist(p, q, c, d) >= STRAIGHT_NEAR:
            continue
        a2 = math.atan2(d[1] - c[1], d[0] - c[0])
        ang = abs(math.degrees(a1 - a2)) % 180.0
        ang = min(ang, 180.0 - ang)
        if ang < STRAIGHT_NEAR_ANGLE:
            # only a truly collinear overlap is harmless; a parallel segment a
            # fraction of a track width aside leaves a notch in the outline
            L = math.hypot(q[0] - p[0], q[1] - p[1])
            off = max(abs((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])) / L
                      for r in (c, d)) if L > 0 else 1.0
            if not (ang <= 0.05 and off < 1e-3):
                return False
    return True


def _straight_jump(pts, i, blocked, code, li, copper, dirs=None, same=None,
                   guard=None):
    """Farthest corner j > i the run may jump to from pts[i], or i + 1 when no
    jump is legal. The candidates are tried farthest first and at most
    STRAIGHT_MAX_CAND of them; the cheap tests (corner deviation, keep-out
    cells) run before the exact copper check, so the index is only asked about
    the candidates that can still win. When `guard` is given, a candidate is
    rejected when its broadside overlap against the other nets on the partner
    layer of the pair grows by more than STRAIGHT_BS_TOL mm over the overlap of
    the staircase corners pts[i..j] it replaces."""
    hi = len(pts) - 1
    tried = 0
    for j in range(hi, i + 1, -1):
        if _seg_dev(pts, i, j) > STRAIGHT_MAX_DEV:
            continue
        tried += 1
        if tried > STRAIGHT_MAX_CAND:
            break
        if dirs is not None and not (_angle_ok(dirs, pts[i], pts[j])
                                     and _angle_ok(dirs, pts[j], pts[i])):
            continue
        if same is not None and not _near_ok(same + list(zip(pts[j + 1:], pts[j + 2:])),
                                             pts[i], pts[j]):
            continue
        if not _seg_cells_free(blocked, pts[i], pts[j]):
            continue
        margin, _item = copper.verify(li, [pts[i], pts[j]], code, TW)
        if margin >= -CHECK_EPS:
            if guard is not None:
                if (guard.overlap(li, [pts[i], pts[j]], code)
                        - guard.overlap(li, pts[i:j + 1], code) > STRAIGHT_BS_TOL):
                    continue
            return j
    return i + 1


STRAIGHT_NETS = None       # set of nets to straighten, None = all (set in main)


def path_len_mm(path):
    """Track length of a cell path in mm (layer changes add nothing)."""
    return sum(math.hypot(path[k][1] - path[k - 1][1], path[k][2] - path[k - 1][2])
               for k in range(1, len(path))) * GRID


def path_near_ok(router, net, path):
    """True when the runs of a cell path keep clear of shallow or parallel
    offset contact with the copper of the same net already routed (the
    _near_ok rule of the straightening pass): the A* lets a net overlap its
    own copper, and two hops of one net a fraction of a track width apart
    leave a copper sliver."""
    pts = [(c2mm(x), c2mm(y)) for _l, y, x in path]
    runs, run, rl = [], [pts[0]], path[0][0]
    for k in range(1, len(path)):
        if path[k][0] != path[k - 1][0]:
            if len(run) >= 2:
                runs.append((rl, Router.simplify_pts(run)))
            run, rl = [pts[k]], path[k][0]
        else:
            run.append(pts[k])
    if len(run) >= 2:
        runs.append((rl, Router.simplify_pts(run)))
    for li, rp in runs:
        lay = LAYERS[li]
        same = [sg for (l2, p2, n2) in router.routes if l2 == lay and n2 == net
                for sg in zip(p2, p2[1:])]
        for a, b in zip(rp, rp[1:]):
            if a != b and not _near_ok(same, a, b):
                return False
    return True


def pair_leg_reroute(router, rebuild, segs, partner, open_idx, budget=PAIR_LEG_BUDGET_S):
    """Clock pair length repair, worst hop first, with a balanced budget per
    pair. For every clock hop whose P and N lengths differ by more than
    PAIR_FIX_TOL: a gap below PAIR_PAIR_DIRECT is closed by shortening the
    detoured leg alone (the cheap move that worked for every hop <= 4 mm in
    run 1); a larger gap rips up BOTH legs and re-negotiates them P-first, so
    the N leg follows the new P path through the hard pair corridor - one leg
    shortened alone cannot close a multi-mm gap (run 1: every hop >= 5 mm
    stayed open, Y2/Y3 ended at 24.41 mm). Each pair Y0..Y3 gets budget/4
    seconds so a pair with many moderate hops cannot exhaust the budget before
    the other pairs are tried. A new path is kept only when the P/N difference
    drops by PAIR_LEG_GAIN or more; otherwise the old paths go back, which
    always fits because nothing else changed. Returns the router to use from
    here on."""
    t0 = time.time()
    # fan-out dogbone length at each clock via (the generated board holds only
    # fan-out copper): the audit measures a hop up to the far DRAM ball, so
    # the far dogbone of each leg joins its length
    dog = {}
    for t in router.board.b.GetTracks():
        if t.Type() == P.PCB_VIA_T or t.GetNetname() not in CLOCK_NETS:
            continue
        L = t.GetLength() / 1e6
        for e in (t.GetStart(), t.GetEnd()):
            key = (t.GetNetname(), round(e.x / 1e6, 3), round(e.y / 1e6, 3))
            dog[key] = dog.get(key, 0.0) + L

    def far(k):
        s_ = segs[k]
        return dog.get((s_[0], round(s_[2][0], 3), round(s_[2][1], 3)), 0.0)

    path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}
    cand = []
    for i in range(len(segs)):
        if segs[i][0] not in CLOCK_NETS or not segs[i][0].endswith("_N"):
            continue
        pi = partner.get(i)
        if pi is None or i in open_idx or pi in open_idx or i not in path_of or pi not in path_of:
            continue
        d0 = path_len_mm(path_of[pi]) + far(pi) - path_len_mm(path_of[i]) - far(i)
        if abs(d0) > PAIR_FIX_TOL:
            cand.append((abs(d0), i, pi))
    cand.sort(reverse=True)
    n_ok = 0
    spent = {}                       # seconds used per clock pair
    pair_budget = budget / 4.0       # one balanced share for each of Y0..Y3
    for (_ad, i, pi) in cand:
        if time.time() - t0 > budget:
            print("pair leg: budget reached", flush=True)
            break
        pk = segs[i][0][:2]
        if spent.get(pk, 0.0) >= pair_budget:
            continue                 # this pair's share is used up
        path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}
        lp, ln = path_len_mm(path_of[pi]) + far(pi), path_len_mm(path_of[i]) + far(i)
        d0 = lp - ln
        if abs(d0) <= PAIR_FIX_TOL:
            continue
        done = False
        if abs(d0) < PAIR_PAIR_DIRECT:
            # small gap: shorten the detoured leg alone
            def excess(k, ln_):
                s = segs[k]
                return ln_ - math.hypot(s[1][0] - s[2][0], s[1][1] - s[2][1])
            legs = sorted(((excess(pi, lp), pi, i), (excess(i, ln), i, pi)), reverse=True)
            t_a = time.time()
            for (_ex, k, other) in legs:
                if done:
                    break
                want_shorter = (path_len_mm(path_of[k]) + far(k)
                                > path_len_mm(path_of[other]) + far(other))
                if not want_shorter:
                    continue        # only shortening a long leg can close the gap here
                rt = rebuild(router, {k})
                s = segs[k]
                p = rt.route_segment(s[0], (s[1][0], s[1][1]), (s[2][0], s[2][1]),
                                     layers=ALL_SIG, relax=True, pad_x=18.0, pad_y=14.0,
                                     max_expand=2000000, start_layer=s[3], end_layer=s[4],
                                     radius_a=s[5], radius_b=s[6])
                lo = path_len_mm(path_of[other]) + far(other)
                if p is not None:
                    d1 = abs(path_len_mm(p) + far(k) - lo)
                    gain = d1 <= abs(d0) - PAIR_LEG_GAIN or (d1 <= PAIR_FIX_TOL < abs(d0))
                    if gain and not path_near_ok(rt, s[0], p):
                        print("pair leg %s hop %d: rejected, same net near contact" % (s[0], k),
                              flush=True)
                        continue
                    if gain and rt.commit_checked(s[0], p, k)[0]:
                        router = rt
                        n_ok += 1
                        done = True
                        print("pair leg %s hop %d: %.2f -> %.2f mm" % (s[0], k, abs(d0), d1),
                              flush=True)
                        continue
                # nothing better: the rebuilt router is dropped, the old one stays
                print("pair leg %s hop %d: no gain (%s)" % (s[0], k,
                      "no path" if p is None else "%.2f mm" % abs(path_len_mm(p) + far(k) - lo)),
                      flush=True)
            spent[pk] = spent.get(pk, 0.0) + (time.time() - t_a)
        if done or abs(d0) < PAIR_PAIR_DIRECT:
            continue
        # large gap: both legs out, P first, N follows through the hard pair
        # corridor; the negotiated pair closes geometric gaps one leg cannot
        t_a = time.time()
        rt2 = rebuild(router, {pi, i})
        st2 = {"routed": 0, "open": 0, "rejected": 0}
        still = run_negotiation(rt2, segs, [pi, i], {pi: i, i: pi}, st2, t_a)
        spent[pk] = spent.get(pk, 0.0) + (time.time() - t_a)
        if still:
            print("pair leg %s hop %d (paired): open %s"
                  % (segs[i][0], i, ", ".join(segs[k][0] for k in sorted(still))), flush=True)
            continue
        po = {bi: bp for (_bn, bp, bi) in rt2.commit_log if bi is not None}
        if pi not in po or i not in po:
            print("pair leg %s hop %d (paired): hop missing" % (segs[i][0], i), flush=True)
            continue
        d1 = abs(path_len_mm(po[pi]) + far(pi) - path_len_mm(po[i]) - far(i))
        gain = d1 <= abs(d0) - PAIR_LEG_GAIN or d1 <= PAIR_FIX_TOL
        if gain:
            router = rt2
            n_ok += 1
            print("pair leg %s/%s hop %d (paired): %.2f -> %.2f mm"
                  % (segs[i][0], segs[pi][0], i, abs(d0), d1), flush=True)
        else:
            print("pair leg %s hop %d (paired): no gain (%.2f mm)" % (segs[i][0], i, d1),
                  flush=True)
    print("pair leg: %d of %d hops improved, %.0fs" % (n_ok, len(cand), time.time() - t0),
          flush=True)
    return router


GG_A, GG_B = {0, 1}, {4, 5}     # signal layers over In1 GND / over In7 GND
RP_BATCH = 40                   # hops ripped per rebuild in return_path_reroute
RP_SEP = 3.0                    # mm, minimum bbox gap between hops of one batch
RP_BUDGET_S = 1500
RP_NEAR = 1.5                   # mm, radius around the via kept free of the moved group


def _fixed_ends(board):
    """net -> [(layer index, x, y)] of every track end of the generated board
    (fan-out dogbones, landings): copper the router never moves."""
    sup = gen_pcb.SUPPLY_NETS
    out = {}
    for t in board.b.Tracks():
        if t.Type() == P.PCB_VIA_T or t.GetLayer() not in LAYERS:
            continue
        net = t.GetNetname()
        if not net or net in sup:
            continue
        li = LAYERS.index(t.GetLayer())
        for e in (t.GetStart(), t.GetEnd()):
            out.setdefault(net, []).append((li, e.x / 1e6, e.y / 1e6))
    return out


def _gnd_vias(router):
    gv = [(t.GetStart().x / 1e6, t.GetStart().y / 1e6) for t in router.board.b.Tracks()
          if t.Type() == P.PCB_VIA_T and t.GetNetname() == "GND"]
    gv += [(c2mm(x), c2mm(y)) for y, x, n in router.vias if n == "GND"]
    return np.array(gv) if gv else np.zeros((0, 2))


def _layers_at(router, fixed, net, x, y, rad):
    """Signal layer indices with copper of `net` ending at (x, y): the way
    si_audit check 2 sees a via (track ends within rad of its centre)."""
    ls = {li for li, ex, ey in fixed.get(net, ()) if math.hypot(ex - x, ey - y) <= rad}
    for lay, pts, n in router.routes:
        if n != net:
            continue
        li = LAYERS.index(lay)
        if li in ls:
            continue
        if any(math.hypot(px - x, py - y) <= rad for px, py in pts):
            ls.add(li)
    return ls


def _path_points(path):
    """Layer change points and both ends of a cell path: (x, y, {layers})."""
    pts = {}
    for i, (li, y, x) in enumerate(path):
        end = i == 0 or i == len(path) - 1
        chg = (i > 0 and path[i - 1][0] != li) or (i + 1 < len(path) and path[i + 1][0] != li)
        if end or chg:
            pts.setdefault((x, y), set()).add(li)
    return [(c2mm(x), c2mm(y), ls) for (x, y), ls in pts.items()]


def return_path_reroute(router, rebuild, segs, open_idx, budget=RP_BUDGET_S):
    """si_audit check 2: a signal via that joins a layer over In1 GND (F.Cu,
    In2) with a layer over In7 GND (In6, In8) needs a GND via within 1.0 mm.
    Where stitch_pass finds no free site for one (dense package fields), the
    router hops that end on the via from the movable group (In6/In8, or F/In2
    when the fixed fan-out copper sits on In6/In8) are routed again without
    that group, so the via becomes a GND to VDD change (allowed) or no change.
    Hops go in batches of spatially separate hops on one rebuilt router; a new
    path is kept only if none of its own via points is an uncovered GND to GND
    change, else the old path goes back. A batch whose old path no longer
    fits is dropped whole. Returns the router to use from here on."""
    t0 = time.time()
    fixed = _fixed_ends(router.board)
    rad = VIA_D / 2 + 0.06
    sup = gen_pcb.SUPPLY_NETS

    def uncovered(rt, gv, net, x, y, ls):
        if not (ls & GG_A and ls & GG_B):
            return False
        return not (len(gv) and float(np.hypot(gv[:, 0] - x, gv[:, 1] - y).min()) <= 1.0)

    # candidate vias: every signal via position of the routed board
    gv = _gnd_vias(router)
    via_pts = set()
    for t in router.board.b.Tracks():
        if t.Type() == P.PCB_VIA_T and t.GetNetname() and t.GetNetname() not in sup:
            via_pts.add((t.GetNetname(), t.GetStart().x / 1e6, t.GetStart().y / 1e6))
    for y, x, n in router.vias:
        if n not in sup and n != "GND":
            via_pts.add((n, c2mm(x), c2mm(y)))
    bad = []
    for net, x, y in via_pts:
        ls = _layers_at(router, fixed, net, x, y, rad)
        if uncovered(router, gv, net, x, y, ls):
            fl = {li for li, ex, ey in fixed.get(net, ()) if math.hypot(ex - x, ey - y) <= rad}
            if fl & GG_A and fl & GG_B:
                continue
            bad.append((net, x, y, GG_A if fl & GG_B else GG_B))
    # hops to move: router hops of that net with copper of the movable group at the via
    hop_excl, hop_pts = {}, {}
    for (bn, bp, bi) in router.commit_log:
        if bi is None or bi in open_idx:
            continue
        for net, x, y, excl in bad:
            if bn != net:
                continue
            if any(li in excl and math.hypot(c2mm(cx) - x, c2mm(cy) - y) <= rad for li, cy, cx in bp):
                hop_excl.setdefault(bi, set()).update(excl)
                hop_pts.setdefault(bi, []).append((x, y))
    hops = [k for k in hop_excl if len(hop_excl[k]) == 2]   # one group only
    print("return path: %d uncovered GND-GND vias, %d hops to move" % (len(bad), len(hops)), flush=True)
    path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}

    def bbox(k):
        s = segs[k]
        return (min(s[1][0], s[2][0]), min(s[1][1], s[2][1]), max(s[1][0], s[2][0]), max(s[1][1], s[2][1]))
    todo = sorted(hops, key=lambda k: bbox(k))
    n_ok = n_try = 0
    why = {}
    while todo and time.time() - t0 < budget:
        batch, boxes, rest = [], [], []
        for k in todo:
            b_ = bbox(k)
            if len(batch) < RP_BATCH and all(b_[0] > o[2] + RP_SEP or o[0] > b_[2] + RP_SEP or
                                             b_[1] > o[3] + RP_SEP or o[1] > b_[3] + RP_SEP for o in boxes):
                batch.append(k)
                boxes.append(b_)
            else:
                rest.append(k)
        todo = rest
        rt = rebuild(router, set(batch))
        gv = _gnd_vias(rt)
        got, broken = 0, False
        for k in batch:
            s = segs[k]
            n_try += 1
            keep = [li for li in ALL_SIG if li not in hop_excl[k]]
            p = None
            if s[3] not in hop_excl[k] and s[4] not in hop_excl[k]:
                p = rt.route_segment(s[0], (s[1][0], s[1][1]), (s[2][0], s[2][1]),
                                     layers=keep, relax=True, pad_x=14.0, pad_y=10.0,
                                     max_expand=1500000, start_layer=s[3], end_layer=s[4],
                                     radius_a=s[5], radius_b=s[6])
            if p is None:
                # the group stays out only near the via: farther on the hop may
                # change to it through a VDD referenced layer (allowed change)
                allow = [np.ones((NY, NX), dtype=bool) for _ in LAYERS]
                R_ = int(round(RP_NEAR / GRID))
                for x, y in hop_pts[k]:
                    cx, cy = mm2c(x), mm2c(y)
                    yy, xx = np.ogrid[max(0, cy - R_):min(NY, cy + R_ + 1), max(0, cx - R_):min(NX, cx + R_ + 1)]
                    disc = (yy - cy) ** 2 + (xx - cx) ** 2 <= R_ * R_
                    for li in hop_excl[k]:
                        allow[li][max(0, cy - R_):min(NY, cy + R_ + 1),
                                  max(0, cx - R_):min(NX, cx + R_ + 1)] &= ~disc
                p = rt.route_segment(s[0], (s[1][0], s[1][1]), (s[2][0], s[2][1]),
                                     layers=ALL_SIG, relax=True, pad_x=14.0, pad_y=10.0,
                                     max_expand=1500000, start_layer=s[3], end_layer=s[4],
                                     radius_a=s[5], radius_b=s[6], allow=allow)
            ok = False
            if p is None:
                why["no path"] = why.get("no path", 0) + 1
            elif not path_near_ok(rt, s[0], p):
                why["near"] = why.get("near", 0) + 1
            else:
                ok = not any(uncovered(rt, gv, s[0], x, y, ls | _layers_at(rt, fixed, s[0], x, y, rad))
                             for x, y, ls in _path_points(p))
                if not ok:
                    why["new gg"] = why.get("new gg", 0) + 1
            if ok and rt.commit_checked(s[0], p, k)[0]:
                got += 1
                continue
            if ok:
                why["copper"] = why.get("copper", 0) + 1
            if not rt.commit_checked(s[0], path_of[k], k)[0]:
                broken = True
                break
        if broken:
            print("return path: batch of %d dropped (old path blocked)" % len(batch), flush=True)
            continue
        router = rt
        path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}
        n_ok += got
        print("return path: batch %d hops, %d moved, %.0fs" % (len(batch), got, time.time() - t0), flush=True)
    print("return path: %d of %d hops moved (%d tried), %.0fs, kept: %s" % (n_ok, len(hops), n_try,
          time.time() - t0, why), flush=True)
    return router


PR_VOID = 0.9          # mm, longest run over no plane copper a repaired hop may keep (audit 1.0)
PR_EDGE = 0.33         # mm, track edge to plane fill edge a repaired hop keeps (audit 0.3)
PR_NEAR = 2.5          # mm, radius around a violation where the reroute avoids voids/edge band


def _plane_state(router, hw_path):
    """si_audit Board of the generated board plus every router via, zones
    filled with the project settings: the plane fills (antipad voids, notch
    outline) the final board will have, before emit."""
    import shutil
    import tempfile
    import si_audit as SA
    b = P.LoadBoard(hw_path)
    for y, x, n in router.vias:
        add_via(b, b.FindNet(n), (c2mm(x), c2mm(y)))
    d = tempfile.mkdtemp()
    tmp = os.path.join(d, "plane_state.kicad_pcb")
    P.SaveBoard(tmp, b)
    stem = os.path.splitext(hw_path)[0]
    for ext in (".kicad_pro", ".kicad_dru"):
        if os.path.exists(stem + ext):
            shutil.copy(stem + ext, os.path.join(d, "plane_state" + ext))
    sb = SA.Board(tmp, fill=True)
    shutil.rmtree(d, ignore_errors=True)
    return sb


def _edge_bad(sb, ref, X, Y):
    """True for card local points closer than PR_EDGE + half a track to the
    closed fill outline of plane `ref`, within 3 mm of the card outline (the
    reach of si_audit check 8a)."""
    import si_audit as SA
    cache = sb.__dict__.setdefault("_edge_band", {})
    if ref not in cache:
        sb.fill_edge_dist(ref, np.array([0.0]), np.array([0.0]))   # builds the closed raster
        pl = sb.plane(ref)
        cache[ref] = ~erode(pl["closed"], disk((PR_EDGE + TW / 2) / pl["res"]))
    pl = sb.plane(ref)
    H, W = cache[ref].shape
    ix = np.clip(np.round((X - pl["x0"]) / pl["res"]).astype(int), 0, W - 1)
    iy = np.clip(np.round((Y - pl["y0"]) / pl["res"]).astype(int), 0, H - 1)
    out = cache[ref][iy, ix]
    if out.any():
        out &= SA.seg_point_dist(X, Y, sb.edge) < 3.0
    return out


PR_SPLIT = 0.3        # mm, band around a plane split kept clear in plane_repair
PR_MAX_HOPS = 30      # hops plane_repair tries (one rebuild each)


def _path_plane_viol(sb, path):
    """Violation points [(layer index, x, y)] of a cell path against the plane
    state: same layer stretches running more than PR_VOID mm over no copper of
    the reference plane (si_audit check 1), and inner track edges closer than
    PR_EDGE to the plane fill outline (check 8a)."""
    import si_audit as SA
    import flyby_sections as FS
    out = []
    i = 0
    while i < len(path):
        j = i
        while j + 1 < len(path) and path[j + 1][0] == path[i][0]:
            j += 1
        li = path[i][0]
        pts = [(c2mm(x) - OX, c2mm(y) - OY) for _l, y, x in path[i:j + 1]]
        i = j + 1
        if len(pts) < 2:
            continue
        ref = SA.REF[FS.LAYERS[LAYERS[li]]]
        xs, ys = [], []
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            n = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / 0.05)))
            for k in range(n + (1 if (bx, by) == pts[-1] else 0)):
                xs.append(ax + (bx - ax) * k / n)
                ys.append(ay + (by - ay) * k / n)
        X, Y = np.array(xs), np.array(ys)
        codes = sb.lookup(ref, X, Y)
        void = codes == 0
        # plane split crossing (check 1): the non-void plane code changes
        nzk = np.nonzero(~void)[0]
        if len(nzk) > 1:
            ch = np.nonzero(codes[nzk[1:]] != codes[nzk[:-1]])[0]
            for c_ in ch[:1]:
                k_ = nzk[c_ + 1]
                out.append((li, X[k_] + OX, Y[k_] + OY))
        run = 0.0
        for k in range(1, len(X)):
            if void[k] and void[k - 1]:
                run += math.hypot(X[k] - X[k - 1], Y[k] - Y[k - 1])
                if run > PR_VOID:
                    out.append((li, X[k] + OX, Y[k] + OY))
                    run = -1e9
            elif not void[k]:
                run = 0.0
        if 1 <= li <= len(LAYERS) - 2:
            for k in np.nonzero(_edge_bad(sb, ref, X, Y))[0][:1]:
                out.append((li, X[k] + OX, Y[k] + OY))
    return out


RS_CAND = 8         # nearest blocking hops tried one at a time
RS_PAIR = 5         # of which the nearest are also tried in pairs


def open_rescue(router, rebuild, segs, open_idx):
    """Rip-up and reroute for hops the negotiation left open: the committed
    hops of other nets nearest the open hop's straight line are taken out
    (one, then two at a time), the open hop routes on the freed board, and the
    removed hops route again around it. Kept only when every hop routes.
    Returns the router to use from here on; open_idx is updated in place."""
    t0 = time.time()
    closed = 0
    for i in list(open_idx):
        s = segs[i]
        a, c = s[1], s[2]
        L = math.hypot(c[0] - a[0], c[1] - a[1])

        def dist(bp):
            best = 1e9
            for (_l, y, x) in bp[::4]:
                px, py = x * GRID + OX, y * GRID + OY
                if math.hypot(px - a[0], py - a[1]) + math.hypot(px - c[0], py - c[1]) > L + 4.0:
                    continue
                best = min(best, _pt_seg(px, py, a, c))
            return best
        near = sorted((dist(bp), bi) for (bn, bp, bi) in router.commit_log
                      if bi is not None and bn != s[0] and bn not in gen_pcb.SUPPLY_NETS)
        near = [bi for d, bi in near if d < 2.0][:RS_CAND]
        tries = [(k,) for k in near] + [(k1, k2) for n1, k1 in enumerate(near[:RS_PAIR])
                                        for k2 in near[n1 + 1:RS_PAIR]]
        done = False
        for skip in tries:
            rt = rebuild(router, set(skip))
            ok = True
            for k in (i,) + tuple(skip):
                sk = segs[k]
                p = rt.route_segment(sk[0], (sk[1][0], sk[1][1]), (sk[2][0], sk[2][1]),
                                     layers=ALL_SIG, relax=True, pad_x=8.0, pad_y=6.0,
                                     max_expand=600000, start_layer=sk[3], end_layer=sk[4],
                                     radius_a=sk[5], radius_b=sk[6])
                if p is None or not rt.commit_checked(sk[0], p, k)[0]:
                    ok = False
                    break
            if ok:
                router = rt
                open_idx.remove(i)
                closed += 1
                done = True
                print("open rescue %s hop %d: closed, rerouted %s" % (s[0], i,
                      ", ".join(segs[k][0] for k in skip)), flush=True)
                break
        if not done:
            print("open rescue %s hop %d: no rip-up set of %d tried" % (s[0], i, len(tries)), flush=True)
    print("open rescue: %d closed, %d open, %.0fs" % (closed, len(open_idx), time.time() - t0), flush=True)
    return router


def _pt_seg(px, py, a, c):
    dx, dy = c[0] - a[0], c[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - a[0]) * dx + (py - a[1]) * dy) / L2))
    return math.hypot(a[0] + t * dx - px, a[1] + t * dy - py)


def plane_repair(router, rebuild, segs, open_idx, hw_path):
    """si_audit checks 1 (runs over plane voids) and 8a (inner tracks at the
    plane fill outline) on the routed hops, with the plane fills computed from
    the generated board plus the router vias. Offending hops are routed again
    on one rebuilt router, avoiding void and edge band cells of their layer
    near the violation; a new path is kept only when it is clean, else the old
    path goes back. Returns the router to use from here on."""
    import si_audit as SA
    import flyby_sections as FS
    t0 = time.time()
    sb = _plane_state(router, hw_path)
    bad = {}
    for (bn, bp, bi) in router.commit_log:
        if bi is None or bi in open_idx or bn in gen_pcb.SUPPLY_NETS:
            continue
        v = _path_plane_viol(sb, bp)
        if v:
            bad[bi] = v
    print("plane repair: %d hops with void runs or edge contact (%.0fs)" % (len(bad), time.time() - t0),
          flush=True)
    if not bad:
        return router
    path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}
    R_ = int(round(PR_NEAR / GRID))
    got = 0
    # one hop per rebuild: a new path can never block the old path of another
    for k, viol in list(bad.items())[:PR_MAX_HOPS]:
        rt = rebuild(router, {k})
        s = segs[k]
        allow = [np.ones((NY, NX), dtype=bool) for _ in LAYERS]
        for li, x, y in viol:
            ref = SA.REF[FS.LAYERS[LAYERS[li]]]
            pl = sb.plane(ref)
            cx, cy = mm2c(x), mm2c(y)
            y0, y1 = max(0, cy - R_), min(NY, cy + R_ + 1)
            x0, x1 = max(0, cx - R_), min(NX, cx + R_ + 1)
            gy, gx = np.mgrid[y0:y1, x0:x1]
            X = gx * GRID
            Y = gy * GRID
            void = sb.lookup(ref, X.ravel(), Y.ravel()).reshape(X.shape) == 0
            edge = np.zeros_like(void)
            if 1 <= li <= len(LAYERS) - 2:
                edge = _edge_bad(sb, ref, X.ravel(), Y.ravel()).reshape(X.shape)
            # band of PR_SPLIT mm around a plane split: no crossing on this layer
            cc = sb.lookup(ref, X.ravel(), Y.ravel()).reshape(X.shape)
            split = np.zeros_like(void)
            for dx_, dy_ in ((PR_SPLIT, 0), (-PR_SPLIT, 0), (0, PR_SPLIT), (0, -PR_SPLIT)):
                c2 = sb.lookup(ref, (X + dx_).ravel(), (Y + dy_).ravel()).reshape(X.shape)
                split |= (cc > 0) & (c2 > 0) & (c2 != cc)
            bad_c = void | edge | split
            # the hop's own end discs stay open (its via antipads are voids)
            for e in (s[1], s[2]):
                ex, ey = mm2c(e[0]), mm2c(e[1])
                bad_c &= ((gy - ey) ** 2 + (gx - ex) ** 2) > int(0.45 / GRID) ** 2
            allow[li][y0:y1, x0:x1] &= ~bad_c
            _ = pl
        p = rt.route_segment(s[0], (s[1][0], s[1][1]), (s[2][0], s[2][1]),
                             layers=ALL_SIG, relax=True, pad_x=8.0, pad_y=6.0,
                             max_expand=400000, start_layer=s[3], end_layer=s[4],
                             radius_a=s[5], radius_b=s[6], allow=allow)
        ok = p is not None and not _path_plane_viol(sb, p) and path_near_ok(rt, s[0], p)
        if ok and rt.commit_checked(s[0], p, k)[0]:
            got += 1
            router = rt
            print("plane repair %s hop %d: moved" % (s[0], k), flush=True)
            continue
        print("plane repair %s hop %d: kept (%s)" % (s[0], k, "no path" if p is None else "not clean"),
              flush=True)
    print("plane repair: %d of %d hops moved, %.0fs" % (got, len(bad), time.time() - t0), flush=True)
    return router


BS_PAIR = {1: 2, 2: 1, 3: 4, 4: 3, 5: 6, 6: 5}   # LAYERS index -> broadside partner index
BS_LAT = 0.1          # mm, lateral distance of the broadside rule
BS_SIN = 0.35         # max |sin| of the angle between the two directions
BS_MAX = 3.0          # mm, audit limit of the overlap per net pair
BS_KEEP = 2.5         # mm, max overlap a rerouted hop may keep with any one net
BS_BATCH = 40         # hops ripped per rebuild in broadside_repair
BS_BUDGET_S = 900     # seconds, time budget of the broadside repair


def _bs_sample(routes, sup):
    """Sample the polylines of `routes` every BS_LAT mm, like the si_audit
    broadside check. Returns (X, Y, ux, uy, net_id, ds, seg_id): the sample
    position, its unit direction, the net name, the track length the sample
    stands for, and the index of the polyline it came from. Supply nets are
    skipped."""
    X, Y, ux, uy, nets, ds, sid = [], [], [], [], [], [], []
    for si, (lay, pts, net) in enumerate(routes):
        if net in sup or len(pts) < 2:
            continue
        for a, b in zip(pts, pts[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            ln = math.hypot(dx, dy)
            if ln <= 0.0:
                continue
            n = max(1, int(math.ceil(ln / BS_LAT)))
            for k in range(n + 1):
                t = k / n
                X.append(a[0] + t * dx)
                Y.append(a[1] + t * dy)
                ux.append(dx / ln)
                uy.append(dy / ln)
                nets.append(net)
                ds.append(ln / n)
                sid.append(si)
    return (np.array(X), np.array(Y), np.array(ux), np.array(uy),
            np.array(nets, dtype=object), np.array(ds), np.array(sid, dtype=np.int64))


def _bs_runs(router, net, path):
    """The routes a cell path would add to a router: same-layer polylines in
    board mm, one entry per run between the layer changes."""
    runs, run, rl = [], [], None
    for li, cy, cx in path:
        if rl is None or li != rl:
            if len(run) >= 2:
                runs.append((LAYERS[rl], run))
            run, rl = [], li
        run.append((c2mm(cx), c2mm(cy)))
    if len(run) >= 2:
        runs.append((LAYERS[rl], run))
    return [(lay, pts, net) for lay, pts in runs]


def _bs_near(A, B, r):
    """Index pairs (i in A, j in B) closer than r mm, by cell hashing with
    bucket size r: each A sample looks only at the nine cells around its own."""
    if len(A) == 0 or len(B) == 0:
        return np.zeros(0, np.int64), np.zeros(0, np.int64)
    K = 1 << 20
    cb = np.floor(B / r).astype(np.int64)
    kb = cb[:, 0] * K + cb[:, 1]
    order = np.argsort(kb, kind="stable")
    sk = kb[order]
    ca = np.floor(A / r).astype(np.int64)
    ka = ca[:, 0] * K + ca[:, 1]
    out_i, out_j = [], []
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            nk = ka + dx * K + dy
            lo = np.searchsorted(sk, nk, "left")
            hi = np.searchsorted(sk, nk, "right")
            c = hi - lo
            tot = int(c.sum())
            if tot == 0:
                continue
            ii = np.repeat(np.arange(len(A)), c)
            base = np.repeat(lo - (np.cumsum(c) - c), c)
            jj = order[base + np.arange(tot)]
            d = np.hypot(A[ii, 0] - B[jj, 0], A[ii, 1] - B[jj, 1])
            m = d < r
            out_i.append(ii[m])
            out_j.append(jj[m])
    if not out_i:
        return np.zeros(0, np.int64), np.zeros(0, np.int64)
    return np.concatenate(out_i), np.concatenate(out_j)


def broadside_pairs(routes):
    """Broadside crosstalk of si_audit check 6 over `routes` (entries
    (kicad_layer_id, [(x_mm, y_mm), ...], net_name), board mm): the overlap
    length per net pair on the adjacent layer pairs In2/In3, In5/In6, In8/In9,
    where samples of the two layers sit closer than BS_LAT mm laterally, run
    within BS_SIN of parallel, and belong to different nets. The length of the
    lower layer sample is summed per matched sample pair (the audit metric). Returns {(net_a, net_b): length_mm} with net_a < net_b."""
    sup = gen_pcb.SUPPLY_NETS
    out = {}
    for la, lb in ((1, 2), (3, 4), (5, 6)):
        A = _bs_sample([r for r in routes if LAYERS.index(r[0]) == la], sup)
        B = _bs_sample([r for r in routes if LAYERS.index(r[0]) == lb], sup)
        if len(A[0]) == 0 or len(B[0]) == 0:
            continue
        ii, jj = _bs_near(np.c_[A[0], A[1]], np.c_[B[0], B[1]], BS_LAT)
        if len(ii) == 0:
            continue
        m = (np.abs(A[2][ii] * B[3][jj] - A[3][ii] * B[2][jj]) < BS_SIN) & (A[4][ii] != B[4][jj])
        ii, jj = ii[m], jj[m]
        if len(ii) == 0:
            continue
        # summed per matched sample pair, as si_audit check 6 does
        names = np.unique(np.concatenate([A[4], B[4]]))
        ia = np.searchsorted(names, A[4][ii])
        ib = np.searchsorted(names, B[4][jj])
        pk = np.minimum(ia, ib) * len(names) + np.maximum(ia, ib)
        ukp, inv = np.unique(pk, return_inverse=True)
        length = np.bincount(inv, weights=A[5][ii])
        for u, L in zip(ukp, length):
            a_, b_ = str(names[u // len(names)]), str(names[u % len(names)])
            out[(a_, b_)] = out.get((a_, b_), 0.0) + float(L)
    return out


class BroadsideGuard:
    """Fast broadside crosstalk index over a list of routes (entries
    (kicad_layer_id, [(x_mm, y_mm), ...], net_name), absolute board mm), the
    si_audit check 6 metric of the adjacent layer pairs In2/In3, In5/In6,
    In8/In9. For every layer index of BS_PAIR the segments of that layer are
    bucketed in 1 mm cells keyed by (int(x // 1.0), int(y // 1.0)); overlap()
    samples a candidate polyline every BS_LAT mm and sums the length whose
    samples sit closer than BS_LAT to a segment of another net on the partner
    layer with |sin angle| below BS_SIN. Supply nets are ignored. add() and
    remove() keep the buckets current while a pass rewrites runs."""

    def __init__(self, routes):
        self.segs = {li: {} for li in BS_PAIR}   # layer index -> cell -> [(a, b, ux, uy, net)]
        sup = gen_pcb.SUPPLY_NETS
        for lay, pts, net in routes:
            if net in sup or len(pts) < 2:
                continue
            li = LAYERS.index(lay) if lay in LAYERS else None
            if li not in BS_PAIR:
                continue
            for a, b in zip(pts, pts[1:]):
                dx, dy = b[0] - a[0], b[1] - a[1]
                ln = math.hypot(dx, dy)
                if ln <= 0.0:
                    continue
                self._put(li, a, b, dx / ln, dy / ln, net)

    def _put(self, li, a, b, ux, uy, net):
        """One segment into every 1 mm cell its bbox touches."""
        bk = self.segs[li]
        h = BS_LAT
        x0, x1 = min(a[0], b[0]), max(a[0], b[0])
        y0, y1 = min(a[1], b[1]), max(a[1], b[1])
        for gy in range(int((y0 - h) // 1.0), int((y1 + h) // 1.0) + 1):
            for gx in range(int((x0 - h) // 1.0), int((x1 + h) // 1.0) + 1):
                bk.setdefault((gx, gy), []).append((a, b, ux, uy, net))

    def _drop(self, li, a, b, net):
        """One segment out of every cell it was put into."""
        bk = self.segs[li]
        h = BS_LAT
        x0, x1 = min(a[0], b[0]), max(a[0], b[0])
        y0, y1 = min(a[1], b[1]), max(a[1], b[1])
        for gy in range(int((y0 - h) // 1.0), int((y1 + h) // 1.0) + 1):
            for gx in range(int((x0 - h) // 1.0), int((x1 + h) // 1.0) + 1):
                lst = bk.get((gx, gy))
                if not lst:
                    continue
                for k, it in enumerate(lst):
                    if it[0] == a and it[1] == b and it[4] == net:
                        lst[k] = lst[-1]
                        lst.pop()
                        break

    def overlap(self, li, pts, net):
        """Length in mm of the polyline pts on layer index li whose samples
        every BS_LAT mm sit closer than BS_LAT to a segment of another net on
        the partner layer BS_PAIR[li] with |sin angle| below BS_SIN. 0.0 when
        li is not in BS_PAIR."""
        if li not in BS_PAIR:
            return 0.0
        bk = self.segs[BS_PAIR[li]]
        if not bk:
            return 0.0
        total = 0.0
        for a, b in zip(pts, pts[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            ln = math.hypot(dx, dy)
            if ln <= 0.0:
                continue
            ux, uy = dx / ln, dy / ln
            n = max(1, int(math.ceil(ln / BS_LAT)))
            for k in range(n + 1):
                t = k / n
                x = a[0] + t * dx
                y = a[1] + t * dy
                gx, gy = int(x // 1.0), int(y // 1.0)
                hit = False
                for dyy in (-1, 0, 1):
                    for dxx in (-1, 0, 1):
                        for (c, d, vx, vy, n2) in bk.get((gx + dxx, gy + dyy), ()):
                            if n2 == net:
                                continue
                            if abs(ux * vy - uy * vx) >= BS_SIN:
                                continue
                            if _pt_seg_dist((x, y), c, d) < BS_LAT:
                                hit = True
                                break
                        if hit:
                            break
                    if hit:
                        break
                if hit:
                    total += ln / n
        return total

    def add(self, li, pts, net):
        """Add the polyline pts of net on layer index li to the buckets."""
        if li not in BS_PAIR:
            return
        for a, b in zip(pts, pts[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            ln = math.hypot(dx, dy)
            if ln <= 0.0:
                continue
            self._put(li, a, b, dx / ln, dy / ln, net)

    def remove(self, li, pts, net):
        """Remove the polyline pts of net on layer index li from the buckets."""
        if li not in BS_PAIR:
            return
        for a, b in zip(pts, pts[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            ln = math.hypot(dx, dy)
            if ln <= 0.0:
                continue
            self._drop(li, a, b, net)


CS_LATE = 8.0         # mm over the median CA branch length: a late branch (si_audit check 3)
CS_GAIN = 1.5         # mm, least length a rerouted hop must save to be kept
CS_DETOUR = 2.0       # mm, least detour (routed - straight) of a hop worth a try
CS_BUDGET_S = 900     # seconds, time budget of ca_shorten
CS_PAD = (6.0, 4.0)   # mm, search box margin around a hop
CS_EXPAND = 1500000   # A* node budget per hop
CS_ZERO = 2           # stop after this many batches in a row with no hop moved


def ca_shorten(router, rebuild, segs, open_idx, budget=CS_BUDGET_S):
    """si_audit check 3: the CA branches (one CA net on one side of the
    register) that are much longer than the median arrive late at their
    DRAMs, past the clock. Their hops with the largest detour over the
    straight line are routed again on a rebuilt router without them (the
    negotiation congestion that pushed them out is gone by now); a new path
    is kept only when it is CS_GAIN mm shorter, stays clear of the other nets,
    adds no uncovered GND-GND layer change and no broadside overlap over
    BS_KEEP mm, and commits, else the old path goes back. Batches of
    spatially separate hops as in broadside_repair. Returns the router."""
    t0 = time.time()
    fixed = _fixed_ends(router.board)
    rad = VIA_D / 2 + 0.06
    u1 = next(f for f in router.board.b.Footprints() if f.GetReference() == "U1")
    xc = u1.GetPosition().x / 1e6
    ca = re.compile(r"Q[AB]_|QPAR")

    def hlen(path):
        return sum(math.hypot(b[1] - a[1], b[2] - a[2]) * GRID for a, b in zip(path, path[1:]))
    path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}
    br_len, hop_br = {}, {}
    for k, bp in path_of.items():
        s = segs[k]
        if k in open_idx or not ca.match(s[0]):
            continue
        side = "L" if (s[1][0] + s[2][0]) / 2 < xc else "R"
        hop_br[k] = (s[0], side)
        br_len[(s[0], side)] = br_len.get((s[0], side), 0.0) + hlen(bp)
    if not br_len:
        print("ca shorten: no CA hops", flush=True)
        return router
    ls = sorted(br_len.values())
    med = ls[len(ls) // 2]
    late = {b for b, L in br_len.items() if L > med + CS_LATE}
    cand = []
    for k, b in hop_br.items():
        if b not in late:
            continue
        s = segs[k]
        det = hlen(path_of[k]) - math.hypot(s[2][0] - s[1][0], s[2][1] - s[1][1])
        if det >= CS_DETOUR:
            cand.append((det, k))
    hops = [k for _d, k in sorted(cand, reverse=True)]
    print("ca shorten: median branch %.1f mm, %d late branches, %d hops to try"
          % (med, len(late), len(hops)), flush=True)

    def bbox(k):
        s = segs[k]
        return (min(s[1][0], s[2][0]), min(s[1][1], s[2][1]), max(s[1][0], s[2][0]), max(s[1][1], s[2][1]))
    todo = list(hops)
    n_ok, saved, why, zero_run = 0, 0.0, {}, 0
    while todo and time.time() - t0 < budget:
        batch, boxes, rest = [], [], []
        for k in todo:
            b_ = bbox(k)
            if len(batch) < BS_BATCH and all(b_[0] > o[2] + RP_SEP or o[0] > b_[2] + RP_SEP or
                                             b_[1] > o[3] + RP_SEP or o[1] > b_[3] + RP_SEP for o in boxes):
                batch.append(k)
                boxes.append(b_)
            else:
                rest.append(k)
        todo = rest
        rt = rebuild(router, set(batch))
        gv = _gnd_vias(rt)
        got, gain, broken = 0, 0.0, False
        for k in batch:
            s = segs[k]
            old = hlen(path_of[k])
            p = rt.route_segment(s[0], (s[1][0], s[1][1]), (s[2][0], s[2][1]),
                                 layers=ALL_SIG, relax=True, pad_x=CS_PAD[0], pad_y=CS_PAD[1],
                                 max_expand=CS_EXPAND, start_layer=s[3], end_layer=s[4],
                                 radius_a=s[5], radius_b=s[6])
            ok, w = p is not None, "no path"
            if ok and hlen(p) > old - CS_GAIN:
                ok, w = False, "not shorter"
            if ok and not path_near_ok(rt, s[0], p):
                ok, w = False, "near"
            if ok:
                new_routes = _bs_runs(rt, s[0], p)
                for (l2, pts, n2) in rt.routes:
                    if n2 != s[0] and any(L > BS_KEEP for L in broadside_pairs(new_routes + [(l2, pts, n2)]).values()):
                        ok, w = False, "overlap"
                        break
            if ok:
                for x, y, ls_ in _path_points(p):
                    ls2 = ls_ | _layers_at(rt, fixed, s[0], x, y, rad)
                    if ls2 & GG_A and ls2 & GG_B and not (
                            len(gv) and float(np.hypot(gv[:, 0] - x, gv[:, 1] - y).min()) <= 1.0):
                        ok, w = False, "new gg"
                        break
            if ok and rt.commit_checked(s[0], p, k)[0]:
                got += 1
                gain += old - hlen(p)
                continue
            why[w if not ok else "commit"] = why.get(w if not ok else "commit", 0) + 1
            if not rt.commit_checked(s[0], path_of[k], k)[0]:
                broken = True
                break
        if broken:
            print("ca shorten: batch of %d dropped (old path blocked)" % len(batch), flush=True)
            continue
        router = rt
        path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}
        n_ok += got
        saved += gain
        zero_run = zero_run + 1 if got == 0 else 0
        print("ca shorten: batch %d hops, %d moved, %.0fs" % (len(batch), got, time.time() - t0), flush=True)
        if zero_run >= CS_ZERO:
            break
    print("ca shorten: %d of %d hops moved, %.1f mm saved, %.0fs, kept: %s"
          % (n_ok, len(hops), saved, time.time() - t0, why), flush=True)
    return router


def broadside_repair(router, rebuild, segs, open_idx, budget=BS_BUDGET_S):
    """si_audit check 6: tracks of different nets on the adjacent layer pairs
    In2/In3, In5/In6, In8/In9 that run parallel on top of each other couple
    crosstalk; the audit fails a net pair over BS_MAX mm of overlap. For every
    such pair the hop with the largest overlap is routed again on a rebuilt
    router without it, with the partner layer of the pair kept clear of the
    other net near the hop, so the new path detours off the broadside stack.
    Hops go in batches of spatially separate hops (the return_path_reroute
    scheme); a new path is kept only when it stays clear of the other nets
    (at most BS_KEEP mm overlap each), adds no uncovered GND-GND layer change,
    and commits, else the old path goes back. A batch whose old path no longer
    fits is dropped whole. Returns the router to use from here on."""
    t0 = time.time()
    fixed = _fixed_ends(router.board)
    rad = VIA_D / 2 + 0.06
    sup = gen_pcb.SUPPLY_NETS
    # (1) the movable hops as same-layer polylines in board mm
    hop_poly = {}
    for (bn, bp, bi) in router.commit_log:
        if bi is None or bi in open_idx or bn in sup:
            continue
        runs, run, rl = [], [], None
        for li, cy, cx in bp:
            if rl is None or li != rl:
                if len(run) >= 2:
                    runs.append((rl, run))
                run, rl = [], li
            run.append((c2mm(cx), c2mm(cy)))
        if len(run) >= 2:
            runs.append((rl, run))
        hop_poly[bi] = runs
    # (2) net pairs over the audit limit
    pairs = {k: v for k, v in broadside_pairs(router.routes).items() if v > BS_MAX}
    if not pairs:
        print("broadside: 0 net pairs over 3 mm, 0 hops to move", flush=True)
        print("broadside: 0 of 0 hops moved, %.0fs" % (time.time() - t0), flush=True)
        return router
    # per pair the hop of either net with the largest overlap against the other
    net_of = {bi: bn for (bn, bp, bi) in router.commit_log if bi is not None}
    pair_hop = {}
    for (na, nb) in pairs:
        best_k, best_v = None, 0.0
        for k, runs in hop_poly.items():
            net = net_of.get(k)
            if net not in (na, nb):
                continue
            other = nb if net == na else na
            # this hop's runs on their own layers, against the routes of the
            # other net: the broadside overlap the reroute must break
            probe = [(LAYERS[rl], pts, net) for rl, pts in runs]
            v = broadside_pairs(probe + [r for r in router.routes if r[2] == other]).get((na, nb), 0.0)
            if v > best_v:
                best_k, best_v = k, v
        if best_k is not None:
            pair_hop[best_k] = (na, nb)
    hops = sorted(pair_hop)
    print("broadside: %d net pairs over 3 mm, %d hops to move" % (len(pairs), len(hops)), flush=True)
    if not hops:
        print("broadside: 0 of 0 hops moved, %.0fs" % (time.time() - t0), flush=True)
        return router
    path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}

    def bbox(k):
        s = segs[k]
        return (min(s[1][0], s[2][0]), min(s[1][1], s[2][1]), max(s[1][0], s[2][0]), max(s[1][1], s[2][1]))
    todo = sorted(hops, key=lambda k: bbox(k))
    n_ok = 0
    zero_run = 0
    bs_why = {}
    while todo and time.time() - t0 < budget:
        batch, boxes, rest = [], [], []
        for k in todo:
            b_ = bbox(k)
            if len(batch) < BS_BATCH and all(b_[0] > o[2] + RP_SEP or o[0] > b_[2] + RP_SEP or
                                             b_[1] > o[3] + RP_SEP or o[1] > b_[3] + RP_SEP for o in boxes):
                batch.append(k)
                boxes.append(b_)
            else:
                rest.append(k)
        todo = rest
        rt = rebuild(router, set(batch))
        gv = _gnd_vias(rt)
        got, broken = 0, False
        for k in batch:
            s = segs[k]
            # keep the partner layer of the pair clear of the other net near
            # the hop, so the new path cannot land back on the broadside stack
            allow = [np.ones((NY, NX), dtype=bool) for _ in LAYERS]
            x0 = max(0, mm2c(bbox(k)[0]) - int(8.0 / GRID))
            x1 = min(NX - 1, mm2c(bbox(k)[2]) + int(8.0 / GRID))
            y0 = max(0, mm2c(bbox(k)[1]) - int(6.0 / GRID))
            y1 = min(NY - 1, mm2c(bbox(k)[3]) + int(6.0 / GRID))
            na_, nb_ = pair_hop[k]
            other_net = nb_ if s[0] == na_ else na_
            for li in BS_PAIR:
                lay = LAYERS[BS_PAIR[li]]
                for (l2, pts, n2) in rt.routes:
                    if l2 != lay or n2 != other_net:
                        continue
                    for a, b in zip(pts, pts[1:]):
                        ax, ay = mm2c(a[0]), mm2c(a[1])
                        bx, by = mm2c(b[0]), mm2c(b[1])
                        n = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / GRID)))
                        ts = np.arange(n + 1) / n
                        cx = np.clip(np.round(ax + (bx - ax) * ts).astype(int), 0, NX - 1)
                        cy = np.clip(np.round(ay + (by - ay) * ts).astype(int), 0, NY - 1)
                        sel = (cx >= x0) & (cx <= x1) & (cy >= y0) & (cy <= y1)
                        if sel.any():
                            # the other net's track widened by 2 cells (0.1 mm)
                            for dy in range(-2, 3):
                                for dx in range(-2, 3):
                                    allow[li][np.clip(cy[sel] + dy, 0, NY - 1),
                                              np.clip(cx[sel] + dx, 0, NX - 1)] = False
            p = rt.route_segment(s[0], (s[1][0], s[1][1]), (s[2][0], s[2][1]),
                                 layers=ALL_SIG, relax=True, pad_x=14.0, pad_y=10.0,
                                 max_expand=2000000, start_layer=s[3], end_layer=s[4],
                                 radius_a=s[5], radius_b=s[6], allow=allow)
            ok = p is not None and path_near_ok(rt, s[0], p)
            if not ok:
                bs_why["no path" if p is None else "near"] = bs_why.get("no path" if p is None else "near", 0) + 1
                print("broadside %s hop %d (vs %s): %s" % (s[0], k, other_net, "no path" if p is None else "near"),
                      flush=True)
            if ok:
                # the new path may keep at most BS_KEEP mm of broadside overlap
                # with any one net
                new_routes = _bs_runs(rt, s[0], p)
                for (l2, pts, n2) in rt.routes:
                    if n2 == s[0]:
                        continue
                    v = broadside_pairs(new_routes + [(l2, pts, n2)])
                    if any(L > BS_KEEP for L in v.values()):
                        ok = False
                        bs_why["overlap"] = bs_why.get("overlap", 0) + 1
                        break
            if ok:
                # no new uncovered GND-GND layer change (si_audit check 2)
                for x, y, ls in _path_points(p):
                    ls2 = ls | _layers_at(rt, fixed, s[0], x, y, rad)
                    if ls2 & GG_A and ls2 & GG_B and not (
                            len(gv) and float(np.hypot(gv[:, 0] - x, gv[:, 1] - y).min()) <= 1.0):
                        ok = False
                        break
            if ok and rt.commit_checked(s[0], p, k)[0]:
                got += 1
                continue
            if not rt.commit_checked(s[0], path_of[k], k)[0]:
                broken = True
                break
        if broken:
            print("broadside: batch of %d dropped (old path blocked)" % len(batch), flush=True)
            continue
        router = rt
        path_of = {bi: bp for (_bn, bp, bi) in router.commit_log if bi is not None}
        n_ok += got
        zero_run = zero_run + 1 if got == 0 else 0
        print("broadside: batch %d hops, %d moved, %.0fs" % (len(batch), got, time.time() - t0), flush=True)
        if zero_run >= 2:
            break
    print("broadside: %d of %d hops moved, %.0fs, kept: %s" % (n_ok, len(hops), time.time() - t0, bs_why),
          flush=True)
    return router


def straighten_routes(router, nets=None):
    """Replace every routed run by a shorter line-of-sight polyline.

    The A* hops are staircases on the 0.05 mm grid and simplify_pts keeps every
    corner, so a run carries one point per grid step: the clock tracks come out
    far longer than the hop needs and the tuner finds no room for a serpentine.
    Walking each run greedily from its first point, the farthest corner that a
    straight segment may reach becomes the next vertex. A jump is legal when the
    corners it skips stay within STRAIGHT_MAX_DEV of the new segment, when every
    keep-out cell it crosses is free, and when the exact copper index confirms
    the clearance against foreign copper. The first and the last point of a run
    are never moved, so the run count, the layer and net order and the endpoints
    stay exactly as they were, and every shortened run is indexed at once so the
    next run is checked against the copper already placed here.
    """
    runs = router.routes
    segs_before = sum(len(p) - 1 for _l, p, _n in runs)
    len_before = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                     for _l, p, _n in runs for a, b in zip(p, p[1:]))
    n_mod = 0
    # broadside guard over the current routes: a straightened segment may not
    # stack a different net on the adjacent layer pair by more than
    # STRAIGHT_BS_TOL mm over the staircase corners it replaces
    guard = BroadsideGuard(runs)
    # segment directions per (layer, net, end point), kept current as runs change
    ends = {}

    def add_dirs(layer, net, pp, s):
        for a, b in zip(pp, pp[1:]):
            for p, q in ((a, b), (b, a)):
                key = (layer, net)
                d = ends.setdefault(key, {}).setdefault((round(p[0], 4), round(p[1], 4)), [])
                ang = math.atan2(q[1] - p[1], q[0] - p[0])
                if s > 0:
                    d.append(ang)
                elif ang in d:
                    d.remove(ang)

    for layer, pts, net in runs:
        add_dirs(layer, net, pts, 1)
    # current segments of every run, per (layer, net), for the near contact test
    run_segs = {}
    for k, (layer, pts, net) in enumerate(runs):
        run_segs.setdefault((layer, net), {})[k] = list(zip(pts, pts[1:]))
    for k, (layer, pts, net) in enumerate(runs):
        if nets is not None and net not in nets:
            continue
        li = LAYERS.index(layer)
        code = router.netcode(net)
        # clock runs straighten against the 0.3385 mm barrel mask, others the
        # 0.325 mm one, so a straightened clock jump stays clear of signal vias
        blocked = router.blocked_clk[li] if net in CLOCK_NETS else router.blocked[li]
        n = len(pts)
        add_dirs(layer, net, pts, -1)
        dirs = ends.setdefault((layer, net), {})
        others = [sg for kk, ss in run_segs[(layer, net)].items() if kk != k for sg in ss]
        i = 0
        out = [pts[0]]
        while i < n - 1:
            # same net segments: other runs plus this run's chosen segments
            # except the one ending where the new segment starts
            same = others + list(zip(out, out[1:]))[:-1]
            j = _straight_jump(pts, i, blocked, code, li, router.copper, dirs, same,
                               guard=guard)
            # the chosen segment joins the direction set at once, so the next
            # segment of this run is checked against it as well
            add_dirs(layer, net, [pts[i], pts[j]], 1)
            out.append(pts[j])
            i = j
        run_segs[(layer, net)][k] = list(zip(out, out[1:]))
        if len(out) < n:
            router.routes[k] = (layer, out, net)
            router.copper.add_run(li, out, code, tw_of(net))
            guard.remove(li, pts, net)
            guard.add(li, out, net)
            n_mod += 1
    segs_after = sum(len(p) - 1 for _l, p, _n in router.routes)
    len_after = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                    for _l, p, _n in router.routes for a, b in zip(p, p[1:]))
    return {'runs': n_mod, 'segs_before': segs_before, 'segs_after': segs_after,
            'mm_saved': len_before - len_after}


def _sliver_probe(path, layer=None, net=None):
    """Layers with a KiCad copper_sliver on the board file (sliver_probe.py in
    its own process: pcbnew does not survive reloading boards in one)."""
    import subprocess
    cmd = [sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "sliver_probe.py"), path]
    if layer is not None:
        cmd += [layer, net]
    out = subprocess.run(cmd, capture_output=True, text=True).stdout
    line = next((l for l in out.splitlines() if l.startswith("SLIVERS")), "SLIVERS ")
    return [x for x in line[8:].strip().split(",") if x]


def sliver_guard(board, router, orig_routes, rounds=3):
    """_sliver_guard with its temporary board file removed afterwards."""
    import tempfile
    try:
        return _sliver_guard(board, router, orig_routes, rounds)
    finally:
        tmp = os.path.join(tempfile.gettempdir(), "rdimm_sliver_guard_%d.kicad_pcb" % os.getpid())
        if os.path.exists(tmp):
            os.remove(tmp)


def _sliver_guard(board, router, orig_routes, rounds=3):
    """KiCad copper_sliver check of the emitted board before tuning. The
    straightened clock runs are the usual source: for every flagged layer each
    straightened net is dropped in turn, and a net whose removal clears the
    sliver gets its grid (unstraightened) runs back on that layer."""
    import tempfile
    b = board.b
    tmp = os.path.join(tempfile.gettempdir(), "rdimm_sliver_guard_%d.kicad_pcb" % os.getpid())
    changed = [k for k in range(len(router.routes)) if router.routes[k] is not orig_routes[k]]
    for rnd in range(rounds):
        P.SaveBoard(tmp, b)
        lays = _sliver_probe(tmp)
        print("sliver guard round %d: %s" % (rnd, ",".join(lays) or "none"), flush=True)
        if not lays:
            return True
        fixed = False
        for lname in sorted(set(lays)):
            lid = b.GetLayerID(lname)
            nets = sorted({router.routes[k][2] for k in changed if router.routes[k][0] == lid})
            n0 = lays.count(lname)
            for net in nets:
                if _sliver_probe(tmp, lname, net).count(lname) >= n0:
                    continue
                # revert the straightened runs of this net on this layer:
                # delete their emitted segments first, then write the grid runs
                code = router.netcode(net)
                ks = [k for k in changed if router.routes[k][0] == lid and router.routes[k][2] == net]
                ends = set()
                for k in ks:
                    pts = router.routes[k][1]
                    for a, c in zip(pts, pts[1:]):
                        ends.add(((int(round(a[0] * 1e6)), int(round(a[1] * 1e6))),
                                  (int(round(c[0] * 1e6)), int(round(c[1] * 1e6)))))
                for t in [t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK"
                          and t.GetLayer() == lid and t.GetNetCode() == code]:
                    s_, e_ = t.GetStart(), t.GetEnd()
                    key = ((s_.x, s_.y), (e_.x, e_.y))
                    if key in ends or (key[1], key[0]) in ends:
                        b.Delete(t)
                for k in ks:
                    for a, c in zip(orig_routes[k][1], orig_routes[k][1][1:]):
                        t = P.PCB_TRACK(b)
                        t.SetStart(P.VECTOR2I(int(round(a[0] * 1e6)), int(round(a[1] * 1e6))))
                        t.SetEnd(P.VECTOR2I(int(round(c[0] * 1e6)), int(round(c[1] * 1e6))))
                        t.SetLayer(lid)
                        t.SetWidth(int(round(tw_of(net) * 1e6)))
                        t.SetNetCode(code)
                        b.Add(t)
                    router.routes[k] = orig_routes[k]
                print("sliver guard: %s on %s reverted to grid runs" % (net, lname), flush=True)
                changed = [k for k in changed if router.routes[k] is not orig_routes[k]]
                fixed = True
                break
        if not fixed:
            print("sliver guard: no straightened net explains the sliver", flush=True)
            return False
    return not _sliver_probe(tmp)


def corner_fence(board, router):
    """One GND through via at each bottom corner beside the J1 contact band,
    placed after routing (si_audit check 8c: the edge stitching gap there
    exceeds 5 mm because the generator's fence stops above the band). The
    site is searched on a ring around the nominal spot, at least 0.9 mm
    inside the card edge, outside the contact rule area, and checked against
    the exact copper index with the hole term."""
    gnd = router.netcode("GND")
    inside = edge_free(board, 0.9)
    jx = [pad.GetPosition().x / 1e6 for fp in board.b.Footprints() if fp.GetReference() == "J1"
          for pad in fp.Pads()]
    wchk = 2 * max(VIA_D / 2, VIA_DRILL / 2 + 0.20 - CLR)
    placed = 0
    y_nom = gen_pcb.OY + D.CONTACT_TOP_Y + 1.0
    for x_nom in (gen_pcb.OX + 1.15, gen_pcb.OX + D.CARD_W - 1.15):
        best = None
        for r in (0.0, 0.2, 0.4, 0.6, 0.8):
            for k in range(16 if r else 1):
                # snapped to the grid: emit writes router vias at cell centres
                px = c2mm(mm2c(x_nom + r * math.cos(k * math.pi / 8)))
                py = c2mm(mm2c(y_nom + r * math.sin(k * math.pi / 8)))
                if min(jx) - 1.0 <= px <= max(jx) + 1.0:
                    continue
                cx, cy = mm2c(px), mm2c(py)
                if not (0 <= cy < NY and 0 <= cx < NX) or not inside[cy, cx]:
                    continue
                if min(router.copper.verify(li, [(px, py), (px, py)], gnd, wchk)[0]
                       for li in range(len(LAYERS))) < -CHECK_EPS:
                    continue
                best = (px, py)
                break
            if best:
                break
        if best:
            router.vias.append((mm2c(best[1]), mm2c(best[0]), "GND"))
            router.copper.add_via(0, best, gnd)
            placed += 1
    return placed


def stitch_pass(board, router):
    """GND stitch vias at every GND to GND layer change of a signal via that has
    no GND via within 1.0 mm (si_audit check 2): GND referenced layers are F.Cu,
    In2, In6 and In8, the two GND planes are In1 and In7. Each stitch via is a
    0.3/0.15 GND through via on the nearest free grid site, checked against the
    exact copper index and the via keep-outs like any router via."""
    gnd = router.netcode("GND")
    sup = gen_pcb.SUPPLY_NETS
    gnd_class = {0, 1, 4, 5}
    ends = {}                      # net -> [(layer index, x0, y0, x1, y1)]
    vias = []                      # (x, y, net)
    gv = []
    for t in board.b.Tracks():
        net = t.GetNetname()
        if t.Type() == P.PCB_VIA_T:
            p = (t.GetStart().x / 1e6, t.GetStart().y / 1e6)
            if net == "GND":
                gv.append(p)
            elif net and net not in sup:
                vias.append((p[0], p[1], net))
        elif t.GetLayer() in LAYERS and net and net not in sup:
            a, c = t.GetStart(), t.GetEnd()
            ends.setdefault(net, []).append((LAYERS.index(t.GetLayer()), a.x / 1e6, a.y / 1e6,
                                             c.x / 1e6, c.y / 1e6))
    for lay, pts, net in router.routes:
        if net in sup:
            continue
        li = LAYERS.index(lay)
        for a, c in zip(pts, pts[1:]):
            ends.setdefault(net, []).append((li, a[0], a[1], c[0], c[1]))
    for y, x, net in router.vias:
        if net == "GND":
            gv.append((c2mm(x), c2mm(y)))
        elif net not in sup:
            vias.append((c2mm(x), c2mm(y), net))
    rad = VIA_D / 2 + 0.06
    ring = []
    for r_ in range(8, 20):
        rr = r_ * GRID
        for k in range(24):
            ang = 2 * math.pi * k / 24
            ring.append((rr, rr * math.cos(ang), rr * math.sin(ang)))
    ring.sort()
    n_need = n_have = n_new = n_fail = 0
    band_y = mm2c(OY + VIA_BAND_Y)
    fails = []
    for (x, y, net) in vias:
        ls = sorted({li for (li, x1, y1, x2, y2) in ends.get(net, ())
                     if min(math.hypot(x1 - x, y1 - y), math.hypot(x2 - x, y2 - y)) <= rad})
        need = False
        for la, lb in zip(ls, ls[1:]):
            if la in gnd_class and lb in gnd_class and REF_OF[la] != REF_OF[lb]:
                need = True
        if not need:
            continue
        n_need += 1
        if any(math.hypot(gx - x, gy - y) <= 1.0 for gx, gy in gv):
            n_have += 1
            continue
        done = False
        for _r, dx, dy in ring:
            cx, cy = mm2c(x + dx), mm2c(y + dy)
            if not (0 <= cx < NX and 0 <= cy < NY) or cy >= band_y:
                continue
            if router.via_any[cy, cx] or router.own_any[cy, cx]:
                continue
            px, py = c2mm(cx), c2mm(cy)
            if math.hypot(px - x, py - y) > 0.98:
                continue
            if any(math.hypot(gx - px, gy - py) < VIA_SPACE_SAME - CHECK_EPS for gx, gy in gv):
                continue
            if any(math.hypot(vx - px, vy - py) < (VIA_SPACE_SAME if _n == "GND" else VIA_SPACE_OTHER) - CHECK_EPS
                   for vx, vy, _n in vias):
                continue
            # the via is checked at the larger of its copper radius and its hole
            # term (drill/2 + 0.20 minus the copper clearance verify adds back),
            # so the hole-clearance rule holds against angled tracks as well
            wchk = 2 * max(VIA_D / 2, VIA_DRILL / 2 + 0.20 - CLR)
            worst = min(router.copper.verify(li, [(px, py), (px, py)], gnd, wchk)[0]
                        for li in range(len(LAYERS)))
            if worst < -CHECK_EPS:
                continue
            router.vias.append((cy, cx, "GND"))
            router.copper.add_via(0, (px, py), gnd)
            gv.append((px, py))
            n_new += 1
            done = True
            break
        if not done:
            n_fail += 1
            fails.append((net, round(x, 2), round(y, 2)))
    print("stitch vias: %d GND-GND signal vias, %d already covered, %d new GND vias, %d without a site"
          % (n_need, n_have, n_new, n_fail), flush=True)
    if fails:
        print("stitch missing: %s" % fails[:20], flush=True)
    return n_new


ALL_SIG = list(range(len(LAYERS)))


def drop_single_layer_vias(b):
    """Remove signal vias whose tracks all sit on one copper layer (KiCad
    via_dangling): a track end that relied on the via pad (off centre) is
    first extended to the via centre on that layer, then the via goes."""
    sup = {"GND", "VDD", "VPP", "VTT"}   # plane nets: their vias stitch the planes
    pads = set()
    for fp in b.Footprints():
        for pad in fp.Pads():
            q = pad.GetPosition()
            pads.add((pad.GetNetname(), round(q.x / 1e6, 2), round(q.y / 1e6, 2)))
    ends = {}
    for t in b.GetTracks():
        if t.Type() == P.PCB_VIA_T:
            continue
        for e in (t.GetStart(), t.GetEnd()):
            ends.setdefault(t.GetNetname(), []).append((t.GetLayer(), e.x, e.y))
    n = 0
    for v in [t for t in b.GetTracks() if t.Type() == P.PCB_VIA_T]:
        net = v.GetNetname()
        if not net or net in sup:
            continue
        c = v.GetPosition()
        if (net, round(c.x / 1e6, 2), round(c.y / 1e6, 2)) in pads:
            continue
        r_ = v.GetWidth(P.F_Cu) / 2 if hasattr(v, "GetWidth") else VIA_D / 2 * 1e6
        near = [(l, x, y) for (l, x, y) in ends.get(net, ()) if math.hypot(x - c.x, y - c.y) <= r_]
        lays = {l for l, _x, _y in near}
        if len(lays) != 1 or len(near) < 2:
            continue
        lay = lays.pop()
        try:
            w = int(round(tw_of(v.GetNetname()) * 1e6))
        except Exception:
            w = int(round(TW * 1e6))
        for l, x, y in near:
            if (x, y) != (c.x, c.y):
                t = P.PCB_TRACK(b)
                t.SetStart(P.VECTOR2I(x, y))
                t.SetEnd(P.VECTOR2I(c.x, c.y))
                t.SetLayer(lay)
                t.SetWidth(w)
                t.SetNet(v.GetNet())
                b.Add(t)
        b.Delete(v)
        n += 1
    return n


def prune_dangling(b):
    """Delete signal tracks with a free end, then the vias at their ends left
    with tracks on one layer and no pad, until nothing changes. A free end
    connects nothing, so the routed connectivity is unchanged; this removes the
    dead branches a failed attach can leave (an inner-layer track ending under
    an outer-layer SMD pad with no via)."""
    removed_t = removed_v = 0
    ends = []
    while True:
        b.BuildConnectivity()
        c = b.GetConnectivity()
        dead = [t for t in b.GetTracks()
                if t.Type() == P.PCB_TRACE_T and t.GetNetname() not in POWER_SKIP
                and c.TestTrackEndpointDangling(t, False)]
        if not dead:
            break
        ends += [(t.GetNetCode(), P.VECTOR2I(p.x, p.y))
                 for t in dead for p in (t.GetStart(), t.GetEnd())]
        for t in dead:
            print("prune dangling %s %s %.2f mm" % (t.GetNetname(), b.GetLayerName(t.GetLayer()),
                                                   t.GetLength() / 1e6), flush=True)
            b.Delete(t)
        removed_t += len(dead)
        b.BuildConnectivity()
        for v in [x for x in b.GetTracks() if x.Type() == P.PCB_VIA_T]:
            if not any(nc == v.GetNetCode() and v.HitTest(p, 0) for nc, p in ends):
                continue
            touching = [t for t in b.GetTracks() if t.Type() == P.PCB_TRACE_T
                        and t.GetNetCode() == v.GetNetCode()
                        and (v.HitTest(t.GetStart(), 0) or v.HitTest(t.GetEnd(), 0))]
            pads = [p for p in b.GetPads() if p.GetNetCode() == v.GetNetCode()
                    and p.HitTest(v.GetPosition(), 0)]
            if len({t.GetLayer() for t in touching}) <= 1 and not pads:
                b.Delete(v)
                removed_v += 1
    return removed_t, removed_v


def prune_stubs(b):
    """Remove fan-out via stubs. A signal via touched by tracks on one layer only
    and by no pad of its net joins nothing: deleting the via alone leaves those
    tracks joined where they meet (a dog-bone whose route continues on the same
    layer) or leaves a dead end that prune_dangling then removes. The candidates
    go in one batch; if the unconnected count rises they are tested one by one."""
    sup = gen_pcb.SUPPLY_NETS

    def unconnected():
        b.BuildConnectivity()
        return b.GetConnectivity().GetUnconnectedCount(False)
    b.BuildConnectivity()
    pads = list(b.GetPads())
    cands = []
    for v in [x for x in b.GetTracks() if x.Type() == P.PCB_VIA_T]:
        if v.GetNetname() in sup or not v.GetNetname():
            continue
        touching = [t for t in b.GetTracks() if t.Type() == P.PCB_TRACE_T
                    and t.GetNetCode() == v.GetNetCode()
                    and (v.HitTest(t.GetStart(), 0) or v.HitTest(t.GetEnd(), 0))]
        if len({t.GetLayer() for t in touching}) > 1:
            continue
        if any(p.GetNetCode() == v.GetNetCode() and p.HitTest(v.GetPosition(), 0) for p in pads):
            continue
        cands.append(v)
    if not cands:
        print("prune stubs: no single-layer via found", flush=True)
        return 0, 0
    base = unconnected()
    for v in cands:
        b.Remove(v)
    kept = []
    if unconnected() > base:
        for v in cands:
            b.Add(v)
        unconnected()
        cands2 = []
        for v in cands:
            b.Remove(v)
            if unconnected() > base:
                b.Add(v)
            else:
                cands2.append(v)
        cands = cands2
    after = unconnected()
    for v in cands:                  # hand the removed vias back, then delete them for good
        b.Add(v)
    for v in cands:
        b.Delete(v)
    b.BuildConnectivity()
    print("prune stubs: %d single-layer vias removed (unconnected %d -> %d)"
          % (len(cands), base, after), flush=True)
    return len(cands), 0


DQ_PREFIXES = ("DQ", "DQS", "DM", "DBI")
DQ_PAIRS = [[1, 2], [3, 4], [5, 6]]   # In2/In3, In5/In6, In8/In9 (H/V pairs)


def dq_lane(net):
    """Byte lane (0..8) of a data net, or None for any other net. DQ{lane}_{bit}
    carries the lane number directly; DQS{k}_P/N is the strobe of lane k % 9
    (k and k + 9 are the two rows of one column). The alpha prefix is split off
    and the first digit run is the number."""
    j = 0
    while j < len(net) and net[j].isalpha():
        j += 1
    if net[:j] not in DQ_PREFIXES:
        return None
    i = j
    while i < len(net) and net[i].isdigit():
        i += 1
    if i == j:
        return None
    k = int(net[j:i])
    return k % 9 if net[:j] == "DQS" else k


def dq_layers(lane):
    """The dedicated orthogonal layer pair a DQ lane is pinned to."""
    return DQ_PAIRS[lane % len(DQ_PAIRS)]


def report_landings(board, landed):
    """Print the plane-net landing vias and, for VPP and VTT, the In10 zone
    (highest priority) whose outline holds the via: VTT fingers must sit in
    the VTT island, VPP fingers in the VPP area."""
    zs = [z for z in board.b.Zones() if z.IsOnLayer(P.In12_Cu)]
    for net, pin, x, y in landed:
        if net in ("VPP", "VTT"):
            pt = P.VECTOR2I(int(round(x * 1e6)), int(round(y * 1e6)))
            hit = [z for z in zs if z.Outline().Contains(pt)]
            hit.sort(key=lambda z: -z.GetAssignedPriority())
            where = hit[0].GetNetname() if hit else "none"
            print("  landing %-4s pin %-4s via (%.3f, %.3f) In10 zone %s%s"
                  % (net, pin, x, y, where,
                     "" if where == net else "   <-- MISMATCH"), flush=True)
        else:
            print("  landing %-4s pin %-4s via (%.3f, %.3f)" % (net, pin, x, y),
                  flush=True)


def j1_power_landings(board, pads, verbose=False):
    """Land the plane-net finger pads (GND/VDD/VPP/VTT) and tie the J1-only nets
    together. The contact-band rule area forbids vias inside it, so
    each plane finger gets a short straight track up out of the band and a
    via below the keep-out line whose barrel reaches the GND/VDD pours. Nets
    that exist only on the connector are chained pad to pad on their own
    copper, bridging front to back through one via."""
    nets = D.net_pins()
    by_net = {}
    for pin, (x, y, li) in pads.items():
        n = D.edge_net(D.EDGE.PINS[int(pin)])
        if n:
            by_net.setdefault(n, []).append((int(pin), pin, x, y, li))
    n_tracks = n_vias = 0
    vy_card = VIA_BAND_Y - 0.35
    # a front finger and the back finger directly behind it share an x, so both
    # would drop a landing via at the same point: one through via lands both,
    # the second is a co-located hole (DRC holes_co_located). Track the spots
    # already used and place each landing via only once.
    via_spots = set()
    landed = []
    old_vias = [(t.GetPosition().x / 1e6, t.GetPosition().y / 1e6, t.GetNetname())
                for t in board.b.Tracks() if t.Type() == P.PCB_VIA_T]
    for net, plist in sorted(by_net.items()):
        plist.sort()
        code = board.nets[net].GetNetCode()
        if net in POWER_SKIP:
            for _pin, _pn, x, y, li in plist:
                layer = LAYERS[li]
                t = P.PCB_TRACK(board.b)
                t.SetStart(P.VECTOR2I(int(round(x * 1e6)), int(round(y * 1e6))))
                t.SetEnd(P.VECTOR2I(int(round(x * 1e6)), int(round((OY + vy_card) * 1e6))))
                t.SetLayer(layer)
                t.SetWidth(int(round(TW * 1e6)))
                t.SetNet(board.nets[net])
                board.b.Add(t)
                n_tracks += 1
                spot = (mm2c(x), mm2c(OY + vy_card), code)
                if spot not in via_spots:
                    via_spots.add(spot)
                    # a via of the placed board closer than the hole to hole
                    # rule allows: same net, link the landing track to it
                    # instead of drilling a second hole beside it
                    near = [(vx, vy, vn) for vx, vy, vn in old_vias
                            if math.hypot(vx - x, vy - (OY + vy_card)) < 0.45]
                    if near:
                        vx, vy, vn = near[0]
                        if vn == net:
                            t = P.PCB_TRACK(board.b)
                            t.SetStart(P.VECTOR2I(int(round(x * 1e6)), int(round((OY + vy_card) * 1e6))))
                            t.SetEnd(P.VECTOR2I(int(round(vx * 1e6)), int(round(vy * 1e6))))
                            t.SetLayer(layer)
                            t.SetWidth(int(round(TW * 1e6)))
                            t.SetNet(board.nets[net])
                            board.b.Add(t)
                            n_tracks += 1
                            landed.append((net, _pin, vx, vy))
                        else:
                            print("  landing %s pin %s blocked by %s via at (%.3f, %.3f)"
                                  % (net, _pin, vn, vx, vy), flush=True)
                        continue
                    add_via(board.b, board.nets[net], (x, OY + vy_card))
                    n_vias += 1
                    landed.append((net, _pin, x, OY + vy_card))
            continue
        refs = {r for r, _ in nets.get(net, [])}
        if len(refs) != 1 or "J1" not in refs:
            continue
        # connector-only net: tie the fingers together. A front finger and the
        # back finger directly behind it (pin + 144) share an x, so they bridge
        # through one via at that x; pairing by x instead of by sort order avoids
        # the front-to-back x mismatch that left a dangling track. The remaining
        # same-layer fingers are chained pad to pad on their own copper.
        front = [r for r in plist if r[4] == 0]
        back = [r for r in plist if r[4] == 7]
        back_by_pin = {r[0]: r for r in back}
        vyb = OY + vy_card
        code = board.nets[net].GetNetCode()
        for (p0, pn0, x0, y0, _l0) in front:
            b = back_by_pin.get(p0 + 144)
            if b is None:
                continue
            x1, y1 = b[2], b[3]
            t = P.PCB_TRACK(board.b)
            t.SetStart(P.VECTOR2I(int(round(x0 * 1e6)), int(round(y0 * 1e6))))
            t.SetEnd(P.VECTOR2I(int(round(x0 * 1e6)), int(round(vyb * 1e6))))
            t.SetLayer(LAYERS[0])
            t.SetWidth(int(round(TW * 1e6)))
            t.SetNet(board.nets[net])
            board.b.Add(t)
            spot = (mm2c(x0), mm2c(vyb), code)
            if spot not in via_spots:
                via_spots.add(spot)
                add_via(board.b, board.nets[net], (x0, vyb))
                n_vias += 1
            t = P.PCB_TRACK(board.b)
            t.SetStart(P.VECTOR2I(int(round(x1 * 1e6)), int(round(y1 * 1e6))))
            t.SetEnd(P.VECTOR2I(int(round(x1 * 1e6)), int(round(vyb * 1e6))))
            t.SetLayer(LAYERS[7])
            t.SetWidth(int(round(TW * 1e6)))
            t.SetNet(board.nets[net])
            board.b.Add(t)
            n_tracks += 2
        for grp, li in ((front, 0), (back, 7)):
            layer = LAYERS[li]
            for (p0, pn0, x0, y0, _l0), (p1, pn1, x1, y1, _l1) in zip(grp, grp[1:]):
                t = P.PCB_TRACK(board.b)
                t.SetStart(P.VECTOR2I(int(round(x0 * 1e6)), int(round(y0 * 1e6))))
                t.SetEnd(P.VECTOR2I(int(round(x1 * 1e6)), int(round(y1 * 1e6))))
                t.SetLayer(layer)
                t.SetWidth(int(round(TW * 1e6)))
                t.SetNet(board.nets[net])
                board.b.Add(t)
                n_tracks += 1
    print("J1 power landings: %d tracks, %d vias" % (n_tracks, n_vias), flush=True)
    if verbose:
        report_landings(board, landed)
    if J1_ESC:
        esc = j1_signal_escapes(board)
        J1_ESC_SITES.update(esc)
        if verbose:
            print("J1 signal escapes: %d fingers on a fixed via" % len(esc), flush=True)


def run_negotiation(router, segs, ids, partner, stats, t0, fam=None):
    """PathFinder loop over the hops `ids` (segment indices), then legalisation
    through the exact copper check. Returns the set of hops left open."""
    fam = fam or {}
    neg = negotiate.Neg(sys.modules[__name__], router)
    pf, PF_FAC, HIST_INC = 0.5, 1.5, 0.6
    PAD = (10.0, 7.0)
    dead = set()
    paths = {}
    tstart = time.time()

    static_len = {}
    streak = {}
    hard_ct = {"try": 0, "ok": 0}       # hard pair corridor attempts per iteration

    def reroute(i):
        seg = segs[i]
        layers = None
        pair_path, pair_hop = None, None
        if i in partner and partner[i] in neg.routes:
            pr = neg.routes[partner[i]]
            layers = {l for l, _y, _x in pr.path}
            pair_path, pair_hop = pr.tracks, partner[i]
        si_on, pref = fam.get(i, (True, None))
        sl_ = static_len.get(i)
        dr_, da_, dc_ = DETOUR_REL, DETOUR_ABS, None
        if DETOUR_CA is not None and CA_NET.match(seg[0]):
            dr_, da_, dc_ = DETOUR_CA
        elif DETOUR_DATA is not None and DATA_NET.match(seg[0]):
            dr_, da_, dc_ = DETOUR_DATA
        elif DETOUR_CLK is not None and CLK_NET.match(seg[0]):
            dr_, da_, dc_ = DETOUR_CLK
        soft = None if sl_ is None else max(dr_ * sl_, sl_ + da_)
        neg.remove(i)
        kw = dict(soft_cap=soft, soft_cost=dc_, pair_path=pair_path, pair_hop=pair_hop, si=si_on, pref=pref)
        path = None
        if pair_path is not None:
            # P is already routed: first attempt confined to the hard pair corridor
            path = neg.route_hop(i, seg, pf, PAD[0], PAD[1], pair_hard=True, **kw)
            hard_ct["try"] += 1
            hard_ct["ok"] += path is not None
        if path is None and streak.get(i, 0) >= NEG_WIDE_AFTER:
            # long standing conflict: try the wide box with no detour cap first
            path = neg.route_hop(i, seg, pf, 18.0, 14.0, max_expand=8_000_000,
                                 soft_cap=soft if WIDE_CAP else None,
                                 soft_cost=dc_ if WIDE_CAP else None,
                                 pair_path=pair_path, pair_hop=pair_hop,
                                 si=si_on, pref=pref)
        if layers is not None and path is None:
            path = neg.route_hop(i, seg, pf, PAD[0], PAD[1], layers=layers, **kw)
        if path is None:
            path = neg.route_hop(i, seg, pf, PAD[0], PAD[1], **kw)
        if path is None:
            path = neg.route_hop(i, seg, pf, 18.0, 14.0, max_expand=8_000_000, **kw)
        if path is None:
            dead.add(i)
            return False
        dead.discard(i)
        neg.add(i, seg[0], path)
        return True

    # static shortest path of every hop with no other hop present: the base of
    # the soft detour cost and the detour statistics
    t_d = time.time()
    for i in ids:
        seg = segs[i]
        si_on, pref = fam.get(i, (True, None))
        p0 = neg.route_hop(i, seg, 0.0, PAD[0], PAD[1], si=si_on, pref=pref)
        if p0 is None:
            p0 = neg.route_hop(i, seg, 0.0, 18.0, 14.0, max_expand=8_000_000, si=si_on, pref=pref)
        if p0 is not None:
            static_len[i] = path_len_mm(p0)
    print("static shortest paths: %d of %d hops have one (%.0fs)"
          % (len(static_len), len(ids), time.time() - t_d), flush=True)
    over = set()
    best = None
    todo = list(ids)
    stall = 0
    for it in range(NEG_MAX_IT):
        t_it = time.time()
        for i in todo:
            reroute(i)
        per_hop, bad_cells, bad_vias = neg.conflicts()
        for i in ids:
            streak[i] = streak.get(i, 0) + 1 if i in per_hop else 0
        for i in over:
            if i in neg.routes:
                per_hop[i] = per_hop.get(i, 0) + 1
                for l, t in neg.routes[i].tracks.items():
                    bad_cells.setdefault(l, set()).update((t[:, 0] * NX + t[:, 1]).tolist())
        nbad = sum(len(v) for v in bad_cells.values()) + len(bad_vias)
        # neighbour rip-up: dilate the overused cells by NEG_NEIGH_MM and pull in
        # clean hops whose path passes through the halo, so they give up space
        # instead of blocking the conflicting hops forever
        neigh = set()
        if bad_cells:
            r_cells = int(round(NEG_NEIGH_MM / GRID))
            offs = np.array(disk(r_cells), dtype=np.int64)
            masks = {}
            for l, cells in bad_cells.items():
                m = np.zeros((NY, NX), dtype=bool)
                idx = np.fromiter(cells, dtype=np.int64, count=len(cells))
                yy = np.clip((idx // NX)[:, None] + offs[None, :, 0], 0, NY - 1)
                xx = np.clip((idx % NX)[:, None] + offs[None, :, 1], 0, NX - 1)
                m[yy.ravel(), xx.ravel()] = True
                masks[l] = m
            cand = []
            for i in ids:
                if i in per_hop or i not in neg.routes:
                    continue
                n = 0
                for l, t in neg.routes[i].tracks.items():
                    if l in masks:
                        n += int(masks[l][t[:, 0], t[:, 1]].sum())
                if n > 0:
                    cand.append((n, i))
            cand.sort(key=lambda kv: (-kv[0], kv[1]))
            neigh = {i for _n, i in cand[:NEG_NEIGH_FAC * len(per_hop)]}
        print("neg it %2d: rerouted=%d hops_in_conflict=%d neigh=%d wide=%d hard=%d/%d "
              "overused_cells=%d dead=%d over=%d pf=%.2f %.0fs (it %.0fs)"
              % (it, len(todo), len(per_hop), len(neigh),
                 sum(1 for i in ids if streak.get(i, 0) >= NEG_WIDE_AFTER),
                 hard_ct["ok"], hard_ct["try"],
                 nbad, len(dead), len(over), pf,
                 time.time() - t0, time.time() - t_it), flush=True)
        hard_ct["try"] = hard_ct["ok"] = 0
        if best is None or (len(per_hop), nbad) < best[0]:
            best = ((len(per_hop), nbad), {i: r.path for i, r in neg.routes.items() if i not in over},
                    dict(per_hop), {l: set(v) for l, v in bad_cells.items()},
                    set(bad_vias))
            stall = 0
        else:
            stall += 1
        if not per_hop or time.time() - tstart > NEG_TIME_CAP or stall >= 25:
            break
        neg.add_history(bad_cells, bad_vias, HIST_INC)
        pf = min(pf * PF_FAC, 500.0)
        todo = [i for i in ids if i in per_hop or i in neigh]
    (_n, paths, per_hop, bad_cells, bad_vias) = best
    # overuse map of the best state: 10 mm columns per layer
    colmap = {}
    for l, cells in bad_cells.items():
        for f in cells:
            key = (l, int((c2mm(f % NX) - OX) // 10))
            colmap[key] = colmap.get(key, 0) + 1
    print("overuse map (layer index, 10 mm column from card left): %s"
          % sorted(colmap.items()), flush=True)
    print("overused vias: %d" % len(bad_vias), flush=True)
    for i, n_bad in sorted(per_hop.items(), key=lambda kv: -kv[1])[:25]:
        a, c = segs[i][1], segs[i][2]
        print("  conflict hop %s %d: %d cells (%.1f,%.1f)->(%.1f,%.1f) pads=%s/%s"
              % (segs[i][0], i, n_bad, a[0], a[1], c[0], c[1],
                 segs[i][3], segs[i][4]), flush=True)
    # legalisation: clean hops first, then the ones still in conflict, fewest
    # conflicting cells first; the exact check decides, an illegal track is
    # never committed
    order = sorted(paths, key=lambda i: (per_hop.get(i, 0), i))
    opened = set(i for i in ids if i not in paths)
    n_ok = n_rej = 0
    for i in order:
        ok, margin, item = router.commit_checked(segs[i][0], paths[i], i)
        if ok:
            n_ok += 1
            stats["routed"] += 1
        else:
            n_rej += 1
            stats["rejected"] += 1
            opened.add(i)
            print("legal reject %s hop %d conflict=%d margin %.4f %s"
                  % (segs[i][0], i, per_hop.get(i, 0), margin, item), flush=True)
    print("legalised: %d hops committed, %d rejected by the exact check, %d without path"
          % (n_ok, n_rej, len(ids) - len(paths)), flush=True)
    return opened


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    hw = os.path.normpath(os.path.join(here, "..", "hardware"))
    path = os.path.join(hw, "ddr4-rdimm-128gb.kicad_pcb")
    fanout = load_fanout(hw)
    t0 = time.time()
    if "--plan" in sys.argv:
        # dry check: build the net plan from the placed board and stop
        b = P.LoadBoard(path)
        chains, unplanned = plan_nets(fanout, pad_sites(b))
        plan_summary(chains, unplanned)
        return 1 if unplanned else 0
    board = Board(path)
    all_pads = pad_sites(board.b)
    pads = j1_pad_sites(board)
    # the finger landings go on before the router rasterises, so its keep-out
    # masks and copper index see them
    j1_power_landings(board, pads, verbose=True)
    board._rasterise()
    global VOID_MASKS
    tv = time.time()
    # the void masks exist before the first Router: its edge keep-out blocks
    # inner track centres near the plane fill outline (checks 1 and 8a)
    VOID_MASKS = ref_void_masks(path)
    router = Router(board, fanout)
    print("reference plane voids: %s cells per layer, %.0fs"
          % ([int((VOID_MASKS[l] & ~router.field).sum()) for l in range(len(LAYERS))],
             time.time() - tv), flush=True)
    stats = {"routed": 0, "open": 0, "rejected": 0}

    chains, unplanned = plan_nets(fanout, all_pads)
    plan_summary(chains, unplanned)

    # expand the chains into segments. An endpoint is (x, y, layer, release):
    # a pad endpoint pins the segment to its copper and releases with its own
    # disc. seg_chain records (net, chain number) of each segment, chain_info
    # the (family, label) of each chain.
    segs = []
    seg_chain = []
    chain_info = []
    chain_nodes = []
    chain_hops = []
    for cn_, (net, fam, label, pts, nodes) in enumerate(chains):
        chain_info.append((net, fam, label))
        chain_nodes.append(nodes)
        hops = []
        for a, c in zip(pts, pts[1:]):
            if math.hypot(a[0] - c[0], a[1] - c[1]) < 0.02:
                hops.append(None)
                continue        # two endpoints on one site: nothing to route
            segs.append((net, a, c, a[2], c[2], a[3], c[3]))
            seg_chain.append((net, cn_))
            hops.append(len(segs) - 1)
        chain_hops.append(hops)

    def attempt(seg, layers, relax, pad_x, pad_y, max_expand, seg_idx=None):
        net, a, c, sa, sc, ra, rc = seg
        # a pad endpoint lives on one copper: that layer joins the search set
        layers = sorted(set(layers) | {x for x in (sa, sc) if x is not None})
        cells = router.route_segment(net, (a[0], a[1]), (c[0], c[1]),
                                     layers=layers,
                                     relax=relax or net in RELAX_NETS,
                                     pad_x=pad_x, pad_y=pad_y,
                                     max_expand=max_expand,
                                     start_layer=sa, end_layer=sc,
                                     radius_a=ra, radius_b=rc)
        if cells is None:
            stats["open"] += 1
            return False
        ok, margin, item = router.commit_checked(net, cells, seg_idx)
        if not ok:
            stats["rejected"] += 1
            print("reject %s: margin %.4f %s" % (net, margin, item), flush=True)
            return False
        stats["routed"] += 1
        return True

    def is_finger(i):
        return RELEASE_PAD in (segs[i][5], segs[i][6])

    # Dedicated edge-comb pass first, in pin order: a segment that ends on an
    # edge connector finger pad is pinned to that finger's copper (F.Cu or B.Cu)
    # and has no fan-out via of its own, so it cannot seed from the inner-layer
    # set. Route those segments on all eight signal layers before the internal
    # chains run, sweeping the comb along the J1 edge in pin order so the escape
    # corridors fill in sequence and early runs do not cut across the paths of
    # later fingers. Everything else keeps the inner-layer passes.
    def _finger_x(i):
        s = segs[i]
        for ep in (s[1], s[2]):
            if ep[3] == RELEASE_PAD:
                return ep[0]
        return 0.0
    # the U15 ground pad is reserved first, before the corridors fill
    # the U15 ground pad (pin 4) lands on the GND planes through the nearest
    # GND via of the board: a checked F.Cu stub, no via on the pad (the back
    # side of the pad is occupied by a termination)
    u15 = u15_pad_sites(board)
    gnd = u15.get("4")
    if gnd is not None and "GND" in board.nets:
        gv = sorted((math.hypot(t.GetPosition().x / 1e6 - gnd[0],
                                t.GetPosition().y / 1e6 - gnd[1]),
                     t.GetPosition().x / 1e6, t.GetPosition().y / 1e6)
                    for t in board.b.Tracks()
                    if t.Type() == P.PCB_VIA_T and t.GetNetname() == "GND")
        done = False
        for _d, vx, vy in gv[:8]:
            if _d < 0.3:
                continue
            for lyr in ([0], ALL_SIG):
                if attempt(("GND", (gnd[0], gnd[1], 0, PASSIVE_RELEASE),
                            (vx, vy, None, None), 0, None, PASSIVE_RELEASE, None),
                           lyr, False, 4.0, 4.0, 60000):
                    done = True
                    break
            if done:
                break
        print("U15 GND pad stub: %s" % ("routed" if done else "OPEN"), flush=True)

    finger = sorted((i for i in range(len(segs)) if is_finger(i)), key=_finger_x)
    body = [i for i in range(len(segs)) if not is_finger(i)]
    open_idx = []
    body = list(range(len(segs)))      # the finger hops join the negotiation too
    for n, i in enumerate([]):
        # the finger runs are long cross-board hops (up to ~64 mm); a low pop
        # cap strands them as opens even though a path exists, so the comb pass
        # runs with a high cap on the still-clean board
        if not attempt(segs[i], ALL_SIG, True, 6.0, 4.0, 300000, i):
            open_idx.append(i)
        if (n + 1) % 100 == 0:
            print("comb %d/%d routed=%d open=%d %.0fs"
                  % (n + 1, len(finger), stats["routed"], len(open_idx),
                     time.time() - t0), flush=True)
    print("comb pass done: %d finger segments, routed=%d open=%d %.0fs"
          % (len(finger), stats["routed"], len(open_idx), time.time() - t0),
          flush=True)
    # DQ bus-grouping pass: the byte-lane data nets (DQ/DQS) are routed as
    # ordered bundles, lane by lane, each lane pinned to its own orthogonal
    # inner layer pair, from the J1 side inward toward the DRAM columns. A
    # segment whose pair is full falls through to the negotiated retry rounds
    # with all layers.
    dq_body = [i for i in body if dq_lane(segs[i][0]) is not None]
    sparse_body = [i for i in body if dq_lane(segs[i][0]) is None]
    by_net = {}
    for i in sparse_body:
        by_net.setdefault(segs[i][0], []).append(i)

    def long_hop(i):
        a, c = segs[i][1], segs[i][2]
        return math.hypot(a[0] - c[0], a[1] - c[1]) > 25.0

    def hop_open_msg(i):
        a, c = segs[i][1], segs[i][2]
        print("hop open %s %d len %.1f (%.2f,%.2f)->(%.2f,%.2f)"
              % (segs[i][0], i, math.hypot(a[0] - c[0], a[1] - c[1]),
                 a[0], a[1], c[0], c[1]), flush=True)

    # Negotiated congestion pass for the CA fly-by chains and the clock
    # chains (negotiate.py): all hops compete for the channels at once, costs
    # settle who yields, then the result is legalised hop by hop through the
    # exact copper check. DQ, the finger comb and the earlier passes are fixed
    # obstacles (they were routed before).
    sparse_set = set(sparse_body)
    neg_ids = list(body)          # every signal hop competes in one negotiation
    hop_no = {}
    for cn_, hops in enumerate(chain_hops):
        for h, i in enumerate(hops):
            if i is not None:
                hop_no[i] = (h, cn_)
    def neg_key(i):
        net = segs[i][0]
        return (hop_no[i][0], net[3:] if net[:3] in ("QA_", "QB_") else net, net)
    fam = {}
    for i in neg_ids:
        net = segs[i][0]
        ln_ = dq_lane(net)
        if ln_ is not None:
            fam[i] = (True, tuple(dq_layers(ln_)))
        elif net in CHAIN_NETS:
            fam[i] = (True, None)
        else:
            fam[i] = (False, None)
    neg_ids.sort(key=neg_key)
    ca_routed0 = stats["routed"]
    ca_open0 = len(open_idx)
    partner = {}
    chain_of = {(chain_info[c][0], chain_info[c][2]): c for c in range(len(chain_info))}
    for cn_, hops in enumerate(chain_hops):
        nm, _f, lb = chain_info[cn_]
        if (nm in CLOCK_NETS or nm.startswith("DQS")) and nm.endswith("_N"):
            cp_ = chain_of.get((nm[:-1] + "P", lb))
            if cp_ is None or len(chain_hops[cp_]) != len(hops):
                continue
            for h, i in enumerate(hops):
                if i is not None and chain_hops[cp_][h] is not None:
                    partner[i] = chain_hops[cp_][h]
    neg_open = run_negotiation(router, segs, neg_ids, partner, stats, t0, fam)
    for i in neg_ids:
        if i in neg_open:
            open_idx.append(i)
    if "--neg-only" in sys.argv:
        bynet = {}
        for i in neg_open:
            nm = segs[i][0]
            bynet[nm] = bynet.get(nm, 0) + 1
        print("NEG-ONLY stop: %d open hops across %d nets (repair/tune/emit skipped)"
              % (len(neg_open), len(bynet)), flush=True)
        for nm in sorted(bynet, key=lambda n: (-bynet[n], n)):
            print("  open net %-12s %d hops" % (nm, bynet[nm]), flush=True)
        return 0
    print("negotiated CA/clock pass done: %d hops, routed=%d open=%d %.0fs"
          % (len(neg_ids), stats["routed"] - ca_routed0, len(open_idx) - ca_open0,
             time.time() - t0), flush=True)
    relaxed = False
    if open_idx and RELAX_REPAIR and GG_ON:
        gg_relax(True)
        relaxed = True
    # Remaining chains (ZQ and pull-up stubs, the register reference tree,
    # the rest of VREFCA) run the same chain-order, length-capped pass without
    # negotiation.
    net_ids = []          # every hop went through the negotiation above
    for n, net in enumerate(net_ids):
        # segs were built hop by hop along each chain, so the segment indices
        # inside a net are already in fly-by order
        for i in sorted(by_net[net]):
            if long_hop(i):
                ok = attempt(segs[i], INNER, True, 14.0, 10.0, 300000, i)
            else:
                ok = attempt(segs[i], INNER, True, 6.0, 4.0, 120000, i)
            if not ok:
                open_idx.append(i)
        if (n + 1) % 8 == 0:
            print("other chain %d/%d routed=%d open=%d %.0fs"
                  % (n + 1, len(net_ids), stats["routed"], len(open_idx),
                     time.time() - t0), flush=True)
    print("other chains pass done: %d nets, routed=%d open=%d %.0fs"
          % (len(net_ids), stats["routed"], len(open_idx), time.time() - t0),
          flush=True)

    # Negotiated retry over the opens: progressively wider boxes and pop caps,
    # then all eight signal layers. Every commit goes through the exact copper
    # check, so no retry can introduce a violation.
    rounds = [
        ("inner wide", INNER, True, 12.0, 8.0, 120000),
        ("all layers", ALL_SIG, True, 14.0, 10.0, 200000),
        ("all layers wide", ALL_SIG, True, 18.0, 14.0, 300000),
    ]
    # Each round only works a bounded batch of the opens (the head of the list
    # carries over), so a large open set cannot turn the retry into a multi-hour
    # sweep; the remaining opens are reported rather than chased forever.
    RETRY_BUDGET = 250
    for name, layers, relax, px, py, mx in rounds:
        if not open_idx:
            break
        batch = open_idx[:RETRY_BUDGET]
        rest = open_idx[RETRY_BUDGET:]
        still = []
        rec = 0
        for n, i in enumerate(batch):
            if attempt(segs[i], layers, relax, px, py, mx, i):
                rec += 1
            else:
                still.append(i)
            if (n + 1) % 100 == 0:
                print("retry %s %d/%d recovered=%d open=%d %.0fs"
                      % (name, n + 1, len(batch), rec, len(still),
                         time.time() - t0), flush=True)
        open_idx = still + rest
        print("retry %s done: recovered=%d open=%d %.0fs"
              % (name, rec, len(open_idx), time.time() - t0), flush=True)
    # Rip-up/negotiation pass over the remaining opens. For each open, the
    # foreign copper sitting on its escape corridor is torn up; the kept commits
    # are replayed into a freshly rebuilt router (the board file stays untouched
    # until emit), the open is re-routed into the cleared corridor, and the
    # torn-up segments are re-routed around the new copper. Bounded to two
    # rounds; every commit still passes the exact copper check, so the board
    # stays violation-free.
    hw_path = os.path.join(hw, "ddr4-rdimm-128gb.kicad_pcb")
    RIP_BUDGET = 200
    for rip_round in range(1):
        if not open_idx:
            break
        batch = open_idx[:RIP_BUDGET]
        rest = open_idx[RIP_BUDGET:]
        cbbox = []
        for (bnet, bpath, bidx) in router.commit_log:
            xs = [p[2] for p in bpath]
            ys = [p[1] for p in bpath]
            cbbox.append((min(xs), min(ys), max(xs), max(ys)))
        Rc = int(math.ceil(1.2 / GRID))
        rip = set()
        for i in batch:
            net, a, c = segs[i][0], segs[i][1], segs[i][2]
            code = router.netcode(net)
            for (ex, ey) in ((a[0], a[1]), (c[0], c[1])):
                xc, yc = mm2c(ex), mm2c(ey)
                hits = []
                for j, (bx0, by0, bx1, by1) in enumerate(cbbox):
                    if j in rip:
                        continue
                    bnet, bpath, bidx = router.commit_log[j]
                    if bidx is None or router.netcode(bnet) == code:
                        continue
                    # the CA chains and the DQ buses are protected: tearing
                    # their copper to free a corridor breaks a fly-by chain or
                    # a routed data bus, which costs more than the corridor
                    if bnet in CHAIN_NETS or bnet.startswith(DQ_PREFIXES):
                        continue
                    if (bx0 <= xc + Rc and bx1 >= xc - Rc
                            and by0 <= yc + Rc and by1 >= yc - Rc):
                        d = (min(abs(bx0 - xc), abs(bx1 - xc))
                             + min(abs(by0 - yc), abs(by1 - yc)))
                        hits.append((d, j))
                hits.sort()
                for d, j in hits[:24]:
                    rip.add(j)
        if not rip:
            break
        print("rip-up round %d: tearing up %d segments, %d opens"
              % (rip_round, len(rip), len(open_idx)), flush=True)
        old_log = router.commit_log
        # the round is a transaction: the router before the rip-up is kept and
        # restored when the round does not lower the open count
        pre_router, pre_open = router, list(open_idx)
        nboard = Board(hw_path)
        j1_power_landings(nboard, pads)
        nboard._rasterise()
        router = Router(nboard, fanout)
        for j, (bnet, bpath, bidx) in enumerate(old_log):
            if j not in rip:
                router.commit_unchecked(bnet, bpath, bidx)
        rec = 0
        still = []
        for i in batch:
            if attempt(segs[i], ALL_SIG, True, 14.0, 10.0, 150000, i):
                rec += 1
            else:
                still.append(i)
        torn_open = []
        for j in sorted(rip)[:300]:
            bidx = old_log[j][2]
            if bidx is None or bidx >= len(segs):
                continue
            if attempt(segs[bidx], ALL_SIG, True, 14.0, 10.0, 150000, bidx):
                rec += 1
            else:
                torn_open.append(bidx)
        open_idx = sorted(set(still) | set(torn_open)) + rest
        print("rip-up round %d done: recovered=%d open=%d %.0fs"
              % (rip_round, rec, len(open_idx), time.time() - t0), flush=True)
        if len(open_idx) >= len(pre_open):
            router, open_idx = pre_router, pre_open
            print("rip-up round %d reverted: %d opens kept" % (rip_round, len(open_idx)),
                  flush=True)

    # Chain repair: the fly-by chains that lost only a few hops get their open
    # segments one more time with escalated caps, on the rip-up board whose
    # torn corridors open the escapes the first pass could not reach. Only the
    # near-complete chains are worth the escalated search, and a hop budget
    # keeps the pass bounded. The CA chains are protected from rip-up above,
    # so their committed copper is still on the board here.
    REPAIR_NET_MAX_OPEN = 15
    REPAIR_HOP_BUDGET = 140
    open_by_net = {}
    for i in open_idx:
        if segs[i][0] in CHAIN_NETS:
            open_by_net.setdefault(segs[i][0], []).append(i)
    repair = []
    for net in sorted(open_by_net, key=lambda n: (len(open_by_net[n]), n)):
        if len(open_by_net[net]) <= REPAIR_NET_MAX_OPEN:
            repair += open_by_net[net]
    repair = repair[:REPAIR_HOP_BUDGET]
    rec = 0
    fixed = set()
    for n, i in enumerate(repair):
        if attempt(segs[i], INNER, True, 18.0, 14.0, 600000, i):
            rec += 1
            fixed.add(i)
        elif attempt(segs[i], ALL_SIG, True, 18.0, 14.0, 1000000, i):
            rec += 1
            fixed.add(i)
        if (n + 1) % 20 == 0:
            print("chain repair %d/%d recovered=%d %.0fs"
                  % (n + 1, len(repair), rec, time.time() - t0), flush=True)
    open_idx = [j for j in open_idx if j not in fixed]
    print("chain repair done: %d hops repaired, %d opens left, %.0fs"
          % (rec, len(open_idx), time.time() - t0), flush=True)

    # Finish pass: chains within a few hops of completion get one more
    # escalated attempt each, on the final board state. The bounded repair
    # pass above spends its budget on the longest repair lists first and
    # misses the last hops of the nearest chains (measured: the CKE0 64 mm
    # rank-boundary traversal only commits here, closing the chain).
    FINISH_NET_MAX_OPEN = 7
    open2 = {}
    for i in open_idx:
        if segs[i][0] in CHAIN_NETS:
            open2.setdefault(segs[i][0], []).append(i)
    fin = []
    for net in sorted(open2, key=lambda n: (len(open2[n]), n)):
        if len(open2[net]) <= FINISH_NET_MAX_OPEN:
            fin += open2[net]
    rec2 = 0
    fixed2 = set()
    for n, i in enumerate(fin):
        if attempt(segs[i], INNER, True, 18.0, 14.0, 600000, i):
            rec2 += 1
            fixed2.add(i)
        elif attempt(segs[i], ALL_SIG, True, 18.0, 14.0, 1200000, i):
            rec2 += 1
            fixed2.add(i)
        if (n + 1) % 20 == 0:
            print("chain finish %d/%d recovered=%d %.0fs"
                  % (n + 1, len(fin), rec2, time.time() - t0), flush=True)
    open_idx = [j for j in open_idx if j not in fixed2]
    print("chain finish pass: %d hops repaired on %d near-complete chains, "
          "%d opens left, %.0fs"
          % (rec2, sum(1 for n in open2 if len(open2[n]) <= FINISH_NET_MAX_OPEN),
             len(open_idx), time.time() - t0), flush=True)

    # Swap repair: an open hop whose free corridor is occupied by a few
    # committed hops of other nets. The corridor is planned on a clean board,
    # the foreign hops inside it are torn up, the open hop is routed first and
    # the torn hops are re-routed around the new copper. The whole thing is a
    # transaction: the router and the open list are restored when any attempt
    # fails, so no routed hop is ever lost.
    swap_closed = 0
    swap_open0 = len(open_idx)
    sb = Board(hw_path)
    j1_power_landings(sb, pads)
    sb._rasterise()
    sr = Router(sb, fanout)
    for i in list(open_idx):
        seg = segs[i]
        net = seg[0]
        a, c = seg[1], seg[2]
        # union of the hops torn by every layer set (reverted and "too many"
        # ones included): the final mini negotiation reroutes them together
        tear_union = set()
        for ls in SWAP_LAYER_SETS:
            lay = ALL_SIG if ls is None else list(ls)
            p = sr.route_segment(net, (a[0], a[1]), (c[0], c[1]),
                                 layers=sorted(set(lay)
                                               | {x for x in (seg[3], seg[4])
                                                 if x is not None}),
                                 relax=True, pad_x=14.0, pad_y=10.0,
                                 max_expand=300000, start_layer=seg[3],
                                 end_layer=seg[4], radius_a=seg[5], radius_b=seg[6])
            if p is None:
                print("swap repair %s layers %s: skipped (no corridor)"
                      % (net, ls), flush=True)
                continue
            # conflict cells: the corridor of the open hop grown by the halo on
            # its own layer, plus a wider disc around every via of the corridor
            # on all layers, so a torn hop cannot leave a via inside the new path
            halo = {l: set() for l in range(len(LAYERS))}
            for (l, y, x) in p:
                for dy, dx in disk(SWAP_HALO):
                    halo[l].add((y + dy, x + dx))
            for k in range(1, len(p)):
                if p[k][0] != p[k - 1][0]:
                    for l in range(len(LAYERS)):
                        for dy, dx in disk(SWAP_HALO + 4):
                            halo[l].add((p[k][1] + dy, p[k][2] + dx))
            tear = []
            for j, (bnet, bpath, bidx) in enumerate(router.commit_log):
                if bnet == net or bidx is None:
                    continue
                if any((y, x) in halo[l] for (l, y, x) in bpath):
                    tear.append(j)
            if not tear:
                print("swap repair %s layers %s: skipped (no conflict)"
                      % (net, ls), flush=True)
                continue
            if len(tear) > SWAP_MAX_TEAR:
                print("swap repair %s layers %s: skipped (too many: %d)"
                      % (net, ls, len(tear)), flush=True)
                for j in tear:
                    bidx = router.commit_log[j][2]
                    if bidx is not None and bidx < len(segs):
                        tear_union.add(bidx)
                continue
            for j in tear:
                bidx = router.commit_log[j][2]
                if bidx is not None and bidx < len(segs):
                    tear_union.add(bidx)
            pre_router, pre_open = router, list(open_idx)
            nb = Board(hw_path)
            j1_power_landings(nb, pads)
            nb._rasterise()
            router = Router(nb, fanout)
            tear_set = set(tear)
            for j, (bnet, bpath, bidx) in enumerate(pre_router.commit_log):
                if j not in tear_set:
                    router.commit_unchecked(bnet, bpath, bidx)
            all_ok = attempt(segs[i], sorted(set(lay)
                                             | {x for x in (seg[3], seg[4])
                                               if x is not None}),
                             True, 14.0, 10.0, 300000, i)
            if not all_ok:
                all_ok = attempt(segs[i], ALL_SIG, True, 14.0, 10.0, 300000, i)
            failed = [] if all_ok else [net]
            for j in tear:
                bidx = pre_router.commit_log[j][2]
                if bidx is None or bidx >= len(segs):
                    continue
                if not (attempt(segs[bidx], ALL_SIG, True, 14.0, 10.0, 300000, bidx) or
                        attempt(segs[bidx], ALL_SIG, True, 18.0, 14.0, 600000, bidx)):
                    all_ok = False
                    failed.append(segs[bidx][0])
            if all_ok:
                open_idx.remove(i)
                swap_closed += 1
                print("swap repair %s layers %s: tore %d hops (%s), closed"
                      % (net, ls, len(tear),
                         ", ".join(pre_router.commit_log[j][0] for j in tear)),
                      flush=True)
                break
            else:
                router, open_idx = pre_router, pre_open
                print("swap repair %s layers %s: tore %d hops (%s), reverted, failed: %s"
                      % (net, ls, len(tear),
                         ", ".join(pre_router.commit_log[j][0] for j in tear),
                         ", ".join(failed)), flush=True)
        # last strategy for a hop still open after all layer sets: a fresh
        # PathFinder negotiation over the open hop and the union of the hops
        # torn by the layer sets, everything else stays fixed. Two hops that
        # each unroute on an empty board in any order are mutually contested,
        # which the one-at-a-time A* above cannot resolve.
        if i in open_idx and 0 < len(tear_union) <= SWAP_NEG_MAX_TEAR:
            pre_router, pre_open = router, list(open_idx)
            nb = Board(hw_path)
            j1_power_landings(nb, pads)
            nb._rasterise()
            router = Router(nb, fanout)
            for j, (bnet, bpath, bidx) in enumerate(pre_router.commit_log):
                if bidx not in tear_union:
                    router.commit_unchecked(bnet, bpath, bidx)
            ids_n = [i] + sorted(tear_union)
            still = run_negotiation(router, segs, ids_n,
                                    {k: v for k, v in partner.items()
                                     if k in ids_n and v in ids_n},
                                    stats, t0,
                                    {k: fam[k] for k in ids_n if k in fam})
            if not still:
                open_idx.remove(i)
                swap_closed += 1
                print("swap negotiation %s: %d hops, closed"
                      % (net, len(ids_n)), flush=True)
            else:
                router, open_idx = pre_router, pre_open
                print("swap negotiation %s: %d hops, reverted, open: %s"
                      % (net, len(ids_n),
                         ", ".join(segs[k][0] for k in sorted(still))),
                      flush=True)
    print("swap repair: %d of %d opens closed, %.0fs"
          % (swap_closed, swap_open0, time.time() - t0), flush=True)

    swaps = []
    swapped_at = {}
    open_set = set(open_idx)

    # Tree attach (non fly-by nets): a hop that stays open may land on any
    # copper of its own net that is already connected to the net root.
    TREE_FAMS = ("QVREF", "ZQ", "PULL", "HOST", "SPD")
    def comp_of(net, root):
        """Node coordinates (rounded) joined to root by committed hops of net."""
        adj = {}
        for j2, (n2, _c) in enumerate(seg_chain):
            if n2 != net or j2 in open_set:
                continue
            a2, c2 = segs[j2][1], segs[j2][2]
            ka, kc = (round(a2[0], 3), round(a2[1], 3)), (round(c2[0], 3), round(c2[1], 3))
            adj.setdefault(ka, set()).add(kc)
            adj.setdefault(kc, set()).add(ka)
        seen = {root}
        stack = [root]
        while stack:
            u = stack.pop()
            for v in adj.get(u, ()):
                if v not in seen:
                    seen.add(v)
                    stack.append(v)
        return seen
    pad_coords = set()
    for sg in segs:
        for ep in (sg[1], sg[2]):
            if len(ep) > 2 and ep[2] is not None:
                pad_coords.add((round(ep[0], 3), round(ep[1], 3)))
    n_tree = 0
    for cn_, (cnet, cfam, clabel, _pts, nodes) in enumerate(chains):
        if cfam not in TREE_FAMS:
            continue
        root = (round(chains[cn_][3][0][0], 3), round(chains[cn_][3][0][1], 3))
        for h, i in enumerate(chain_hops[cn_]):
            if i is None or i not in open_set:
                continue
            comp = comp_of(cnet, root)
            c = segs[i][2]
            ck = (round(c[0], 3), round(c[1], 3))
            if ck in comp:
                continue
            code = router.netcode(cnet)
            tg = []
            for (bn, bpath, bidx) in router.commit_log:
                if bn != cnet or bidx is None or bidx >= len(seg_chain):
                    continue
                a2, c2 = segs[bidx][1], segs[bidx][2]
                if (round(a2[0], 3), round(a2[1], 3)) not in comp and \
                   (round(c2[0], 3), round(c2[1], 3)) not in comp:
                    continue
                for (li_, y_, x_) in bpath[::20]:
                    tg.append((math.hypot(c2mm(x_) - c[0], c2mm(y_) - c[1]),
                               c2mm(x_), c2mm(y_), li_))
            for (xx, yy) in comp:
                if (xx, yy) in pad_coords:
                    continue    # an SMD pad is reachable only on its own layer
                tg.append((math.hypot(xx - c[0], yy - c[1]), xx, yy, None))
            tg.sort(key=lambda t: t[0])
            done = False
            for d, tx, ty, tl in tg[:8]:
                if d < 0.3:
                    continue
                seg = (cnet, segs[i][2], (tx, ty, tl, None), segs[i][4], tl,
                       segs[i][6], None)
                segs.append(seg)
                seg_chain.append((cnet, cn_))
                k = len(segs) - 1
                if attempt(seg, INNER, True, 8.0, 6.0, 200000, k) or \
                   attempt(seg, ALL_SIG, True, 14.0, 10.0, 300000, k):
                    done = True
                    break
            if done:
                open_set.discard(i)
                n_tree += 1
                print("tree attach %s hop %d landed on own copper" % (cnet, h), flush=True)
    open_idx = [i for i in open_idx if i in open_set]
    print("tree attach: %d hops closed, %d opens left, %.0fs"
          % (n_tree, len(open_idx), time.time() - t0), flush=True)

    for i in open_idx:
        net, a, c = segs[i][0], segs[i][1], segs[i][2]
        print("open: %s (%.2f, %.2f) -> (%.2f, %.2f)"
              % (net, a[0], a[1], c[0], c[1]))

    if os.environ.get("RDIMM_DUMP_STATE"):
        # offline analysis of the clock pairs: state just before the pair pass
        import pickle
        import shutil
        dump = os.environ["RDIMM_DUMP_STATE"]
        with open(dump, "wb") as fh:
            pickle.dump({"segs": segs, "partner": partner, "open_idx": list(open_idx),
                         "commit_log": router.commit_log}, fh)
        shutil.copy(hw_path, dump + ".kicad_pcb")
        print("state dumped to %s" % dump, flush=True)

    def rebuild(base, skip):
        nb = Board(hw_path)
        j1_power_landings(nb, pads)
        nb._rasterise()
        rt = Router(nb, fanout)
        for (bnet, bpath, bidx) in base.commit_log:
            if bidx not in skip:
                rt.commit_unchecked(bnet, bpath, bidx)
        return rt

    if open_idx and os.environ.get("RDIMM_NO_RESCUE") is None:
        open_idx = list(open_idx)
        if RELAX_REPAIR and GG_ON and not relaxed:
            gg_relax(True)
            relaxed = True
        router = open_rescue(router, rebuild, segs, open_idx)
    if relaxed:
        gg_relax(False)
        relaxed = False
    router = pair_leg_reroute(router, rebuild, segs, partner, open_idx)
    if os.environ.get("RDIMM_NO_CA_SHORTEN") is None:
        try:
            router = ca_shorten(router, rebuild, segs, open_idx)
        except Exception as ex:   # an optional pass must not lose the routed board
            import traceback
            traceback.print_exc()
            print("ca shorten: skipped after error %r" % (ex,), flush=True)
    router = return_path_reroute(router, rebuild, segs, open_idx)
    # broadside first: it moves hops too, and plane_repair must see the final
    # router paths (run 1 checked before broadside, so a hop broadside moved
    # into an In10 VTT cutout void - QB_BG0 1.35 mm, DQS14_N 1.16 mm - was
    # never re-checked against the plane state)
    router = broadside_repair(router, rebuild, segs, open_idx)
    router = plane_repair(router, rebuild, segs, open_idx, hw_path)

    # SPD bus: U15 is a node of the SPD chain plan (J1, U15, U1), so its
    # links route with the rest of the tree families.
    t_s = time.time()
    # clock pairs only: the tree nets (CA, DQ) carry many same net branches
    # whose straightened overlaps leave copper slivers
    orig_routes = list(router.routes)
    st_ = straighten_routes(router, CLOCK_NETS)
    print('straighten: %d runs, %d -> %d segments, %.0f mm saved, %.0fs'
          % (st_['runs'], st_['segs_before'], st_['segs_after'], st_['mm_saved'],
             time.time() - t_s), flush=True)
    stitch_pass(board, router)
    print("corner fence: %d GND vias" % corner_fence(board, router), flush=True)
    n_tracks, n_vias = emit(board, router)
    print("prune: %d dangling tracks, %d vias removed" % prune_dangling(board.b), flush=True)
    prune_stubs(board.b)
    prune_dangling(board.b)
    sliver_guard(board, router, orig_routes)
    if os.environ.get("RDIMM_NO_CLEANUP") is None:
        # no overlapping same-net copper, no U turns, 45 degree corners
        import track_cleanup
        track_cleanup.cleanup(board.b)
    if "--tune" in sys.argv:
        import tune
        flat = {}
        for cn_, (cnet, cfam, clabel, _pts, nodes) in enumerate(chains):
            if cfam in ("CA", "CLK"):
                k_ = cnet if clabel in ("", None) or cfam == "CLK" else "%s/%s" % (cnet, clabel)
                flat[k_] = [tuple(x) for x in nodes]
        t_t = time.time()
        T = tune.Tuner(board.b, flat)
        try:
            import shutil
            import tempfile
            import si_audit as SA_
            d_ = tempfile.mkdtemp()
            tmp_ = os.path.join(d_, "tune_planes.kicad_pcb")
            P.SaveBoard(tmp_, board.b)
            for e_ in (".kicad_pro", ".kicad_dru"):
                src_ = os.path.splitext(path)[0] + e_
                if os.path.exists(src_):
                    shutil.copy(src_, os.path.splitext(tmp_)[0] + e_)
            T.set_planes(SA_.Board(tmp_, fill=True))
            shutil.rmtree(d_, ignore_errors=True)
        except Exception as ex_:
            print("tune: plane void guard off (%r)" % (ex_,), flush=True)
        print("tune pair mismatch raw: %s" % (tune.pair_mismatch(T),), flush=True)
        print("tune dq: %s" % tune.tune_dq(T), flush=True)
        print("tune arrival: %s" % tune.tune_arrival(T), flush=True)
        print("tune pair mismatch after arrival: %s" % (tune.pair_mismatch(T),), flush=True)
        print("tune pairs: %s" % tune.match_pairs(T), flush=True)
        print("tune pair mismatch after pairs: %s" % (tune.pair_mismatch(T),), flush=True)
        print("tune: %d nets lengthened, %.1f mm added in total, %d shortfalls, %.0fs"
              % (len(T.added), sum(T.added.values()), len(T.fail), time.time() - t_t), flush=True)
        for fam_, pat_ in (("clock", r"Y\d_[PN]"), ("DQ/DQS", r"DQS?\d+"), ("CA", r"Q[AB]_|DRAM|QRST|QPAR")):
            import re as re_
            tot_ = sum(v for n_, v in T.added.items() if re_.match(pat_, n_))
            print("  meander %s: %.1f mm" % (fam_, tot_), flush=True)
        print("tune shortfalls: %s" % [(n_, round(v, 2)) for n_, v in T.fail[:20]], flush=True)
    print("single layer vias dropped: %d" % drop_single_layer_vias(board.b), flush=True)
    board.b.Save(path)
    if os.environ.get("RDIMM_NO_EDGE_NUDGE") is None:
        # si_audit check 8a: inner tracks too close to the plane fill edge
        import subprocess
        if os.environ.get("RDIMM_PRE_NUDGE"):
            import shutil
            shutil.copy(path, os.environ["RDIMM_PRE_NUDGE"])
        out_ = subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                            "edge_nudge.py"), path],
                              capture_output=True, text=True).stdout
        for l_ in out_.splitlines():
            if l_.startswith("edge nudge"):
                print(l_, flush=True)
    open_set = set(open_idx)
    chain_segs = {}
    for i, (net, cn_) in enumerate(seg_chain):
        chain_segs.setdefault(cn_, []).append(i)
    import json
    routed = {}
    for cn_, (cnet, cfam, clabel, _pts, nodes) in enumerate(chains):
        if cfam not in ("CA", "CLK"):
            continue
        order = list(nodes)
        for h in swapped_at.get(cn_, []):
            order[h + 1], order[h + 2] = order[h + 2], order[h + 1]
        key = cnet if clabel in ("", None) or cfam == "CLK" else "%s/%s" % (cnet, clabel)
        routed[key] = ["%s|%s" % (r, p_) for r, p_ in order]
    with open(os.path.join(hw, "routed_chains.json"), "w") as f:
        json.dump({"chains": routed, "stubs": {}}, f, indent=0)
    print("chain order swaps: %d" % len(swaps))
    for sw in swaps:
        print("  swap %s %s: %s" % (sw[0], sw[1], " ".join("%s|%s" % t for t in sw[2:])))
    print("chains intact (no open hop):")
    grp = {}
    for cn_, idxs in chain_segs.items():
        net, fam, label = chain_info[cn_]
        key = (fam, label)
        g = grp.setdefault(key, [0, 0])
        g[1] += 1
        g[0] += not open_set.intersection(idxs)
    for (fam, label), (ok_, tot) in sorted(grp.items()):
        print("  %-5s %-3s %d/%d" % (fam, label, ok_, tot))
    print("routing done in %.1fs: %d segments routed, %d tracks, %d new vias, "
          "%d segments without a path, %d rejected at the copper check"
          % (time.time() - t0, stats["routed"], n_tracks, n_vias,
             len(open_idx), stats["rejected"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
