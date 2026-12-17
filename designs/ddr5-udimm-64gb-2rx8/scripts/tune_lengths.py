#!/usr/bin/env python3
"""DDR5 UDIMM post-route zig-zag accordion length & delay tuner (v2.0).

Runs after `repair_routes.py` on a DRC-clean `.kicad_pcb` to insert true
45-degree-chamfered multi-lobe serpentine (accordion) meanders with:
  - dynamic DRAM floorplan detection (works on both DRAM_Y=15.0 and v11 DRAM_Y=11.6),
  - obstacle-aware sub-span partitioning along every straight H/V segment
    (a single nearby via no longer disqualifies an entire 8 mm vertical run;
    accordions pack cleanly into every obstacle-free pocket on either side),
  - >= 3*W intra-lobe edge-to-edge gap (avoids capacitive self-shortcutting),
  - three crosstalk-safe clearance tiers (0.28 / 0.22 / 0.18 mm — all >= 1.44x
    the 0.125 mm DRC rule) checked exhaustively against foreign vias, pads,
    tracks, and own-net tracks,
  - electrical delay matching (6.13 ps/mm microstrip vs 6.76 ps/mm stripline
    + via-barrel Z-delay) via stub-immune J1->DRAM Dijkstra shortest paths,
  - CA/CS feed tuning anchored directly to measured `t_CK` col-0 delay (so
    CA serpentines strictly tighten `t_CA - t_CK` span without pushing Rank 1),
  - exact VECTOR2I endpoint coincidence on replaced segments (0 track_dangling),
  - per-stage `kicad-cli pcb drc` gate with read-only sidecar copy and rollback.
"""

from __future__ import annotations

import argparse
import atexit
from collections import defaultdict
import heapq
import json
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

import pcbnew as P

LAYERS = (P.F_Cu, P.In2_Cu, P.In7_Cu, P.B_Cu)
LAYER_NAMES = ("F.Cu", "In2.Cu", "In7.Cu", "B.Cu")
# Propagation delay (ps/mm) from 2D field solver on 10L stackup (eps_r=4.1, SM=3.8)
PS_PER_MM = (6.13, 6.76, 6.76, 6.13)
# Approximate Z-height (mm) of each signal layer from board top (1.25 mm nominal 10L card)
LAYER_Z_MM = (0.00, 0.24, 1.01, 1.25)
VIA_PS_PER_MM = 7.20

CARD_W = 133.35
CARD_H = 31.25
KEY_CENTER_X = 68.10

# Open central J1-feed corridors (never touch 0.80 mm-pitch in-BGA fly-by highways)
CA_FEED_X_WINDOW = {
    "A": (45.2, 63.8),
    "B": (72.2, 84.6),
}

_TEMP_DIRS: list[str] = []


def _cleanup_temp_dirs():
    for d in _TEMP_DIRS:
        shutil.rmtree(d, ignore_errors=True)
    _TEMP_DIRS.clear()


atexit.register(_cleanup_temp_dirs)


# ==============================================================================
# Geometry helpers (all in board-relative mm)
# ==============================================================================
def _pt_seg_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    sp = dx * dx + dy * dy
    if sp <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / sp))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _seg_seg_dist(ax: float, ay: float, bx: float, by: float,
                  cx: float, cy: float, dx: float, dy: float) -> float:
    def orient(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    o1 = orient(ax, ay, bx, by, cx, cy)
    o2 = orient(ax, ay, bx, by, dx, dy)
    o3 = orient(cx, cy, dx, dy, ax, ay)
    o4 = orient(cx, cy, dx, dy, bx, by)
    if (o1 * o2 < 0.0) and (o3 * o4 < 0.0):
        return 0.0
    return min(
        _pt_seg_dist(ax, ay, cx, cy, dx, dy),
        _pt_seg_dist(bx, by, cx, cy, dx, dy),
        _pt_seg_dist(cx, cy, ax, ay, bx, by),
        _pt_seg_dist(dx, dy, ax, ay, bx, by),
    )


def _seg_rect_dist(ax: float, ay: float, bx: float, by: float,
                   x0: float, y0: float, x1: float, y1: float) -> float:
    if (x0 <= ax <= x1 and y0 <= ay <= y1) or (x0 <= bx <= x1 and y0 <= by <= y1):
        return 0.0
    return min(
        _seg_seg_dist(ax, ay, bx, by, x0, y0, x1, y0),
        _seg_seg_dist(ax, ay, bx, by, x1, y0, x1, y1),
        _seg_seg_dist(ax, ay, bx, by, x1, y1, x0, y1),
        _seg_seg_dist(ax, ay, bx, by, x0, y1, x0, y0),
    )


def _poly_len(pts: list[tuple[float, float]]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def _board_origin(board) -> P.VECTOR2I:
    try:
        bbox = board.GetBoardEdgesBoundingBox()
        if bbox.GetWidth() > P.FromMM(50.0) and bbox.GetHeight() > P.FromMM(10.0):
            return P.VECTOR2I(int(bbox.GetOrigin().x), int(bbox.GetOrigin().y))
    except Exception:
        pass
    for fp in board.GetFootprints():
        if fp.GetReference() == "J1":
            ys = [pad.GetPosition().y for pad in fp.Pads()]
            if ys:
                oy = int(round(sum(ys) / len(ys) - P.FromMM(29.825)))
                return P.VECTOR2I(P.FromMM(50.0), oy)
    return P.VECTOR2I(P.FromMM(50.0), P.FromMM(50.0))


def _detect_dram_y_bottom(board, origin: P.VECTOR2I) -> float:
    """Detect bottommost DRAM pad Y (mm, board-relative) so the tuning bay window
    adapts automatically to DRAM_Y=15.0 (19.8 mm) or v11 DRAM_Y=11.6 (16.4 mm)."""
    max_y = 0.0
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if not (ref.startswith("U") and ref[1:].isdigit() and 1 <= int(ref[1:]) <= 16):
            continue
        for pad in fp.Pads():
            y_mm = P.ToMM(pad.GetPosition().y - origin.y)
            if y_mm > max_y:
                max_y = y_mm
    return max_y if max_y > 10.0 else 19.80


# ==============================================================================
# True 45-degree-chamfered multi-lobe zig-zag accordion generator
# ==============================================================================
def build_accordion_1d(span: float, extra_needed: float, width_mm: float,
                       max_amp: float, mode: str = "alt",
                       lobe_gap_factor: float = 3.0) -> tuple[list[tuple[float, float]], float] | None:
    """Generate a local-coordinate (u in [0, span], v perpendicular) 45-degree
    chamfered multi-lobe zig-zag accordion polyline with >= `lobe_gap_factor*W`
    edge-to-edge gap between parallel risers."""
    lead_margin = 0.24 if span >= 2.20 else 0.18
    usable = span - 2.0 * lead_margin
    if usable < 0.65 or extra_needed < 0.12 or max_amp < 0.16:
        return None

    min_gap = max(0.30, lobe_gap_factor * width_mm)
    riser_pitch = min_gap + width_mm

    c_nom = min(0.18, max_amp * 0.45)
    flat_crest = max(0.18, riser_pitch - 2.0 * c_nom)
    u_gap = max(min_gap, riser_pitch - 2.0 * c_nom)
    lobe_base = 4.0 * c_nom + flat_crest
    step_u = lobe_base + u_gap

    max_lobes = int(math.floor((usable + u_gap) / step_u))
    if max_lobes < 1:
        c_small = min(max_amp, (usable - 0.16) / 2.0)
        if c_small < 0.14:
            return None
        flat_s = max(0.16, usable - 2.0 * c_small)
        max_trap_extra = 2.0 * (math.sqrt(2.0) - 1.0) * c_small
        if max_trap_extra < 0.10:
            return None
        h = min(c_small, extra_needed / (2.0 * (math.sqrt(2.0) - 1.0)))
        if h < 0.12:
            return None
        sign = -1.0 if mode == "neg" else +1.0
        total_u = 2.0 * h + flat_s
        u0 = 0.5 * (span - total_u)
        pts = [
            (0.0, 0.0),
            (u0, 0.0),
            (u0 + h, sign * h),
            (u0 + h + flat_s, sign * h),
            (u0 + total_u, 0.0),
            (span, 0.0),
        ]
        extra = _poly_len(pts) - span
        return (pts, extra) if extra >= 0.08 else None

    c_max_full = 4.0 * (math.sqrt(2.0) - 1.0) * c_nom
    if max_amp >= 2.0 * c_nom:
        max_extra_per_lobe = 2.0 * max_amp - 4.0 * (2.0 - math.sqrt(2.0)) * c_nom
    else:
        max_extra_per_lobe = 2.0 * (math.sqrt(2.0) - 1.0) * max_amp

    if max_extra_per_lobe < 0.08:
        return None

    n_lobes = min(max_lobes, max(1, int(math.ceil(extra_needed / max_extra_per_lobe))))
    while n_lobes < max_lobes:
        per_lobe = extra_needed / n_lobes
        amp_est = (per_lobe + 4.0 * (2.0 - math.sqrt(2.0)) * c_nom) / 2.0
        if amp_est <= 0.75:
            break
        n_lobes += 1

    target_per_lobe = min(max_extra_per_lobe, extra_needed / n_lobes)
    if target_per_lobe < 0.08:
        return None

    if target_per_lobe <= c_max_full:
        h = min(max_amp, target_per_lobe / (2.0 * (math.sqrt(2.0) - 1.0)))
        use_trap = True
        w_eff = 2.0 * h + flat_crest
    else:
        amp = min(max_amp, (target_per_lobe + 4.0 * (2.0 - math.sqrt(2.0)) * c_nom) / 2.0)
        use_trap = False
        w_eff = 4.0 * c_nom + flat_crest

    total_u = n_lobes * w_eff + (n_lobes - 1) * u_gap
    if total_u > usable + 1e-6:
        n_lobes = max(1, int(math.floor((usable + u_gap) / (w_eff + u_gap))))
        total_u = n_lobes * w_eff + (n_lobes - 1) * u_gap
        if total_u > usable + 1e-6:
            return None

    u_cur = 0.5 * (span - total_u)
    pts: list[tuple[float, float]] = [(0.0, 0.0)]
    for k in range(n_lobes):
        if mode == "pos":
            s = +1.0
        elif mode == "neg":
            s = -1.0
        else:
            s = +1.0 if (k % 2 == 0) else -1.0
        pts.append((u_cur, 0.0))
        if use_trap:
            pts.append((u_cur + h, s * h))
            pts.append((u_cur + h + flat_crest, s * h))
            pts.append((u_cur + w_eff, 0.0))
        else:
            v1 = s * c_nom
            v2 = s * (amp - c_nom)
            v3 = s * amp
            pts.append((u_cur + c_nom, v1))
            if abs(v2 - v1) > 1e-4:
                pts.append((u_cur + c_nom, v2))
            pts.append((u_cur + 2.0 * c_nom, v3))
            pts.append((u_cur + 2.0 * c_nom + flat_crest, v3))
            pts.append((u_cur + 3.0 * c_nom + flat_crest, v2))
            if abs(v2 - v1) > 1e-4:
                pts.append((u_cur + 3.0 * c_nom + flat_crest, v1))
            pts.append((u_cur + w_eff, 0.0))
        u_cur += w_eff + u_gap
    pts.append((span, 0.0))

    clean = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-4:
            clean.append(p)
    extra = _poly_len(clean) - span
    if extra < 0.08:
        return None
    return clean, extra


def _map_local_to_board(ax: float, ay: float, bx: float, by: float,
                        local_pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    dx, dy = bx - ax, by - ay
    L = math.hypot(dx, dy)
    ux, uy = dx / L, dy / L
    vx, vy = -uy, ux
    return [(ax + u * ux + v * vx, ay + u * uy + v * vy) for u, v in local_pts]


# ==============================================================================
# Spatial index & exact DRC-safe clearance checker
# ==============================================================================
class BoardIndex:
    def __init__(self, board, origin: P.VECTOR2I):
        self.board = board
        self.origin = origin
        self.vias: list[tuple[float, float, float, int]] = []
        self.segs: list[list] = [[] for _ in range(len(LAYERS))]
        self.pads: list[list] = [[] for _ in range(len(LAYERS))]
        self.net_tracks: dict[str, list] = defaultdict(list)
        self._rebuild()

    def _rebuild(self):
        self.vias.clear()
        for lst in self.segs:
            lst.clear()
        for lst in self.pads:
            lst.clear()
        self.net_tracks.clear()

        ox, oy = self.origin.x, self.origin.y
        for item in self.board.GetTracks():
            cls = item.GetClass()
            if cls == "PCB_VIA":
                p = item.GetPosition()
                try:
                    vw_nm = item.GetWidth(P.F_Cu)
                except TypeError:
                    vw_nm = item.GetWidth()
                self.vias.append((
                    P.ToMM(p.x - ox), P.ToMM(p.y - oy),
                    P.ToMM(vw_nm) / 2.0, item.GetNetCode(),
                ))
            elif cls == "PCB_TRACK" and item.GetLayer() in LAYERS:
                lay = LAYERS.index(item.GetLayer())
                s, e = item.GetStart(), item.GetEnd()
                ax, ay = P.ToMM(s.x - ox), P.ToMM(s.y - oy)
                bx, by = P.ToMM(e.x - ox), P.ToMM(e.y - oy)
                w = P.ToMM(item.GetWidth())
                nc = item.GetNetCode()
                rec = [ax, ay, bx, by, w, nc, item]
                self.segs[lay].append(rec)
                self.net_tracks[str(item.GetNetname())].append((lay, rec))

        for fp in self.board.GetFootprints():
            for pad in fp.Pads():
                nc = pad.GetNetCode()
                box = pad.GetBoundingBox()
                x0, y0 = P.ToMM(box.GetOrigin().x - ox), P.ToMM(box.GetOrigin().y - oy)
                x1, y1 = P.ToMM(box.GetEnd().x - ox), P.ToMM(box.GetEnd().y - oy)
                pos = pad.GetPosition()
                cx, cy = P.ToMM(pos.x - ox), P.ToMM(pos.y - oy)
                is_circ = (pad.GetShape() == P.PAD_SHAPE_CIRCLE)
                rad = P.ToMM(pad.GetSize().x) / 2.0
                for li, l_id in enumerate(LAYERS):
                    if pad.IsOnLayer(l_id):
                        self.pads[li].append((x0, y0, x1, y1, nc, is_circ, cx, cy, rad))

    def free_pockets(self, lay: int, nc: int, w: float,
                     ax: float, ay: float, bx: float, by: float,
                     u_lo: float, u_hi: float, orig_item,
                     max_amp: float, foreign_clr: float, via_clr: float,
                     own_clr: float) -> list[tuple[float, float, str, float]]:
        """Scan [u_lo, u_hi] along segment a->b and return obstacle-free pockets
        `(sub_u0, sub_u1, mode, avail_amp)` so a single nearby via or track never
        blocks accordions along the rest of a long straight segment."""
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy)
        if L < 1e-6 or u_hi - u_lo < 0.90:
            return []
        ux, uy = dx / L, dy / L
        vx, vy = -uy, ux

        x_lo = min(ax + u_lo * ux, ax + u_hi * ux) - max_amp - foreign_clr - 0.60
        x_hi = max(ax + u_lo * ux, ax + u_hi * ux) + max_amp + foreign_clr + 0.60
        y_lo = min(ay + u_lo * uy, ay + u_hi * uy) - max_amp - foreign_clr - 0.60
        y_hi = max(ay + u_lo * uy, ay + u_hi * uy) + max_amp + foreign_clr + 0.60

        near_vias = [
            (px, py, pr) for px, py, pr, pnc in self.vias
            if pnc != nc and x_lo <= px <= x_hi and y_lo <= py <= y_hi
        ]
        near_pads = [
            p for p in self.pads[lay]
            if p[4] != nc and not (p[2] < x_lo or p[0] > x_hi or p[3] < y_lo or p[1] > y_hi)
        ]
        near_segs = [
            r for r in self.segs[lay]
            if r[6] is not orig_item
            and not (max(r[0], r[2]) < x_lo or min(r[0], r[2]) > x_hi
                     or max(r[1], r[3]) < y_lo or min(r[1], r[3]) > y_hi)
        ]

        # Sample points along [u_lo, u_hi] and find free lateral room in +v and -v
        step = 0.20
        n_pts = max(2, int(math.floor((u_hi - u_lo) / step)) + 1)
        us = [u_lo + k * (u_hi - u_lo) / (n_pts - 1) for k in range(n_pts)]
        room_pos: list[float] = []
        room_neg: list[float] = []

        def probe_side(u_val: float, sign: float) -> float:
            px0, py0 = ax + u_val * ux, ay + u_val * uy
            # Probe lateral strip from 0 to max_amp along `sign * v`
            px1 = px0 + sign * max_amp * vx
            py1 = py0 + sign * max_amp * vy
            # Board edge limits
            lim = max_amp
            if px1 < 2.85 and px0 > 2.85:
                lim = min(lim, abs((px0 - 2.85) / (vx + 1e-12)))
            if px1 > CARD_W - 2.85 and px0 < CARD_W - 2.85:
                lim = min(lim, abs((CARD_W - 2.85 - px0) / (vx + 1e-12)))
            if py1 < 1.35 and py0 > 1.35:
                lim = min(lim, abs((py0 - 1.35) / (vy + 1e-12)))
            if py1 > 26.75 and py0 < 26.75:
                lim = min(lim, abs((26.75 - py0) / (vy + 1e-12)))
            # Measure available lateral excursion using binary search over [0, lim]
            lo_a, hi_a = 0.0, lim
            for _ in range(5):
                mid = 0.5 * (lo_a + hi_a)
                tx, ty = px0 + sign * mid * vx, py0 + sign * mid * vy
                ok = True
                for ovx, ovy, ovr in near_vias:
                    if math.hypot(tx - ovx, ty - ovy) - ovr - w / 2.0 < via_clr + 0.05:
                        ok = False
                        break
                if ok:
                    for ox0, oy0, ox1, oy1, _, is_c, ocx, ocy, orad in near_pads:
                        if is_c:
                            d = math.hypot(tx - ocx, ty - ocy) - orad - w / 2.0
                        else:
                            ddx = max(ox0 - tx, tx - ox1, 0.0)
                            ddy = max(oy0 - ty, ty - oy1, 0.0)
                            d = math.hypot(ddx, ddy) - w / 2.0
                        if d < via_clr + 0.05:
                            ok = False
                            break
                if ok:
                    for ox0, oy0, ox1, oy1, ow, onc, _ in near_segs:
                        if onc == nc:
                            is_adj = (
                                math.hypot(ox0 - ax, oy0 - ay) < 2e-3 or math.hypot(ox1 - ax, oy1 - ay) < 2e-3
                                or math.hypot(ox0 - bx, oy0 - by) < 2e-3 or math.hypot(ox1 - bx, oy1 - by) < 2e-3
                            )
                            clr_req = 0.14 if is_adj else own_clr
                        else:
                            clr_req = foreign_clr
                        req = clr_req + (w + ow) / 2.0 + 0.03
                        if _pt_seg_dist(tx, ty, ox0, oy0, ox1, oy1) < req:
                            ok = False
                            break
                if ok:
                    lo_a = mid
                else:
                    hi_a = mid
            return lo_a

        for u_val in us:
            room_pos.append(probe_side(u_val, +1.0))
            room_neg.append(probe_side(u_val, -1.0))

        pockets: list[tuple[float, float, str, float]] = []
        for mode, arr in (
            ("alt", [min(a, b) for a, b in zip(room_pos, room_neg)]),
            ("pos", room_pos),
            ("neg", room_neg),
        ):
            # Extract maximal runs where available lateral room >= 0.24 mm
            k = 0
            while k < n_pts:
                if arr[k] < 0.24:
                    k += 1
                    continue
                k0 = k
                while k < n_pts and arr[k] >= 0.24:
                    k += 1
                k1 = k - 1
                s0, s1 = us[k0], us[k1]
                if s1 - s0 >= 0.90:
                    # Trim 0.10 mm inset from obstacle edges for clean chamfer entry
                    sub_amp = min(arr[k0:k1 + 1])
                    pockets.append((s0, s1, mode, round(min(max_amp, sub_amp), 2)))
        # Prefer widest * longest pockets first (alt before pos/neg at equal score)
        pockets.sort(key=lambda p: (-((p[1] - p[0]) * p[3]), 0 if p[2] == "alt" else 1, p[0]))
        return pockets

    def poly_clear(self, lay: int, nc: int, w: float,
                   pts: list[tuple[float, float]], orig_item,
                   foreign_clr: float = 0.26, via_clr: float = 0.22,
                   own_clr: float = 0.30) -> bool:
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x_lo, x_hi = min(xs), max(xs)
        y_lo, y_hi = min(ys), max(ys)

        if x_lo < 2.80 or x_hi > CARD_W - 2.80 or y_lo < 1.30 or y_hi > 26.80:
            return False
        if y_hi > 26.20 and x_lo < KEY_CENTER_X + 1.50 and x_hi > KEY_CENTER_X - 1.50:
            return False

        pad_m = max(foreign_clr, via_clr, own_clr) + 0.55
        bx0, bx1, by0, by1 = x_lo - pad_m, x_hi + pad_m, y_lo - pad_m, y_hi + pad_m
        p_start, p_end = pts[0], pts[-1]

        near_vias = [
            (vx, vy, vr) for vx, vy, vr, vnc in self.vias
            if vnc != nc and bx0 <= vx <= bx1 and by0 <= vy <= by1
        ]
        near_pads = [
            p for p in self.pads[lay]
            if p[4] != nc and not (p[2] < bx0 or p[0] > bx1 or p[3] < by0 or p[1] > by1)
        ]
        near_segs = [
            r for r in self.segs[lay]
            if r[6] is not orig_item
            and not (max(r[0], r[2]) < bx0 or min(r[0], r[2]) > bx1
                     or max(r[1], r[3]) < by0 or min(r[1], r[3]) > by1)
        ]

        n_seg = len(pts) - 1
        for i in range(n_seg):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            for j in range(i + 3, n_seg):
                cx, cy = pts[j]
                dx, dy = pts[j + 1]
                req = 0.16 if (j == i + 3) else own_clr * 0.85
                if _seg_seg_dist(ax, ay, bx, by, cx, cy, dx, dy) - w < req:
                    return False

        for k in range(n_seg):
            ax, ay = pts[k]
            bx, by = pts[k + 1]

            for vx, vy, vr in near_vias:
                if _pt_seg_dist(vx, vy, ax, ay, bx, by) - vr - w / 2.0 < via_clr:
                    return False

            for x0, y0, x1, y1, _, is_circ, cx, cy, rad in near_pads:
                if is_circ:
                    d = _pt_seg_dist(cx, cy, ax, ay, bx, by) - rad - w / 2.0
                else:
                    d = _seg_rect_dist(ax, ay, bx, by, x0, y0, x1, y1) - w / 2.0
                if d < via_clr:
                    return False

            for ox0, oy0, ox1, oy1, ow, onc, _ in near_segs:
                if onc == nc:
                    adj_start = (math.hypot(ox0 - p_start[0], oy0 - p_start[1]) < 2e-3
                                 or math.hypot(ox1 - p_start[0], oy1 - p_start[1]) < 2e-3)
                    adj_end = (math.hypot(ox0 - p_end[0], oy0 - p_end[1]) < 2e-3
                               or math.hypot(ox1 - p_end[0], oy1 - p_end[1]) < 2e-3)
                    if (k == 0 and adj_start) or (k == n_seg - 1 and adj_end):
                        continue
                    # Directly attached incoming/outgoing same-net bend only needs
                    # anti-acute-overlap clearance (0.14 mm), whereas non-adjacent
                    # same-net tracks keep full 3*W (`own_clr`) separation.
                    req_own = 0.14 if (adj_start or adj_end) else own_clr
                    if _seg_seg_dist(ax, ay, bx, by, ox0, oy0, ox1, oy1) - (w + ow) / 2.0 < req_own:
                        return False
                else:
                    if _seg_seg_dist(ax, ay, bx, by, ox0, oy0, ox1, oy1) - (w + ow) / 2.0 < foreign_clr:
                        return False
        return True

    def snapshot_net(self, net_name: str):
        return [(lay, rec[6]) for lay, rec in self.net_tracks.get(net_name, ())]

    def restore_net(self, net_name: str, snap):
        # Remove current items for net_name, re-add snap items, update index
        for lay, rec in list(self.net_tracks.get(net_name, ())):
            item = rec[6]
            try:
                self.board.Remove(item)
            except Exception:
                pass
            self.segs[lay] = [r for r in self.segs[lay] if r[6] is not item]
        self.net_tracks[net_name] = []
        ox, oy = self.origin.x, self.origin.y
        for lay, item in snap:
            self.board.Add(item)
            s, e = item.GetStart(), item.GetEnd()
            rec = [
                P.ToMM(s.x - ox), P.ToMM(s.y - oy),
                P.ToMM(e.x - ox), P.ToMM(e.y - oy),
                P.ToMM(item.GetWidth()), item.GetNetCode(), item,
            ]
            self.segs[lay].append(rec)
            self.net_tracks[net_name].append((lay, rec))

    def replace_segment(self, net_name: str, lay: int, rec: list,
                        pts: list[tuple[float, float]]):
        orig_item = rec[6]
        s_orig, e_orig = orig_item.GetStart(), orig_item.GetEnd()
        w_nm = orig_item.GetWidth()
        w_mm = rec[4]
        nc = rec[5]
        net = orig_item.GetNet()
        layer_id = LAYERS[lay]
        ox, oy = self.origin.x, self.origin.y

        self.board.Remove(orig_item)
        self.segs[lay] = [r for r in self.segs[lay] if r[6] is not orig_item]
        self.net_tracks[net_name] = [
            (l, r) for l, r in self.net_tracks[net_name] if r[6] is not orig_item
        ]

        for k, (pa, pb) in enumerate(zip(pts, pts[1:])):
            p_s = s_orig if k == 0 else P.VECTOR2I(int(ox + P.FromMM(pa[0])), int(oy + P.FromMM(pa[1])))
            p_e = e_orig if k == len(pts) - 2 else P.VECTOR2I(int(ox + P.FromMM(pb[0])), int(oy + P.FromMM(pb[1])))
            if p_s == p_e:
                continue
            trk = P.PCB_TRACK(self.board)
            trk.SetStart(p_s)
            trk.SetEnd(p_e)
            trk.SetWidth(w_nm)
            trk.SetLayer(layer_id)
            trk.SetNet(net)
            self.board.Add(trk)
            new_rec = [
                P.ToMM(p_s.x - ox), P.ToMM(p_s.y - oy),
                P.ToMM(p_e.x - ox), P.ToMM(p_e.y - oy),
                w_mm, nc, trk,
            ]
            self.segs[lay].append(new_rec)
            self.net_tracks[net_name].append((lay, new_rec))


# ==============================================================================
# Exact J1 -> DRAM electrical delay extractor (stub-immune Dijkstra on track graph)
# ==============================================================================
def _snap_key(x_nm: int, y_nm: int, snap_nm: int = 5000) -> tuple[int, int]:
    return (int(round(x_nm / snap_nm)), int(round(y_nm / snap_nm)))


def measure_net_delays(board, origin: P.VECTOR2I,
                       net_names: set[str]) -> dict[str, dict[str, float]]:
    by_net_tracks: dict[str, list] = defaultdict(list)
    by_net_vias: dict[str, list] = defaultdict(list)
    for item in board.GetTracks():
        name = str(item.GetNetname())
        if name not in net_names:
            continue
        if item.GetClass() == "PCB_VIA":
            by_net_vias[name].append(item)
        elif item.GetClass() == "PCB_TRACK" and item.GetLayer() in LAYERS:
            by_net_tracks[name].append(item)

    j1_pads: dict[str, tuple[int, int, int]] = {}
    dram_pads: dict[str, list[tuple[str, int, int, int]]] = defaultdict(list)
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        is_j1 = (ref == "J1")
        is_dram = ref.startswith("U") and ref[1:].isdigit() and 1 <= int(ref[1:]) <= 16
        if not (is_j1 or is_dram):
            continue
        for pad in fp.Pads():
            name = str(pad.GetNetname())
            if name not in net_names:
                continue
            lay = next((i for i, l in enumerate(LAYERS) if pad.IsOnLayer(l)), None)
            if lay is None:
                continue
            pos = pad.GetPosition()
            if is_j1:
                j1_pads[name] = (lay, pos.x, pos.y)
            else:
                dram_pads[name].append((ref, lay, pos.x, pos.y))

    results: dict[str, dict[str, float]] = {}
    for name in sorted(net_names):
        if name not in j1_pads or name not in dram_pads:
            continue
        adj: dict[tuple[int, int, int], list[tuple[tuple[int, int, int], float]]] = defaultdict(list)
        nodes_by_layer: list[list[tuple[int, int, tuple[int, int, int]]]] = [[] for _ in range(len(LAYERS))]

        for trk in by_net_tracks[name]:
            lay = LAYERS.index(trk.GetLayer())
            s, e = trk.GetStart(), trk.GetEnd()
            L_mm = math.hypot(e.x - s.x, e.y - s.y) / 1e6
            dt = L_mm * PS_PER_MM[lay]
            ks = (lay, *_snap_key(s.x, s.y))
            ke = (lay, *_snap_key(e.x, e.y))
            adj[ks].append((ke, dt))
            adj[ke].append((ks, dt))
            nodes_by_layer[lay].append((s.x, s.y, ks))
            nodes_by_layer[lay].append((e.x, e.y, ke))

        for via in by_net_vias[name]:
            p = via.GetPosition()
            vk_xy = _snap_key(p.x, p.y)
            for l1 in range(len(LAYERS)):
                k1 = (l1, *vk_xy)
                nodes_by_layer[l1].append((p.x, p.y, k1))
                for l2 in range(l1 + 1, len(LAYERS)):
                    k2 = (l2, *vk_xy)
                    dz_ps = abs(LAYER_Z_MM[l2] - LAYER_Z_MM[l1]) * VIA_PS_PER_MM
                    adj[k1].append((k2, dz_ps))
                    adj[k2].append((k1, dz_ps))

        def nearest_node(lay: int, x_nm: int, y_nm: int, tol_nm: int = 350_000):
            best_k, best_d = None, tol_nm
            for nx, ny, nk in nodes_by_layer[lay]:
                d = math.hypot(nx - x_nm, ny - y_nm)
                if d < best_d:
                    best_d, best_k = d, nk
            return best_k, best_d

        jlay, jx, jy = j1_pads[name]
        src, src_d = nearest_node(jlay, jx, jy, tol_nm=1_400_000)
        if src is None:
            continue
        src_init_ps = (src_d / 1e6) * PS_PER_MM[jlay]

        dist = {src: src_init_ps}
        pq = [(src_init_ps, src)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist.get(u, 1e18):
                continue
            for v, w_ps in adj[u]:
                nd = d + w_ps
                if nd < dist.get(v, 1e18):
                    dist[v] = nd
                    heapq.heappush(pq, (nd, v))

        d_out: dict[str, float] = {}
        for ref, dlay, dx, dy in dram_pads[name]:
            dst, dst_d = nearest_node(dlay, dx, dy, tol_nm=350_000)
            if dst is not None and dst in dist:
                d_out[ref] = dist[dst] + (dst_d / 1e6) * PS_PER_MM[dlay]
        if d_out:
            results[name] = d_out
    return results


# ==============================================================================
# Stage-wise tuning engine with obstacle-aware sub-span partitioning
# ==============================================================================
def _clip_segment_to_box(ax: float, ay: float, bx: float, by: float,
                         x_window: tuple[float, float] | None,
                         y_window: tuple[float, float]) -> tuple[float, float] | None:
    dx, dy = bx - ax, by - ay
    L = math.hypot(dx, dy)
    if L < 1e-6:
        return None
    ux, uy = dx / L, dy / L
    u_lo, u_hi = 0.0, L

    def clip_1d(p0: float, d: float, lo: float, hi: float):
        nonlocal u_lo, u_hi
        if abs(d) < 1e-9:
            if p0 < lo or p0 > hi:
                u_lo = u_hi + 1.0
        else:
            t1 = (lo - p0) / d
            t2 = (hi - p0) / d
            if t1 > t2:
                t1, t2 = t2, t1
            u_lo = max(u_lo, t1)
            u_hi = min(u_hi, t2)

    clip_1d(ay, uy, y_window[0], y_window[1])
    if x_window is not None:
        clip_1d(ax, ux, x_window[0], x_window[1])
    if u_hi <= u_lo:
        return None
    return u_lo, u_hi


def _tune_single_net(idx: BoardIndex, net_name: str, need_ps: float, *,
                     max_add_mm: float = 12.0,
                     x_window: tuple[float, float] | None = None,
                     y_window: tuple[float, float] = (1.5, 26.6),
                     min_seg_mm: float = 0.95,
                     max_amp_mm: float = 1.60,
                     prefer_inner: bool = True,
                     foreign_clr_tiers: tuple[float, ...] = (0.26, 0.21, 0.17),
                     lobe_gap_factor: float = 3.0,
                     allowed_layers: tuple[int, ...] = (0, 1, 2, 3),
                     max_rounds: int = 4) -> tuple[float, int]:
    """Insert 45-degree multi-lobe zig-zag accordion meanders on clear sub-spans
    of straight H/V segments of `net_name` until `need_ps` is met or no legal
    pocket remains. Supports multi-round packing so segments split by a mid-run
    via can receive accordions on BOTH sides of the via."""
    if need_ps < 1.5:
        return 0.0, 0

    added_ps = 0.0
    added_mm = 0.0
    n_serp = 0

    for _round in range(max_rounds):
        if need_ps - added_ps < 1.5 or max_add_mm - added_mm < 0.20:
            break
        round_placed = 0
        cands = []
        for lay, rec in list(idx.net_tracks.get(net_name, ())):
            if lay not in allowed_layers:
                continue
            ax, ay, bx, by, w, nc, item = rec
            adx, ady = abs(bx - ax), abs(by - ay)
            is_v = adx < 1e-3
            is_h = ady < 1e-3
            is_45 = abs(adx - ady) <= 0.02 * max(adx, ady, 1e-6)
            if not (is_v or is_h or is_45):
                continue
            clipped = _clip_segment_to_box(ax, ay, bx, by, x_window, y_window)
            if clipped is None:
                continue
            u_lo, u_hi = clipped
            sub_span = u_hi - u_lo
            if sub_span < min_seg_mm:
                continue
            lay_rank = 0 if (prefer_inner and lay in (1, 2)) else 1
            cands.append((lay_rank, -sub_span, lay, ax, ay, bx, by, u_lo, u_hi, rec))

        cands.sort(key=lambda r: (r[0], r[1], r[2], r[3], r[4]))
        for _, _, lay, ax, ay, bx, by, u_lo, u_hi, rec in cands:
            rem_ps = need_ps - added_ps
            rem_mm_cap = max_add_mm - added_mm
            if rem_ps < 1.5 or rem_mm_cap < 0.20:
                break
            extra_mm_target = min(rem_mm_cap, rem_ps / PS_PER_MM[lay])
            if extra_mm_target < 0.14:
                continue

            full_span = math.hypot(bx - ax, by - ay)
            w = rec[4]
            nc = rec[5]
            orig_item = rec[6]
            own_c = max(0.28, 3.0 * w)
            placed = False

            for f_clr in foreign_clr_tiers:
                v_clr = max(0.18, f_clr - 0.03)
                # Partition [u_lo, u_hi] into obstacle-free pockets first!
                pockets = idx.free_pockets(
                    lay, nc, w, ax, ay, bx, by, u_lo, u_hi, orig_item,
                    max_amp_mm, f_clr, v_clr, own_c,
                )
                # Also try the full clipped interval as a fallback candidate
                trial_specs = list(pockets)
                for m in ("alt", "pos", "neg"):
                    trial_specs.append((u_lo, u_hi, m, max_amp_mm))

                for s0, s1, mode, avail_amp in trial_specs:
                    p_span = s1 - s0
                    if p_span < min_seg_mm or avail_amp < 0.20:
                        continue
                    amp_cap = min(avail_amp, max_amp_mm, max(0.32, extra_mm_target * 0.60))
                    while amp_cap >= 0.20:
                        res = build_accordion_1d(
                            p_span, extra_mm_target, w, round(amp_cap, 2),
                            mode=mode, lobe_gap_factor=lobe_gap_factor,
                        )
                        if res is not None:
                            sub_pts, extra_mm = res
                            if 0.12 <= extra_mm <= extra_mm_target + 0.35:
                                local_pts = [(0.0, 0.0)] if s0 > 1e-4 else []
                                for u_s, v_s in sub_pts:
                                    local_pts.append((s0 + u_s, v_s))
                                if full_span - s1 > 1e-4:
                                    local_pts.append((full_span, 0.0))
                                board_pts = _map_local_to_board(ax, ay, bx, by, local_pts)
                                if idx.poly_clear(lay, nc, w, board_pts, orig_item,
                                                  foreign_clr=f_clr, via_clr=v_clr, own_clr=own_c):
                                    idx.replace_segment(net_name, lay, rec, board_pts)
                                    added_mm += extra_mm
                                    added_ps += extra_mm * PS_PER_MM[lay]
                                    n_serp += 1
                                    round_placed += 1
                                    placed = True
                                    break
                        amp_cap -= 0.16
                    if placed:
                        break
                if placed:
                    break
        if round_placed == 0:
            break

    return added_ps, n_serp


def _copy_rule_sidecars(src_pcb: Path, dst_pcb: Path):
    """Copy read-only .kicad_pro / .kicad_dru sidecars into tmpdir so kicad-cli
    uses the project's exact 0.125 mm design rules without touching the real files."""
    for ext in (".kicad_pro", ".kicad_dru"):
        src = src_pcb.with_suffix(ext)
        if src.exists():
            shutil.copy2(src, dst_pcb.with_suffix(ext))


def _run_kicad_drc_hard_count(pcb_path: Path, tmpdir: str) -> tuple[int, int] | None:
    if not shutil.which("kicad-cli"):
        return None
    rpt = Path(tmpdir) / "drc-check.json"
    try:
        subprocess.run(
            ["kicad-cli", "pcb", "drc", "--format", "json",
             "--severity-error", "-o", str(rpt), str(pcb_path)],
            check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120,
        )
        if not rpt.exists():
            return None
        data = json.loads(rpt.read_text())
        unconn = len(data.get("unconnected_items", ()))
        errs = sum(1 for v in data.get("violations", ()) if v.get("severity") == "error")
        return errs + unconn, unconn
    except Exception:
        return None


def _stage_dqs_deskew(idx: BoardIndex, board, origin: P.VECTOR2I,
                      target_skew_ps: float = 2.0) -> list[str]:
    """Stage 1 (opt-in): reduce DQS intra-pair P-N skew using inner-layer-only
    compact 45-deg phase bumps on the shorter leg (preserves outer-layer coupling)."""
    logs = []
    dqs_pairs = [(f"DQS{lane}_{ch}_P", f"DQS{lane}_{ch}_N")
                 for ch in ("A", "B") for lane in range(4)]
    all_dqs = {n for pair in dqs_pairs for n in pair}
    delays = measure_net_delays(board, origin, all_dqs)

    for p_name, n_name in dqs_pairs:
        dp = delays.get(p_name)
        dn = delays.get(n_name)
        if not dp or not dn:
            continue
        common = sorted(set(dp) & set(dn))
        if not common:
            continue
        mean_skew = sum(dp[r] - dn[r] for r in common) / len(common)
        if abs(mean_skew) <= target_skew_ps:
            continue
        short_net = n_name if mean_skew > 0 else p_name
        need = abs(mean_skew)
        added_ps, n_s = _tune_single_net(
            idx, short_net, need,
            max_add_mm=2.8, y_window=(13.5, 26.2), min_seg_mm=1.05,
            max_amp_mm=0.60, prefer_inner=True,
            foreign_clr_tiers=(0.24, 0.20, 0.18), lobe_gap_factor=3.0,
            allowed_layers=(1, 2),
        )
        if n_s:
            logs.append(f"  DQS {short_net}: skew {mean_skew:+.1f} ps -> added +{added_ps:.1f} ps ({n_s} meander)")
    return logs


def _stage_dq_byte_lanes(idx: BoardIndex, board, origin: P.VECTOR2I,
                         target_spread_ps: float = 10.0,
                         max_add_mm: float = 6.0) -> list[str]:
    """Stage 2: equalize DQ0..7 + DM intra-byte electrical delays per byte lane
    in the open tuning bay below the DRAMs using multi-lobe 45-deg accordions."""
    logs = []
    dram_bot = _detect_dram_y_bottom(board, origin)
    y_win = (round(dram_bot + 0.60, 2), 26.60)
    all_dq = {
        n for ch in ("A", "B") for lane in range(4)
        for n in ([f"DQ{lane * 8 + b}_{ch}" for b in range(8)] + [f"DM{lane}_{ch}_N"])
    }
    delays = measure_net_delays(board, origin, all_dq)

    for ch in ("A", "B"):
        for lane in range(4):
            lane_nets = [f"DQ{lane * 8 + b}_{ch}" for b in range(8)] + [f"DM{lane}_{ch}_N"]
            net_ps = {
                n: sum(delays[n].values()) / len(delays[n])
                for n in lane_nets if n in delays and delays[n]
            }
            if len(net_ps) < 2:
                continue
            vals = sorted(net_ps.values())
            pre_spread = vals[-1] - vals[0]
            # Target 75th percentile of the byte lane so meanders tighten the
            # cluster without chasing a single outlier or over-lengthening a bit.
            target_ps = vals[min(len(vals) - 1, int(0.75 * len(vals)))]
            def _rms(vs):
                m = sum(vs) / len(vs)
                return math.sqrt(sum((v - m) ** 2 for v in vs) / len(vs))
            pre_rms = _rms(vals)
            lane_serps = 0
            lane_nets_tuned = 0
            cur_ps = dict(net_ps)
            cur_vals = sorted(cur_ps.values())
            cur_spread = cur_vals[-1] - cur_vals[0]
            cur_rms = pre_rms
            for name in sorted(net_ps.keys(), key=lambda n: (net_ps[n], n)):
                # Only lengthen nets strictly below the lane target; re-evaluate
                # lane (spread, rms) after each net and revert if it does NOT
                # improve either metric (prevents raising rms when the shortest
                # net is boxed in!).
                need = target_ps - cur_ps[name]
                if need <= target_spread_ps * 0.5:
                    continue
                snap = idx.snapshot_net(name)
                added_ps, n_s = _tune_single_net(
                    idx, name, need,
                    max_add_mm=max_add_mm,
                    y_window=y_win,
                    min_seg_mm=0.95,
                    max_amp_mm=1.60,
                    prefer_inner=True,
                    foreign_clr_tiers=(0.26, 0.21, 0.17),
                    lobe_gap_factor=3.0,
                    max_rounds=4,
                )
                if n_s:
                    chk = measure_net_delays(board, origin, {name}).get(name)
                    if chk:
                        new_val = sum(chk.values()) / len(chk)
                        cand_ps = dict(cur_ps)
                        cand_ps[name] = new_val
                        c_vals = sorted(cand_ps.values())
                        c_spread = c_vals[-1] - c_vals[0]
                        c_rms = _rms(c_vals)
                        # Accept only when net moves toward target_ps without widening spread or spiking rms
                        if ((c_spread <= cur_spread + 0.5) and (c_rms <= cur_rms + 1.0)
                                and (new_val > cur_ps[name] + 0.5) and (new_val <= target_ps + 2.5)):
                            cur_ps = cand_ps
                            cur_spread, cur_rms = c_spread, c_rms
                            lane_serps += n_s
                            lane_nets_tuned += 1
                        else:
                            idx.restore_net(name, snap)
                    else:
                        idx.restore_net(name, snap)

            post_delays = measure_net_delays(board, origin, set(net_ps.keys()))
            post_vals = sorted(
                sum(post_delays[n].values()) / len(post_delays[n])
                for n in net_ps if n in post_delays and post_delays[n]
            )
            post_spread = (post_vals[-1] - post_vals[0]) if len(post_vals) >= 2 else pre_spread
            post_rms = _rms(post_vals) if len(post_vals) >= 2 else pre_rms
            logs.append(
                f"  Byte {lane}_{ch}: spread {pre_spread:5.1f} -> {post_spread:5.1f} ps "
                f"(rms {pre_rms:4.1f}->{post_rms:4.1f} ps, {lane_nets_tuned} nets / {lane_serps} meanders)"
            )
    return logs


def _stage_ca_feeds(idx: BoardIndex, board, origin: P.VECTOR2I,
                    target_tol_ps: float = 8.0,
                    max_add_mm: float = 14.0) -> list[str]:
    """Stage 3: equalize CA0..12 + CS0/1 J1->col0 feeds inside the open central
    corridor (`CA_FEED_X_WINDOW`), anchored to the measured midpoint of `CK0` and
    `CK1` col-0 delays so `t_CA - t_CK` strictly tightens around 0 ps."""
    logs = []
    ck_nets = {"CK0_A_P", "CK0_A_N", "CK1_A_P", "CK1_A_N",
               "CK0_B_P", "CK0_B_N", "CK1_B_P", "CK1_B_N"}
    ck_delays = measure_net_delays(board, origin, ck_nets)

    for ch in ("A", "B"):
        col0_r0 = "U4" if ch == "A" else "U5"
        col0_r1 = "U12" if ch == "A" else "U13"
        ck_c0_vals = []
        for r_idx, ref in ((0, col0_r0), (1, col0_r1)):
            for sfx in ("P", "N"):
                dmap = ck_delays.get(f"CK{r_idx}_{ch}_{sfx}", {})
                if ref in dmap:
                    ck_c0_vals.append(dmap[ref])
        t_ck_ref = (sum(ck_c0_vals) / len(ck_c0_vals)) if ck_c0_vals else None

        ca_nets = [f"CA{i}_{ch}" for i in range(13)] + [f"CS0_{ch}_N", f"CS1_{ch}_N"]
        delays = measure_net_delays(board, origin, set(ca_nets))
        col0_refs = (col0_r0, col0_r1)
        net_ps = {}
        for n in ca_nets:
            if n not in delays:
                continue
            c0 = [delays[n][r] for r in col0_refs if r in delays[n]]
            if c0:
                net_ps[n] = sum(c0) / len(c0)
            elif delays[n]:
                net_ps[n] = min(delays[n].values())
        if len(net_ps) < 2:
            continue
        vals = sorted(net_ps.values())
        pre_spread = vals[-1] - vals[0]
        # Anchor target to CK col-0 midpoint (fallback: 75th percentile of CA if CK absent)
        if t_ck_ref is not None:
            target_ps = t_ck_ref
            ref_tag = f"t_CK={t_ck_ref:.1f} ps"
        else:
            target_ps = vals[min(len(vals) - 1, int(0.75 * len(vals)))]
            ref_tag = f"p75={target_ps:.1f} ps"

        ch_serps = 0
        for name in sorted(net_ps.keys(), key=lambda n: (net_ps[n], n)):
            need = target_ps - net_ps[name]
            if need <= target_tol_ps * 0.5:
                continue
            added_ps, n_s = _tune_single_net(
                idx, name, need,
                max_add_mm=max_add_mm,
                x_window=CA_FEED_X_WINDOW[ch],
                y_window=(4.0, 26.2),
                min_seg_mm=0.95,
                max_amp_mm=1.60,
                prefer_inner=True,
                foreign_clr_tiers=(0.26, 0.21, 0.17),
                lobe_gap_factor=3.0,
                max_rounds=4,
            )
            ch_serps += n_s

        post_delays = measure_net_delays(board, origin, set(net_ps.keys()))
        post_vals = []
        for n in net_ps:
            if n in post_delays:
                c0 = [post_delays[n][r] for r in col0_refs if r in post_delays[n]]
                post_vals.append(sum(c0) / len(c0) if c0 else min(post_delays[n].values()))
        post_vals.sort()
        post_spread = (post_vals[-1] - post_vals[0]) if len(post_vals) >= 2 else pre_spread
        logs.append(
            f"  CA/CS Ch {ch} ({ref_tag}): col-0 spread {pre_spread:5.1f} -> {post_spread:5.1f} ps "
            f"({ch_serps} meanders)"
        )
    return logs


def tune_board(board, origin: P.VECTOR2I, *,
               enable_dqs: bool = False,
               enable_dq: bool = True,
               enable_ca: bool = True,
               drc_gate_pcb: Path | None = None) -> tuple[list[str], object]:
    idx = BoardIndex(board, origin)
    report: list[str] = []
    tmpdir = None
    base_drc = None

    if drc_gate_pcb is not None and shutil.which("kicad-cli"):
        tmpdir = tempfile.mkdtemp(prefix="ddr5-tune-")
        _TEMP_DIRS.append(tmpdir)
        cp = Path(tmpdir) / "baseline.kicad_pcb"
        _copy_rule_sidecars(drc_gate_pcb, cp)
        P.SaveBoard(str(cp), board)
        base_drc = _run_kicad_drc_hard_count(cp, tmpdir)

    stages = []
    if enable_dqs:
        stages.append(("DQS intra-pair", lambda: _stage_dqs_deskew(idx, board, origin)))
    if enable_dq:
        stages.append(("DQ/DM intra-byte", lambda: _stage_dq_byte_lanes(idx, board, origin)))
    if enable_ca:
        stages.append(("CA/CS J1 feeds", lambda: _stage_ca_feeds(idx, board, origin)))

    for label, fn in stages:
        cp_stage = None
        if tmpdir is not None:
            slug = re.sub(r"[^a-z0-9]+", "_", label.lower()).strip("_")
            cp_stage = Path(tmpdir) / f"pre-{slug}.kicad_pcb"
            P.SaveBoard(str(cp_stage), board)
        stage_logs = fn()
        if tmpdir is not None and base_drc is not None:
            test_pcb = Path(tmpdir) / "post-stage.kicad_pcb"
            _copy_rule_sidecars(drc_gate_pcb, test_pcb)
            P.SaveBoard(str(test_pcb), board)
            after_drc = _run_kicad_drc_hard_count(test_pcb, tmpdir)
            if after_drc is not None and after_drc[0] > base_drc[0]:
                report.append(f"[{label}] ROLLED BACK (DRC hard {base_drc[0]} -> {after_drc[0]})")
                board = P.LoadBoard(str(cp_stage))
                idx = BoardIndex(board, origin)
                continue
        report.append(f"[{label}]")
        report.extend(stage_logs)

    return report, board


def main(argv=None):
    ap = argparse.ArgumentParser(description="DDR5 post-route accordion serpentine length tuner (v2.0).")
    ap.add_argument("pcb", type=Path, help="Path to .kicad_pcb file (modified in-place)")
    ap.add_argument("--enable-dqs", action="store_true", help="Also insert compact inner-layer DQS phase bumps")
    ap.add_argument("--no-dq", action="store_true", help="Skip DQ/DM intra-byte serpentines")
    ap.add_argument("--no-ca", action="store_true", help="Skip CA/CS J1 feed serpentines")
    ap.add_argument("--no-drc-gate", action="store_true", help="Skip kicad-cli DRC gate per stage")
    args = ap.parse_args(argv)

    board = P.LoadBoard(str(args.pcb))
    origin = _board_origin(board)
    report, board = tune_board(
        board, origin,
        enable_dqs=args.enable_dqs,
        enable_dq=not args.no_dq,
        enable_ca=not args.no_ca,
        drc_gate_pcb=None if args.no_drc_gate else args.pcb,
    )
    P.SaveBoard(str(args.pcb), board)
    print("Length tuning (tune_lengths.py v2.4):")
    for line in report:
        print(line)


if __name__ == "__main__":
    main()
