"""Initial FBGA escape and reference planes for the DDR5 placement draft."""

from collections import defaultdict

import pcbnew as P

import design as D

_VIA_OFFSET = P.FromMM(0.4)
_VIA_DIAMETER = P.FromMM(0.4)
_VIA_DRILL = P.FromMM(0.2)
_TRACK_WIDTH = P.FromMM(0.10)
_PLANE_LAYERS = {"GND": (P.In1_Cu, P.In5_Cu, P.In8_Cu), "VDD": (P.In3_Cu,), "VDDQ": (P.In6_Cu,), "VPP": (P.In4_Cu,)}


def _track(board, pad, end):
    track = P.PCB_TRACK(board)
    track.SetNet(pad.GetNet())
    track.SetLayer(P.B_Cu if pad.IsOnLayer(P.B_Cu) else P.F_Cu)
    track.SetWidth(_TRACK_WIDTH)
    track.SetStart(pad.GetPosition())
    track.SetEnd(P.VECTOR2I(*end))
    board.Add(track)


def _via(board, net, xy):
    via = P.PCB_VIA(board)
    via.SetPosition(P.VECTOR2I(*xy))
    via.SetLayerPair(P.F_Cu, P.B_Cu)
    via.SetWidth(_VIA_DIAMETER)
    via.SetDrill(_VIA_DRILL)
    via.SetNet(net)
    board.Add(via)


def _connected(pad):
    return pad.GetNetCode() > 0 and not pad.GetNetname().startswith("unconnected-")


def _via_sites(board, x):
    groups = defaultdict(list)
    for footprint in board.GetFootprints():
        if not footprint.GetValue() == D.X8.MPN or footprint.GetPosition().x != x:
            continue
        for pad in footprint.Pads():
            if _connected(pad):
                point = pad.GetPosition()
                groups[point.x, point.y, pad.GetNetCode()].append(pad)
    options = [
        [(x + dx, y + dy) for dx in (-_VIA_OFFSET, _VIA_OFFSET) for dy in (-_VIA_OFFSET, _VIA_OFFSET)]
        for x, y, _ in groups
    ]
    allocated = {}

    def allocate(group, seen):
        for site in options[group]:
            if site in seen:
                continue
            seen.add(site)
            if site not in allocated or allocate(allocated[site], seen):
                allocated[site] = group
                return True
        return False

    for group in range(len(groups)):
        if not allocate(group, set()):
            raise ValueError(f"No escape site for {list(groups.values())[group][0].GetNumber()} at x={P.ToMM(x)}")
    pads_by_group = list(groups.values())
    for site, group in sorted(allocated.items()):
        pads = pads_by_group[group]
        _via(board, pads[0].GetNet(), site)
        for pad in pads:
            _track(board, pad, site)


def _ground_contacts(board, point):
    contacts = defaultdict(list)
    for pad in board.FindFootprintByReference("J1").Pads():
        if pad.GetNetname() == "GND":
            contacts[pad.GetPosition().x].append(pad)
    y = point(0, 27.35).y
    for x, pads in sorted(contacts.items()):
        site = (x, y)
        _via(board, pads[0].GetNet(), site)
        for pad in pads:
            _track(board, pad, site)


def _passive_plane_stubs(board):
    sites = defaultdict(list)
    for footprint in board.GetFootprints():
        ref = footprint.GetReference()
        decoupling = ref.startswith("C") and 1 <= int(ref[1:]) <= 80
        zq = ref.startswith("R") and 1 <= int(ref[1:]) <= 16
        if not (decoupling or zq):
            continue
        center = footprint.GetPosition()
        for pad in footprint.Pads():
            net = pad.GetNetname()
            if net not in _PLANE_LAYERS:
                continue
            point = pad.GetPosition()
            ox = P.FromMM(0.75) if point.x > center.x else -P.FromMM(0.75)
            oy = P.FromMM(0.75) if point.y > center.y else -P.FromMM(0.75)
            x, y = (point.x, point.y + oy) if decoupling else (point.x + ox, point.y)
            sites[x, y, net].append(pad)
    for (x, y, _), pads in sorted(sites.items()):
        site = x, y
        _via(board, pads[0].GetNet(), site)
        for pad in pads:
            _track(board, pad, site)


def _planes(board, point):
    for name, layers in _PLANE_LAYERS.items():
        for layer in layers:
            zone = P.ZONE(board)
            zone.SetLayer(layer)
            zone.SetNet(board.FindNet(name))
            zone.SetZoneName(name)
            zone.SetLocalClearance(P.FromMM(0.13))
            zone.SetMinThickness(P.FromMM(0.10))
            zone.SetPadConnection(P.ZONE_CONNECTION_FULL)
            outline = zone.Outline()
            outline.NewOutline()
            # Outer reference GND planes extend to y=28.55 mm (0.10 mm above J1
            # gold finger tops at 28.65 mm) to minimize the unreferenced J1 stub.
            y_bot = 28.55 if layer in (P.In1_Cu, P.In8_Cu) else 27.8
            for xy in ((0, 0), (D.CARD_W, 0), (D.CARD_W, y_bot), (0, y_bot)):
                corner = point(*xy)
                outline.Append(corner.x, corner.y)
            board.Add(zone)


def route(board, point):
    for positions in D.LANE_X.values():
        for x in positions:
            _via_sites(board, point(x, 0).x)
    _ground_contacts(board, point)
    _passive_plane_stubs(board)
    _planes(board, point)
