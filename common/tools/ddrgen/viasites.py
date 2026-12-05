"""Fan-out via sites for BGA packages, including back to back pairs.

Every ball that needs a via gets one of the interstitial sites diagonal to it
(0.4 mm, 0.4 mm away at 0.8 mm pitch). A site holds one through via, so it
belongs to a single net; balls of the same net (front or back) may share it.
Signals are matched first (Hopcroft-Karp style augmenting paths), with a
preference order per ball; supply balls then take a free site or share one of
their own net.

Positions are in board millimetres. Sites are keyed by their rounded position.
"""

from collections import defaultdict


def _key(x, y):
    return (round(x, 3), round(y, 3))


def candidate_sites(x, y, pitch=0.8, present=None):
    """The four diagonal sites, plus the sites one and a half pitches away along
    a row or column when no ball sits in between (field edge, depopulated
    centre columns)."""
    h = pitch / 2
    out = [_key(x + sx * h, y + sy * h) for sx in (1, -1) for sy in (1, -1)]
    if present is not None:
        for sx in (1, -1):
            if _key(x + sx * pitch, y) not in present:
                out += [_key(x + sx * 3 * h, y + sy * h) for sy in (1, -1)]
        for sy in (1, -1):
            if _key(x, y + sy * pitch) not in present:
                out += [_key(x + sx * h, y + sy * 3 * h) for sx in (1, -1)]
    return out


def dogbone(x, y, site, pitch=0.8):
    """Track points from a ball to its site: straight for a diagonal site, an L
    through the empty ball position for a long one (the straight line would pass
    the diagonal via in between)."""
    dx, dy = site[0] - x, site[1] - y
    if abs(dx) < pitch * 0.75 and abs(dy) < pitch * 0.75:
        return [(x, y), site]
    if abs(dx) > abs(dy):
        mid = (round(x + pitch * (1 if dx > 0 else -1), 4), y)
    else:
        mid = (x, round(y + pitch * (1 if dy > 0 else -1), 4))
    return [(x, y), mid, site]


def assign(balls, supply_nets, prefer=None, blocked=(), long_ok=None):
    """balls: list of (side, ref, ball, x, y, net). prefer(ball_tuple, site) -> cost
    (lower first). blocked: sites that may not be used. The long sites (1.5
    pitches) come after the diagonal ones whatever prefer says.

    Returns (assignment {(side, ref, ball): site}, site_net {site: net}, failed [ball tuples])."""
    blocked = set(blocked)
    present = {_key(b[3], b[4]) for b in balls}
    site_net = {}
    asg = {}
    # every ball is matched first (supplies too, so the boxed in ones get a site);
    # supply balls that lose keep the sharing fallback below
    sig = list(balls)
    sup = []

    def cands(b):
        far = lambda s: abs(s[0] - b[3]) + abs(s[1] - b[4]) > 0.81 + 1e-6
        cs = [s for s in candidate_sites(b[3], b[4], present=present) if s not in blocked
              and (not far(s) or long_ok is None or long_ok(b, s))]
        cs.sort(key=lambda s: (far(s), prefer(b, s) if prefer else 0))
        return cs

    # signals: balls of the same net that share a position (front and back of a
    # mirrored pair) form one demand
    groups = defaultdict(list)
    for b in sig:
        groups[(b[5], _key(b[3], b[4]))].append(b)
    demands = list(groups.values())
    dc = [cands(g[0]) for g in demands]
    owner = {}          # site -> demand index

    def try_assign(d, seen):
        for s in dc[d]:
            if s in seen:
                continue
            seen.add(s)
            if s not in owner or try_assign(owner[s], seen):
                owner[s] = d
                return True
        return False

    failed = []
    # most constrained first
    for d in sorted(range(len(demands)), key=lambda d: len(dc[d])):
        if not try_assign(d, set()):
            if demands[d][0][5] in supply_nets:
                sup += demands[d]
            else:
                failed += demands[d]
    for s, d in owner.items():
        site_net[s] = demands[d][0][5]
        for b in demands[d]:
            asg[b[:3]] = s
    # supplies: share a site of the same net when one is adjacent, else take a free one
    for b in sorted(sup, key=lambda b: (b[5], b[0])):
        cs = cands(b)
        same = [s for s in cs if site_net.get(s) == b[5]]
        free = [s for s in cs if s not in site_net]
        if same:
            asg[b[:3]] = same[0]
        elif free:
            asg[b[:3]] = free[0]
            site_net[free[0]] = b[5]
        else:
            failed.append(b)
    # a supply ball boxed in by signal vias joins a neighbour ball of its own net
    # on the same side with a straight track (the value is then a ball position)
    by_pos = {(b[0], b[1], _key(b[3], b[4])): b for b in balls}
    still = []
    for b in failed:
        if b[5] not in supply_nets:
            still.append(b)
            continue
        link = None
        for dx, dy in ((0.8, 0), (-0.8, 0), (0, 0.8), (0, -0.8)):
            nb = by_pos.get((b[0], b[1], _key(b[3] + dx, b[4] + dy)))
            if nb and nb[5] == b[5] and nb[:3] in asg:
                link = ("ball", _key(nb[3], nb[4]))
                break
        if link:
            asg[b[:3]] = link
        else:
            still.append(b)
    return asg, site_net, still
