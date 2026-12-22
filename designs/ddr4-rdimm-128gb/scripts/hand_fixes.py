"""Hand fixes of the accepted board, applied after route.py --tune (routing
variant RDIMM_DETOUR_CA=1.25,2.5,0.5) and edge_nudge, before merge_parallel:
three local SI repairs that the automatic passes could not make.

  * QA_C1: the In3 run lands on the second via, the first via and its In8
    link over the merged antipad void go (si_audit check 1).
  * SA1: the In8 run leaves the SPD via cluster straight down before turning
    west (check 1 void run).
  * DQS0_N: the In3 run moves 0.5 mm away from the In4 fill cut, same length
    (check 8a).

Usage: hand_fixes.py <in.kicad_pcb> <out.kicad_pcb>"""
import sys, pcbnew as P
NM = 1e6; OX = 50
b = P.LoadBoard(sys.argv[1])
def v(x, y): return P.VECTOR2I(int(round((x + OX) * NM)), int(round((y + OY) * NM)))
OY = 50
def same(p, x, y): return abs(p.x - (x + OX) * NM) < 2000 and abs(p.y - (y + OY) * NM) < 2000
def dele(net, lid, a, c):
    for t in list(b.GetTracks()):
        if t.Type() == P.PCB_TRACE_T and t.GetNetname() == net and t.GetLayer() == lid:
            s, e = t.GetStart(), t.GetEnd()
            if (same(s, *a) and same(e, *c)) or (same(s, *c) and same(e, *a)):
                w = t.GetWidth(); ni = t.GetNet(); b.Delete(t); return w, ni
    raise SystemExit("missing %s %s %s" % (net, a, c))
def add(lid, ni, w, pts):
    for p, q in zip(pts, pts[1:]):
        t = P.PCB_TRACK(b); t.SetStart(v(*p)); t.SetEnd(v(*q)); t.SetLayer(lid); t.SetWidth(w); t.SetNet(ni); b.Add(t)
def delvia(net, x, y):
    for t in list(b.GetTracks()):
        if t.Type() == P.PCB_VIA_T and t.GetNetname() == net and same(t.GetPosition(), x, y):
            b.Delete(t); return
    raise SystemExit("missing via")
# QA_C1: In3 lands on the second via, the first via and its In8 link go
w, ni = dele('QA_C1', P.In4_Cu, (30.35, 15.65), (30.35, 18.4))
add(P.In4_Cu, ni, w, [(30.65, 16.0), (30.35, 16.3), (30.35, 18.4)])
dele('QA_C1', P.In9_Cu, (30.35, 15.75), (30.8, 16.2))
dele('QA_C1', P.In9_Cu, (30.35, 15.75), (30.35, 15.65))
delvia('QA_C1', 30.35, 15.65)
# SA1: leave the via cluster straight down before turning west
chain = [(126.85, 27.9), (126.8, 27.95), (126.8, 28.0), (126.7, 28.1), (126.65, 28.1), (126.6, 28.15),
         (126.55, 28.15), (126.35, 28.35), (126.3, 28.35), (126.25, 28.4), (79.85, 28.4)]
for p, q in zip(chain, chain[1:]):
    w, ni = dele('SA1', P.In9_Cu, p, q)
add(P.In9_Cu, ni, w, [(126.85, 27.9), (126.85, 28.35), (126.8, 28.4), (79.85, 28.4)])
# DQS0_N: away from the In4 fill cut, same length
chain = [(1.5, 16.85), (1.5, 16.65), (1.55, 16.6), (1.55, 16.55), (1.65, 16.45), (1.65, 16.4), (1.7, 16.35),
         (1.7, 16.25), (1.75, 16.2), (1.75, 16.0), (1.8, 15.95), (1.8, 15.45), (2.8, 14.45)]
for p, q in zip(chain, chain[1:]):
    w, ni = dele('DQS0_N', P.In4_Cu, p, q)
add(P.In4_Cu, ni, w, [(1.5, 16.85), (2.0, 16.35), (2.0, 15.25), (2.8, 14.45)])
P.SaveBoard(sys.argv[2], b)
print("manual fix saved")
