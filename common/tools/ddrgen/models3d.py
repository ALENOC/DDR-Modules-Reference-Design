"""STEP models of the packages the KiCad libraries do not have.

Small writer for solids with flat faces (AP214, one colour per solid) and the package
shapes built on it, taken from the same ball and pad tables as the footprints. Files go
to common/kicad/3dmodels. Heights: DDR5 DRAM 0.93 mm with 0.38 mm standoff and 0.48 mm
balls from the SK hynix drawing. The other heights are nominal values for the package
type (3DS DRAM and register 1.20 mm, PMIC 0.75 mm, hub 0.80 mm, inductor 1.20 mm): use
the vendor drawing for a mechanical sign-off.

Usage: python3 -m ddrgen.models3d"""
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "kicad"
OUT = ROOT / "3dmodels"
URI = "${KIPRJMOD}/../../../common/kicad/3dmodels/"

MOLD, LAMINATE = (0.13, 0.13, 0.14), (0.10, 0.22, 0.13)
SOLDER, MARK, FERRITE = (0.80, 0.80, 0.82), (0.72, 0.72, 0.72), (0.30, 0.31, 0.33)


def prism(poly, z0, z1, colour):
    """Solid between two heights over a counter-clockwise polygon."""
    n = len(poly)
    pts = [(x, y, z0) for x, y in poly] + [(x, y, z1) for x, y in poly]
    faces = [list(range(n))[::-1], list(range(n, 2 * n))]
    faces += [[i, (i + 1) % n, n + (i + 1) % n, n + i] for i in range(n)]
    return pts, faces, colour


def box(x0, y0, x1, y1, z0, z1, colour):
    return prism([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1, colour)


def disc(x, y, r, z0, z1, colour, n=12):
    return prism([(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)],
                 z0, z1, colour)


def ball(x, y, r, z0, z1, colour, n=10):
    """Barrel shaped solder joint: two cone frusta around the widest section."""
    rings = [(0.72 * r, z0), (r, 0.5 * (z0 + z1)), (0.72 * r, z1)]
    pts = [(x + q * math.cos(2 * math.pi * k / n), y + q * math.sin(2 * math.pi * k / n), z) for q, z in rings for k in range(n)]
    faces = [list(range(n))[::-1], list(range(2 * n, 3 * n))]
    for a in (0, n):
        faces += [[a + k, a + (k + 1) % n, a + n + (k + 1) % n, a + n + k] for k in range(n)]
    return pts, faces, colour


def write_step(path, name, solids):
    L = []

    def add(s):
        L.append(s)
        return "#%d" % len(L)

    def vec(v):
        return "(%s)" % ",".join("%.6f" % c for c in v)
    app = add("APPLICATION_CONTEXT('automotive design')")
    add("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,%s)" % app)
    pctx = add("PRODUCT_CONTEXT('',%s,'mechanical')" % app)
    prod = add("PRODUCT('%s','%s','',(%s))" % (name, name, pctx))
    add("PRODUCT_RELATED_PRODUCT_CATEGORY('part','',(%s))" % prod)
    form = add("PRODUCT_DEFINITION_FORMATION('','',%s)" % prod)
    dctx = add("PRODUCT_DEFINITION_CONTEXT('part definition',%s,'design')" % app)
    pdef = add("PRODUCT_DEFINITION('design','',%s,%s)" % (form, dctx))
    shape = add("PRODUCT_DEFINITION_SHAPE('','',%s)" % pdef)
    mm = add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))")
    rad = add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))")
    sr = add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())")
    unc = add("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-05),%s,'distance_accuracy_value','')" % mm)
    ctx = add("(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((%s)) "
              "GLOBAL_UNIT_ASSIGNED_CONTEXT((%s,%s,%s)) REPRESENTATION_CONTEXT('',''))" % (unc, mm, rad, sr))
    origin = add("AXIS2_PLACEMENT_3D('',%s,%s,%s)" % (add("CARTESIAN_POINT('',(0.,0.,0.))"),
                                                      add("DIRECTION('',(0.,0.,1.))"), add("DIRECTION('',(1.,0.,0.))")))
    breps, styles, colours = [], [], {}
    for pts, faces, col in solids:
        cp = [add("CARTESIAN_POINT('',%s)" % vec(p)) for p in pts]
        vp = [add("VERTEX_POINT('',%s)" % c) for c in cp]
        edges, out = {}, []

        def edge(a, b):
            if (b, a) in edges:
                return add("ORIENTED_EDGE('',*,*,%s,.F.)" % edges[b, a])
            if (a, b) not in edges:
                d = [q - p for p, q in zip(pts[a], pts[b])]
                n = math.sqrt(sum(c * c for c in d))
                v = add("VECTOR('',%s,%.6f)" % (add("DIRECTION('',%s)" % vec([c / n for c in d])), n))
                edges[a, b] = add("EDGE_CURVE('',%s,%s,%s,.T.)" % (vp[a], vp[b], add("LINE('',%s,%s)" % (cp[a], v))))
            return add("ORIENTED_EDGE('',*,*,%s,.T.)" % edges[a, b])
        for f in faces:
            u = [q - p for p, q in zip(pts[f[0]], pts[f[1]])]
            w = [q - p for p, q in zip(pts[f[0]], pts[f[2]])]
            nrm = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
            ln, lu = math.sqrt(sum(c * c for c in nrm)), math.sqrt(sum(c * c for c in u))
            ax = add("AXIS2_PLACEMENT_3D('',%s,%s,%s)" % (cp[f[0]], add("DIRECTION('',%s)" % vec([c / ln for c in nrm])),
                                                          add("DIRECTION('',%s)" % vec([c / lu for c in u]))))
            loop = add("EDGE_LOOP('',(%s))" % ",".join(edge(a, b) for a, b in zip(f, f[1:] + f[:1])))
            out.append(add("ADVANCED_FACE('',(%s),%s,.T.)" % (add("FACE_OUTER_BOUND('',%s,.T.)" % loop), add("PLANE('',%s)" % ax))))
        b = add("MANIFOLD_SOLID_BREP('',%s)" % add("CLOSED_SHELL('',(%s))" % ",".join(out)))
        breps.append(b)
        if col not in colours:
            c = add("COLOUR_RGB('',%.3f,%.3f,%.3f)" % col)
            fill = add("FILL_AREA_STYLE('',(%s))" % add("FILL_AREA_STYLE_COLOUR('',%s)" % c))
            side = add("SURFACE_SIDE_STYLE('',(%s))" % add("SURFACE_STYLE_FILL_AREA(%s)" % fill))
            colours[col] = add("PRESENTATION_STYLE_ASSIGNMENT((%s))" % add("SURFACE_STYLE_USAGE(.BOTH.,%s)" % side))
        styles.append(add("STYLED_ITEM('',(%s),%s)" % (colours[col], b)))
    rep = add("ADVANCED_BREP_SHAPE_REPRESENTATION('%s',(%s),%s)" % (name, ",".join([origin] + breps), ctx))
    add("SHAPE_DEFINITION_REPRESENTATION(%s,%s)" % (shape, rep))
    add("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(%s),%s)" % (",".join(styles), ctx))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('%s'),'2;1');\nFILE_NAME('%s','',(''),(''),'ddrgen','','');\n"
                    "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n" % (name, path.name)
                    + "\n".join("#%d=%s;" % (i, s) for i, s in enumerate(L, 1)) + "\nENDSEC;\nEND-ISO-10303-21;\n")


def bga(table, height, standoff, ball_d, strip=None):
    """BGA package on its footprint: y is mirrored because KiCad boards count y downwards."""
    w, h = table.BODY_WIDTH / 2, table.BODY_HEIGHT / 2
    s = [box(-w, -h, w, h, standoff, standoff + 0.16, LAMINATE), box(-w, -h, w, h, standoff + 0.16, height, MOLD)]
    for b in table.BALLS:
        x, y = table.ball_offset(b)
        s.append(ball(x, -y, ball_d / 2, 0.0, standoff, SOLDER))
    if strip:
        s.append(box(-strip / 2, -h, strip / 2, h, standoff - 0.10, standoff, MOLD))
    s.append(disc(-w + 0.75, h - 0.75, 0.25, height, height + 0.005, MARK, 20))       # A1 index mark
    return s


def leadless(mod, w, h, height, pin1):
    """QFN or DFN: body plus the land pattern pads, clipped to the body, as terminals."""
    s = [box(-w / 2, -h / 2, w / 2, h / 2, 0.02, height, MOLD)]
    for x, y, a, b in re.findall(r'\(pad "\d+" smd rect \(at ([-\d.]+) ([-\d.]+)\) \(size ([\d.]+) ([\d.]+)\)', mod.read_text()):
        x, y, a, b = float(x), -float(y), float(a) / 2, float(b) / 2
        x0, x1, y0, y1 = max(x - a, -w / 2), min(x + a, w / 2), max(y - b, -h / 2), min(y + b, h / 2)
        if x1 - x0 > 0.05 and y1 - y0 > 0.05:
            s.append(box(x0, y0, x1, y1, 0.0, 0.02, SOLDER))
    s.append(disc(pin1[0], pin1[1], 0.15, height, height + 0.005, MARK, 20))
    return s


def main():
    from ddrgen.pinouts import ddr4_rcd02_253, ddr4_x4_3DS, ddr5_x8_fbga82
    fp5 = ROOT / "footprints" / "ddr5_modules.pretty"
    models = {
        "DDR5_FBGA-82_9x11.3mm_P0.8mm": bga(ddr5_x8_fbga82, 0.93, 0.38, 0.48, strip=0.70),
        "RTQ5132_WQFN-28_3x4mm": leadless(fp5 / "RTQ5132_WQFN-28_3x4mm.kicad_mod", 3.0, 4.0, 0.75, (-1.1, 1.6)),
        "SPD5118_DFN-8-1EP_2x3mm_P0.5mm": leadless(fp5 / "SPD5118_DFN-8-1EP_2x3mm_P0.5mm.kicad_mod", 2.0, 3.0, 0.80, (-0.7, -1.2)),
        "L_Taiyo-Yuden_MD-3030": [box(-1.5, -1.5, 1.5, 1.5, 0.05, 1.20, FERRITE), box(-1.5, -1.3, -0.6, 1.3, 0.0, 0.05, SOLDER),
                                  box(0.6, -1.3, 1.5, 1.3, 0.0, 0.05, SOLDER)],
        "FBGA-78_8x12mm_P0.8mm": bga(ddr4_x4_3DS, 1.20, 0.34, 0.45),
        "FBGA-253_8x13.5mm_P0.5x0.65mm": bga(ddr4_rcd02_253, 1.20, 0.22, 0.30),
    }
    for name, solids in models.items():
        write_step(OUT / (name + ".step"), name, solids)
        print("%s.step: %d solids" % (name, len(solids)))


def attach(board):
    """Give every footprint that has a model here that model; returns the count."""
    import pcbnew as P
    n = 0
    for fp in board.GetFootprints():
        name = str(fp.GetFPID().GetLibItemName())
        if (OUT / (name + ".step")).exists():
            fp.Models().clear()
            m = P.FP_3DMODEL()
            m.m_Filename = URI + name + ".step"
            fp.Models().push_back(m)
            n += 1
    return n


if __name__ == "__main__":
    main()
