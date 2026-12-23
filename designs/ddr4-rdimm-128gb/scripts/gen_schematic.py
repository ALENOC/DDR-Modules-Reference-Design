"""Generate the hierarchical KiCad schematic for the DDR4 RDIMM 128GB.

Every connection is made with a short wire and a global label carrying the net
name, so the drawing is regular and the netlist is exactly the one in design.py.
"""

import datetime
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
import project  # noqa: E402

sys.path.insert(0, project.DDRGEN)
from ddrgen.kicad import extract_block, num, parse, q, symbol_pins, uid  # noqa: E402
from ddrgen.symbols import dram_x4_symbol, rcd02_symbol, spd_symbol  # noqa: E402
from ddrgen.pinouts import ddr4_rcd02_253 as RCD02  # noqa: E402

HW = project.HW
SYMLIB = os.path.join(D.REPO, "common", "kicad", "symbols", "ddr_modules.kicad_sym")
STOCK = "/usr/share/kicad/symbols"
DATE = datetime.date.today().isoformat()
ROOT_UUID = uid(D.PROJECT, "root")

SHEETS = [
    ("connector", "Card edge connector J1", "A1"),
    ("rcd", "Register clock driver U1", "A1"),
    ("dram_0_17", "DRAM chips U16-U33", "A1"),
    ("dram_18_35", "DRAM chips U34-U51", "A1"),
    ("spd_power", "SPD EEPROM U15 and power flags", "A3"),
]
PAPER = {"A1": (841, 594), "A2": (594, 420), "A3": (420, 297), "A4": (297, 210)}
G = 2.54
INTERSHEET_REFS = "${INTERSHEET_REFS}"
PWR_IDX = {n: i + 1 for i, n in enumerate(D.POWER_NETS)}
# QVREFCA is driven by a register output: a power flag there would be a second driver
FLAG_NETS = [n for n in D.POWER_NETS if n != "QVREFCA"]

def snap(v):
    return round(v / 1.27) * 1.27


_lib_cache = {}


def lib_symbol(lib_id):
    """Return (embedded text, parsed node) for a lib_id like 'ddr_modules:DDR4RCD02'."""
    if lib_id in _lib_cache:
        return _lib_cache[lib_id]
    lib, name = lib_id.split(":")
    path = SYMLIB if lib == "ddr_modules" else os.path.join(STOCK, lib + ".kicad_sym")
    text = open(path).read()
    block = extract_block(text, f'(symbol "{name}"')
    block = block.replace(f'(symbol "{name}"', f'(symbol "{lib_id}"', 1)
    node = parse(block)
    _lib_cache[lib_id] = (block, node)
    return _lib_cache[lib_id]


def unit_rect(node, unit):
    """Bounding box of one unit sub-symbol: (minx, miny, maxx, maxy)."""
    name = node[1].split(":")[-1]
    for sub in node:
        if isinstance(sub, list) and sub[0] == "symbol" and sub[1] in (f"{name}_{unit}_1", f"{name}_0_1"):
            for g in sub:
                if isinstance(g, list) and g[0] == "rectangle":
                    s = [float(v) for v in g[1][1:3]]
                    e = [float(v) for v in g[2][1:3]]
                    return min(s[0], e[0]), min(s[1], e[1]), max(s[0], e[0]), max(s[1], e[1])
    return -2.54, -5.08, 2.54, 5.08


class Sheet:
    def __init__(self, key, title, paper):
        self.key, self.title, self.paper = key, title, paper
        self.uuid = uid(D.PROJECT, "sheet", key)
        self.items = []
        self.libs = set()
        self.path = f"/{ROOT_UUID}/{self.uuid}"

    def label(self, net, x, y, direction):
        ang, just = {"L": (180, "right"), "R": (0, "left"), "U": (90, "left"), "D": (270, "right")}[direction]
        u = uid(self.key, "gl", net, num(x), num(y))
        self.items.append(
            f'(global_label {q(net)} (shape passive) (at {num(x)} {num(y)} {ang}) (fields_autoplaced yes) '
            f'(effects (font (size 1.27 1.27)) (justify {just})) (uuid {q(u)}) '
            f'(property "Intersheetrefs" {q(INTERSHEET_REFS)} (at {num(x)} {num(y)} 0) '
            f'(effects (font (size 1.27 1.27)) (hide yes))))')

    def wire(self, x0, y0, x1, y1):
        u = uid(self.key, "w", num(x0), num(y0), num(x1), num(y1))
        self.items.append(f'(wire (pts (xy {num(x0)} {num(y0)}) (xy {num(x1)} {num(y1)})) '
                          f'(stroke (width 0) (type default)) (uuid {q(u)}))')

    def noconnect(self, x, y):
        self.items.append(f'(no_connect (at {num(x)} {num(y)}) (uuid {q(uid(self.key, "nc", num(x), num(y)))}))')

    def text(self, s, x, y, size=2.0):
        self.items.append(f'(text {q(s)} (exclude_from_sim no) (at {num(x)} {num(y)} 0) '
                          f'(effects (font (size {size} {size})) (justify left)) '
                          f'(uuid {q(uid(self.key, "t", s[:40], x, y))}))')

    def place(self, part, x, y, unit=1, value=None, nets=None, rot=0):
        """Place one unit of a part and wire every pin to a label (or a no-connect)."""
        x, y = snap(x), snap(y)
        block, node = lib_symbol(part.lib_id)
        self.libs.add(part.lib_id)
        pins = [p for p in symbol_pins(node) if p[0] in (0, unit)]
        u = uid(self.key, "sym", part.ref, unit)
        rect = unit_rect(node, unit)
        ref_y = y - rect[3] - 2.54
        val_y = y - rect[1] + 2.54
        if part.lib_id.startswith("Device:"):
            ref_y, val_y = y - 1.27, y + 1.27
            rx = x + 2.54
        else:
            rx = x
        props = [
            f'(property "Reference" {q(part.ref)} (at {num(rx)} {num(ref_y)} 0) '
            f'(effects (font (size 1.27 1.27)){" (justify left)" if rx != x else ""}))',
            f'(property "Value" {q(value or part.value)} (at {num(rx)} {num(val_y)} 0) '
            f'(effects (font (size 1.27 1.27)){" (justify left)" if rx != x else ""}))',
            f'(property "Footprint" {q(part.footprint)} (at {num(x)} {num(y)} 0) '
            f'(effects (font (size 1.27 1.27)) (hide yes)))',
            f'(property "Datasheet" "" (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))',
        ]
        if part.mpn:
            props.append(f'(property "MPN" {q(part.mpn)} (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
        if part.note:
            props.append(f'(property "Note" {q(part.note)} (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
        pin_items = " ".join(f'(pin {q(p[1])} (uuid {q(uid(u, "pin", p[1]))}))' for p in pins)
        self.items.append(
            f'(symbol (lib_id {q(part.lib_id)}) (at {num(x)} {num(y)} {rot}) (unit {unit}) '
            f'(exclude_from_sim no) (in_bom yes) (on_board yes) (dnp {"yes" if part.dnp else "no"}) '
            f'(uuid {q(u)}) ' + " ".join(props) + " " + pin_items +
            f' (instances (project {q(D.PROJECT)} (path {q(self.path)} (reference {q(part.ref)}) (unit {unit})))))')
        done = set()
        for i, (_, pnum, pname, px, py, ang, etype) in enumerate(pins):
            cx, cy = x + px, y - py
            key = (round(cx, 3), round(cy, 3))
            net = (nets or part.pins).get(pnum)
            if key in done:
                continue
            done.add(key)
            if net is None:
                if etype != "no_connect":
                    self.noconnect(cx, cy)
                continue
            d = {0: (-G, 0, "L"), 180: (G, 0, "R"), 90: (0, G, "D"), 270: (0, -G, "U")}[ang]
            # no wire: KiCad resolves each pin's net from the global label placed
            # directly at the pin position, so stacked units never share a wire
            # start or endpoint and the wrong label can't bleed across units.
            self.label(net, cx, cy, d[2])
        return rect

    def stack(self, part, x, base, units, gap=G, nets=None):
        """Stack every unit of a multi-unit symbol vertically at one column, no overlap."""
        x, base = snap(x), snap(base)
        block, node = lib_symbol(part.lib_id)
        self.libs.add(part.lib_id)
        rects = [unit_rect(node, u) for u in range(1, units + 1)]
        off = [0.0]
        for i in range(1, units):
            off.append(off[i - 1] + (rects[i - 1][3] - rects[i - 1][1]) + gap + i * 0.3)
        for i in range(1, units + 1):
            y = base + off[i - 1]
            self.place(part, x, y, unit=i, value=None, nets=nets)
        # one reference/value label per stacked symbol, on the first unit only
        r = rects[0]
        self.text(part.ref, x, base - r[3] - 3.81, 1.27)
        self.text(part.value, x, base - r[1] + 3.81, 1.27)
        return base + off[-1] + rects[-1][3] - rects[-1][1]

    def pwr_flag(self, net, x, y):
        """Power flag on a net: one symbol, one pin, one downward label."""
        x, y = snap(x), snap(y)
        lid = "power:PWR_FLAG"
        self.libs.add(lid)
        lib_symbol(lid)
        i = PWR_IDX[net]
        ref = f"#FLG0{i}"
        u = uid(self.key, "pwrflag", net)
        self.items.append(
            f'(symbol (lib_id {q(lid)}) (at {num(x)} {num(y)} 0) (unit 1) (exclude_from_sim no) '
            f'(in_bom yes) (on_board yes) (dnp no) (uuid {q(u)}) '
            f'(property "Reference" {q(ref)} (at {num(x)} {num(y - 3.81)} 0) (effects (font (size 1.27 1.27)) (hide yes))) '
            f'(property "Value" "PWR_FLAG" (at {num(x)} {num(y - 3.81)} 0) (effects (font (size 1.27 1.27)))) '
            f'(property "Footprint" "" (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes))) '
            f'(property "Datasheet" "" (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes))) '
            f'(pin "1" (uuid {q(uid(u, "p1"))})) '
            f'(instances (project {q(D.PROJECT)} (path {q(self.path)} (reference {q(ref)}) (unit 1)))))')
        self.wire(x, y, x, y + G)
        self.label(net, x, y + G, "D")

    def write(self, page):
        """Write this sheet's .kicad_sch with every library block it uses embedded."""
        w, h = PAPER[self.paper]
        libs = " ".join(lib_symbol(lid)[0] for lid in sorted(self.libs))
        tb = (f'(title_block (title {q(D.TITLE + " - " + self.title)}) (date {q(DATE)}) '
              f'(rev {q(D.REVISION)}) (company "DDR Modules Reference Design") '
              f'(comment 1 "License: CERN-OHL-S-2.0") '
              f'(comment 2 "Generated from scripts/design.py, edit the script and regenerate"))')
        body = (f'(kicad_sch (version 20250114) (generator "ddrgen") (generator_version "1.0") '
                f'(uuid {q(self.uuid)}) (paper {q(self.paper)}) {tb} (lib_symbols {libs}) ' +
                "\n".join(self.items) + ")\n")
        with open(os.path.join(HW, f"{self.key}.kicad_sch"), "w") as f:
            f.write(body)
        return f"{page}.kicad_sch"


def n_units(lib_id):
    """Number of units of a library symbol."""
    node = lib_symbol(lib_id)[1]
    name = node[1].split(":")[-1]
    return len({int(s[1].rsplit("_", 2)[1]) for s in node
                if isinstance(s, list) and s[0] == "symbol" and s[1].startswith(name + "_")} - {0})


def parts_on(sheet):
    """Parts that belong to a sheet."""
    return [p for p in D.PARTS if p.sheet == sheet]

def build():
    """Build one Sheet per SHEETS entry, place every part, then write the root."""
    sheets = {}
    for key, title, paper in SHEETS:
        sheets[key] = Sheet(key, title, paper)


    # connector: five units of J1 side by side, the 288 contacts labelled by
    # net; the units must not overlap, their pins reach +-12.7 mm around the
    # unit centre and a stacked layout merges pins of neighbouring units
    j1 = D.BY_REF["J1"]
    for unit, x in zip(range(1, 6), (70, 200, 330, 450, 590)):
        sheets["connector"].place(j1, x, 200, unit=unit)
    sheets["connector"].text(
        "288-pin RDIMM edge, 0.85 mm pitch, hard gold. Front pins 1-144 on F.Cu, "
        "back pins 145-288 on B.Cu, pin 145 behind pin 1. Host command bus "
        "(D* nets) to the register inputs, DQ and DQS lanes straight to the DRAMs. "
        "CK1 and EVENT_n not wired on this reference board.", 40, 520, 2.0)

    for i, p in enumerate(parts_on("rcd")):
        if p.ref != "U1":
            continue
        sheets["rcd"].stack(p, 70 + 150 * i, 120, n_units(p.lib_id))
        sheets["rcd"].text(p.note, 70 + 150 * i, 120 - 26.67, 1.27)
    # register passives: CA 28R7 terminations, clock 82R, ZQ, ALERT_n pull-up
    rcd_r = [p for p in parts_on("rcd") if p.ref.startswith("R")]
    for i, p in enumerate(rcd_r):
        sheets["rcd"].place(p, 260 + 24 * (i % 12), 60 + 30 * (i // 12))
    for key in ("dram_0_17", "dram_18_35"):
        zq = {p.pins["1"]: p for p in parts_on(key) if p.ref.startswith("R")}
        for i, p in enumerate([q for q in parts_on(key) if q.ref.startswith("U")]):
            bottom = sheets[key].stack(p, 30 + 44 * i, 150, n_units(p.lib_id))
            sheets[key].text(p.note, 30 + 44 * i, 150 - 26.67, 1.27)
            sheets[key].place(zq[f"ZQ_{p.ref}"], 30 + 44 * i, bottom + 15)
    spd = D.BY_REF["U15"]
    sheets["spd_power"].place(spd, 80, 90)
    # decoupling: rows of 24 caps below the power flags
    caps = [p for p in parts_on("spd_power") if p.ref.startswith("C")]
    for i, p in enumerate(caps):
        sheets["spd_power"].place(p, 20 + 16 * (i % 24), 170 + 24 * (i // 24))
    for i, net in enumerate(FLAG_NETS):
        sheets["spd_power"].pwr_flag(net, 120 + 35 * i, 90)
    for key, title, paper in SHEETS:
        sheets[key].text(title, 20, 20, 2.0)
        sheets[key].text("36x x4 4H 3DS chips: 2 package ranks x 4 logic ranks, 64 data + 8 parity bits",
                         20, 20 + 8, 2.0)
    for page, (key, _, _) in enumerate(SHEETS, start=2):
        sheets[key].write(page)
    write_root(sheets)


def write_root(sheets):
    """Write the root .kicad_sch: one sheet symbol per sheet, notes, lib symbols."""
    items = []
    y = 40
    for page, (k, t, _) in enumerate(SHEETS, start=2):
        su = sheets[k].uuid
        x = 30 + 50 * ((page - 2) % 5)
        items.append(
            f'(sheet (at {num(x)} {num(y)}) (size 40 20) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no) '
            f'(fields_autoplaced yes) (stroke (width 0.1524) (type solid)) (fill (color 0 0 0 0.0000)) (uuid {q(su)}) '
            f'(property "Sheetname" {q(t)} (at {num(x)} {num(y - 0.7)} 0) (effects (font (size 1.27 1.27)) (justify left bottom))) '
            f'(property "Sheetfile" {q(k + ".kicad_sch")} (at {num(x)} {num(y + 20.6)} 0) (effects (font (size 1.27 1.27)) (justify left top))) '
            f'(instances (project {q(D.PROJECT)} (path {q("/" + ROOT_UUID)} (page {q(str(page))})))))')
    notes = [
        "DDR4 RDIMM, 128 GB, 2 package ranks x 4 logic ranks, x4, ECC (72 bits).",
        "36x 32Gb x4 MT40A8G4 4H 3DS chips (U16-U51), single RCD02 register (U1), 34AA04 SPD (U15).",
        "Register drives side A and side B fly-by command/address chains, 28R7 far-end VTT terminations, ZQ calibration, VREFCA = VDD/2.",
        "Card: 133.35 x 31.25 mm RDIMM outline, 14 layers, impedance controlled.",
        "All sheets are generated from scripts/design.py. Edit the script, never the schematic.",
    ]
    for i, n in enumerate(notes):
        items.append(f'(text {q(n)} (exclude_from_sim no) (at 30 {num(90 + 8 * i)} 0) '
                     f'(effects (font (size 2 2)) (justify left)) (uuid {q(uid("root", "note", i))}))')
    tb = (f'(title_block (title {q(D.TITLE)}) (date {q(DATE)}) (rev {q(D.REVISION)}) '
          f'(company "DDR Modules Reference Design") (comment 1 "License: CERN-OHL-S-2.0"))')
    body = (f'(kicad_sch (version 20250114) (generator "ddrgen") (generator_version "1.0") '
            f'(uuid {q(ROOT_UUID)}) (paper "A3") {tb} (lib_symbols) ' + "\n".join(items) +
            ' (sheet_instances (path "/" (page "1"))) (embedded_fonts no))\n')
    with open(os.path.join(HW, f"{D.PROJECT}.kicad_sch"), "w") as f:
        f.write(body)


def write_project_files():
    """Write the project lib tables pointing at the shared repo libraries."""
    with open(os.path.join(HW, "sym-lib-table"), "w") as f:
        f.write('(sym_lib_table (version 7)\n  (lib (name "ddr_modules")(type "KiCad")'
                '(uri "${KIPRJMOD}/../../../common/kicad/symbols/ddr_modules.kicad_sym")'
                '(options "")(descr "DDR Modules Reference Design shared symbols"))\n)\n')
    with open(os.path.join(HW, "fp-lib-table"), "w") as f:
        f.write('(fp_lib_table (version 7)\n  (lib (name "ddr_modules")(type "KiCad")'
                '(uri "${KIPRJMOD}/../../../common/kicad/footprints/ddr_modules.pretty")'
                '(options "")(descr "DDR Modules Reference Design shared footprints"))\n)\n')


if __name__ == "__main__":
    build()
    write_project_files()
    print("schematic written to", HW)
