"""Generate the hierarchical KiCad schematic from design.py.

Every connection is made with a short wire and a global label carrying the net
name, so the drawing is regular and the netlist is exactly the one in design.py.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
from ddrgen.kicad import extract_block, num, parse, q, symbol_pins, uid  # noqa: E402

HW = os.path.join(os.path.dirname(D.HERE), "hardware")
SYMLIB = os.path.join(D.REPO, "common", "kicad", "symbols", "ddr5_modules.kicad_sym")
STOCK = "/usr/share/kicad/symbols"
ROOT_UUID = uid(D.PROJECT, "root")

SHEETS = [
    ("connector", "Card edge", "A2"),
    ("dram_a0", "Channel A, Rank 0", "A2"),
    ("dram_a1", "Channel A, Rank 1", "A2"),
    ("dram_b0", "Channel B, Rank 0", "A2"),
    ("dram_b1", "Channel B, Rank 1", "A2"),
    ("power", "PMIC and SPD hub", "A2"),
]
G = 2.54


def snap(v):
    return round(v / 1.27) * 1.27


# ------------------------------------------------------------------ library symbols
_lib_cache = {}


def lib_symbol(lib_id):
    """Return (embedded text, parsed node) for lib_id like 'Device:R'."""
    if lib_id in _lib_cache:
        return _lib_cache[lib_id]
    lib, name = lib_id.split(":")
    path = SYMLIB if lib == "ddr5_modules" else os.path.join(STOCK, lib + ".kicad_sym")
    text = open(path).read()
    block = extract_block(text, f'(symbol "{name}"')
    block = block.replace(f'(symbol "{name}"', f'(symbol "{lib_id}"', 1)
    node = parse(block)
    _lib_cache[lib_id] = (block, node)
    return _lib_cache[lib_id]


def unit_rect(node, unit):
    name = node[1].split(":")[-1]
    for sub in node:
        if isinstance(sub, list) and sub[0] == "symbol" and sub[1] in (f"{name}_{unit}_1", f"{name}_0_1"):
            for g in sub:
                if isinstance(g, list) and g[0] == "rectangle":
                    s = [float(v) for v in g[1][1:3]]
                    e = [float(v) for v in g[2][1:3]]
                    return min(s[0], e[0]), min(s[1], e[1]), max(s[0], e[0]), max(s[1], e[1])
    return -2.54, -5.08, 2.54, 5.08


# ------------------------------------------------------------------ sheet writer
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
            f'(property "Intersheetrefs" "${{INTERSHEET_REFS}}" (at {num(x)} {num(y)} 0) '
            f'(effects (font (size 1.27 1.27)) (hide yes))))')

    def wire(self, x0, y0, x1, y1):
        u = uid(self.key, "w", num(x0), num(y0), num(x1), num(y1))
        self.items.append(f'(wire (pts (xy {num(x0)} {num(y0)}) (xy {num(x1)} {num(y1)})) '
                          f'(stroke (width 0) (type default)) (uuid {q(u)}))')

    def noconnect(self, x, y):
        self.items.append(f'(no_connect (at {num(x)} {num(y)}) (uuid {q(uid(self.key, "nc", num(x), num(y)))}))')

    def text(self, s, x, y, size=2.0):
        self.items.append(f'(text {q(s)} (exclude_from_sim no) (at {num(x)} {num(y)} 0) '
                          f'(effects (font (size {size} {size})) (justify left)) (uuid {q(uid(self.key, "t", s[:40], x, y))}))')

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
            f'(property "Reference" {q(part.ref)} (at {num(rx)} {num(ref_y)} 0) (effects (font (size 1.27 1.27)){" (justify left)" if rx != x else ""}))',
            f'(property "Value" {q(value or part.value)} (at {num(rx)} {num(val_y)} 0) (effects (font (size 1.27 1.27)){" (justify left)" if rx != x else ""}))',
            f'(property "Footprint" {q(part.footprint)} (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))',
            f'(property "Datasheet" "" (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))',
        ]
        if part.mpn:
            props.append(f'(property "MPN" {q(part.mpn)} (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
        if part.note:
            props.append(f'(property "Note" {q(part.note)} (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes)))')
        pin_items = " ".join(f'(pin {q(p[1])} (uuid {q(uid(u, "pin", p[1]))}))' for p in pins)
        bom = "no" if part.ref == "J1" else "yes"
        self.items.append(
            f'(symbol (lib_id {q(part.lib_id)}) (at {num(x)} {num(y)} {rot}) (unit {unit}) '
            f'(exclude_from_sim no) (in_bom {bom}) (on_board yes) (dnp {"yes" if part.dnp else "no"}) '
            f'(uuid {q(u)}) ' + " ".join(props) + " " + pin_items +
            f' (instances (project {q(D.PROJECT)} (path {q(self.path)} (reference {q(part.ref)}) (unit {unit})))))')
        done = set()
        for (_, pnum, pname, px, py, ang, etype) in pins:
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
            ex, ey = cx + d[0], cy + d[1]
            self.wire(cx, cy, ex, ey)
            self.label(net, ex, ey, d[2])
        return rect

    def pwr_flag(self, net, x, y):
        x, y = snap(x), snap(y)
        lid = "power:PWR_FLAG"
        self.libs.add(lid)
        lib_symbol(lid)
        u = uid(self.key, "pwrflag", net)
        self.items.append(
            f'(symbol (lib_id {q(lid)}) (at {num(x)} {num(y)} 0) (unit 1) (exclude_from_sim no) '
            f'(in_bom yes) (on_board yes) (dnp no) (uuid {q(u)}) '
            f'(property "Reference" "#FLG0{PWR_IDX[net]}" (at {num(x)} {num(y - 3.81)} 0) (effects (font (size 1.27 1.27)) (hide yes))) '
            f'(property "Value" "PWR_FLAG" (at {num(x)} {num(y - 3.81)} 0) (effects (font (size 1.27 1.27)))) '
            f'(property "Footprint" "" (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes))) '
            f'(property "Datasheet" "" (at {num(x)} {num(y)} 0) (effects (font (size 1.27 1.27)) (hide yes))) '
            f'(pin "1" (uuid {q(uid(u, "p1"))})) '
            f'(instances (project {q(D.PROJECT)} (path {q(self.path)} (reference "#FLG0{PWR_IDX[net]}") (unit 1)))))')
        self.wire(x, y, x, y + G)
        self.label(net, x, y + G, "D")

    def write(self, page):
        libs = " ".join(lib_symbol(lid)[0] for lid in sorted(self.libs))
        tb = (f'(title_block (title {q(D.TITLE + " - " + self.title)}) (rev {q(D.REVISION)}) '
              f'(company "DDR Module Reference Designs") (comment 1 "License: CERN-OHL-S-2.0") '
              f'(comment 2 "Generated from scripts/design.py, edit the script and regenerate"))')
        body = (f'(kicad_sch (version 20250114) (generator "ddrgen") (generator_version "1.0") '
                f'(uuid {q(self.uuid)}) (paper {q(self.paper)}) {tb} (lib_symbols {libs}) ' +
                "\n".join(self.items) + ")\n")
        with open(os.path.join(HW, f"{self.key}.kicad_sch"), "w") as f:
            f.write(body)


PWR_IDX = {n: i + 1 for i, n in enumerate(D.POWER_NETS)}


def parts_on(sheet):
    return [p for p in D.PARTS if p.sheet == sheet]


def build():
    os.makedirs(HW, exist_ok=True)
    sheets = {key: Sheet(key, title, paper) for key, title, paper in SHEETS}
    edge = sheets["connector"]
    for i in range(6):
        edge.place(D.BY_REF["J1"], 105 + 180 * (i % 3), 77 + 155 * (i // 3), unit=i + 1)

    for key, sheet in sheets.items():
        if not key.startswith("dram_"):
            continue
        drams = [part for part in parts_on(key) if part.ref.startswith("U")]
        caps = [part for part in parts_on(key) if part.ref.startswith("C")]
        zq = [part for part in parts_on(key) if part.ref.startswith("R")]
        for i, dram in enumerate(drams):
            x = 130 + 260 * (i % 2)
            y = 71 + 175 * (i // 2)
            sheet.place(dram, x, y)
            sheet.place(zq[i], x - 49, y + 56)
            for j, cap in enumerate(caps[5 * i:5 * i + 5]):
                sheet.place(cap, x - 20 + j * 28, y + 56)

    power = sheets["power"]
    passives = []
    for part in parts_on("power"):
        if part.ref == "U17":
            power.place(part, 110, 75)
        elif part.ref == "U18":
            power.place(part, 300, 75)
        else:
            passives.append(part)
    for i, part in enumerate(passives):
        power.place(part, 38 + 68 * (i % 8), 135 + 30 * (i // 8))
    for i, net in enumerate(D.POWER_NETS):
        power.pwr_flag(net, 40 + 55 * i, 260)
    for page, (key, _, _) in enumerate(SHEETS, start=2):
        sheets[key].write(page)
    write_root(sheets)


def write_root(sheets):
    items = []
    for page, (k, t, _) in enumerate(SHEETS, start=2):
        su = sheets[k].uuid
        x = 30 + 95 * ((page - 2) % 3)
        y = 40 + 38 * ((page - 2) // 3)
        items.append(
            f'(sheet (at {num(x)} {num(y)}) (size 40 20) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no) '
            f'(fields_autoplaced yes) (stroke (width 0.1524) (type solid)) (fill (color 0 0 0 0.0000)) (uuid {q(su)}) '
            f'(property "Sheetname" {q(t)} (at {num(x)} {num(y - 0.7)} 0) (effects (font (size 1.27 1.27)) (justify left bottom))) '
            f'(property "Sheetfile" {q(k + ".kicad_sch")} (at {num(x)} {num(y + 20.6)} 0) (effects (font (size 1.27 1.27)) (justify left top))) '
            f'(instances (project {q(D.PROJECT)} (path {q("/" + ROOT_UUID)} (page {q(str(page))})))))')
    notes = [
        "Engineering draft: 16 x 32 Gb DDR5 SDRAM, two ranks and two x32 subchannels.",
        "On-module 5 V PMIC and DDR5 SPD hub. Board routing, SPD and hardware validation pending.",
    ]
    for i, n in enumerate(notes):
        items.append(f'(text {q(n)} (exclude_from_sim no) (at 30 {num(130 + 8 * i)} 0) (effects (font (size 2 2)) (justify left)) (uuid {q(uid("root", "note", i))}))')
    tb = (f'(title_block (title {q(D.TITLE)}) (rev {q(D.REVISION)}) '
          f'(company "DDR Module Reference Designs") (comment 1 "License: CERN-OHL-S-2.0"))')
    body = (f'(kicad_sch (version 20250114) (generator "ddrgen") (generator_version "1.0") '
            f'(uuid {q(ROOT_UUID)}) (paper "A3") {tb} (lib_symbols) ' + "\n".join(items) +
            ' (sheet_instances (path "/" (page "1"))) (embedded_fonts no))\n')
    with open(os.path.join(HW, f"{D.PROJECT}.kicad_sch"), "w") as f:
        f.write(body)


def write_project_files():
    with open(os.path.join(HW, "sym-lib-table"), "w") as f:
        f.write('(sym_lib_table (version 7)\n  (lib (name "ddr5_modules")(type "KiCad")'
                '(uri "${KIPRJMOD}/../../../common/kicad/symbols/ddr5_modules.kicad_sym")'
                '(options "")(descr "DDR Module Reference Designs shared symbols"))\n)\n')
    with open(os.path.join(HW, "fp-lib-table"), "w") as f:
        f.write('(fp_lib_table (version 7)\n  (lib (name "ddr5_modules")(type "KiCad")'
                '(uri "${KIPRJMOD}/../../../common/kicad/footprints/ddr5_modules.pretty")'
                '(options "")(descr "DDR Module Reference Designs shared footprints"))\n)\n')


if __name__ == "__main__":
    build()
    write_project_files()
    print("schematic written to", HW)
