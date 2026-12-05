"""Generate the hierarchical KiCad schematic from design.py.

Every connection is made with a short wire and a global label carrying the net
name, so the drawing is regular and the netlist is exactly the one in design.py.
"""

import datetime
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402
from ddrgen.kicad import extract_block, num, parse, q, symbol_pins, uid  # noqa: E402

HW = os.path.join(os.path.dirname(D.HERE), "hardware")
SYMLIB = os.path.join(D.REPO, "common", "kicad", "symbols", "ddr_modules.kicad_sym")
STOCK = "/usr/share/kicad/symbols"
DATE = datetime.date.today().isoformat()
ROOT_UUID = uid(D.PROJECT, "root")

SHEETS = [
    ("connector", "Card edge connector", "A1"),
    ("dram_r0_0_3", "Rank 0 DRAM byte lanes 0-3", "A1"),
    ("dram_r0_4_7", "Rank 0 DRAM byte lanes 4-7", "A1"),
    ("dram_r1_0_3", "Rank 1 DRAM byte lanes 0-3", "A1"),
    ("dram_r1_4_7", "Rank 1 DRAM byte lanes 4-7", "A1"),
    ("termination", "CA termination and CK", "A2"),
    ("spd_power", "SPD EEPROM and bulk decoupling", "A3"),
]
PAPER = {"A1": (841, 594), "A2": (594, 420), "A3": (420, 297), "A4": (297, 210)}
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
    path = SYMLIB if lib == "ddr_modules" else os.path.join(STOCK, lib + ".kicad_sym")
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
        self.items.append(
            f'(symbol (lib_id {q(part.lib_id)}) (at {num(x)} {num(y)} {rot}) (unit {unit}) '
            f'(exclude_from_sim no) (in_bom yes) (on_board yes) (dnp {"yes" if part.dnp else "no"}) '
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
        w, h = PAPER[self.paper]
        libs = " ".join(lib_symbol(lid)[0] for lid in sorted(self.libs))
        tb = (f'(title_block (title {q(D.TITLE + " - " + self.title)}) (date {q(DATE)}) (rev {q(D.REVISION)}) '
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
    sheets = {k: Sheet(k, t, p) for k, t, p in SHEETS}

    # connector: five units of J1 side by side, power flags below
    s = sheets["connector"]
    j1 = D.BY_REF["J1"]
    xs = [70, 200, 330, 450, 590]
    for unit, x in zip(range(1, 6), xs):
        s.place(j1, x, 200, unit=unit)
    for i, n in enumerate(D.POWER_NETS):
        s.pwr_flag(n, 520 + 25 * i, 470)
    s.text("Unused on this x64 dual-rank module: ECC byte (CB0-7, DQS8, DM8), "
           "EVENT_n (no thermal sensor).", 40, 520)
    s.text("Contacts: 0.85 mm pitch, hard gold, 45 deg bevel. Pins 1-144 front, 145-288 back.", 40, 530)

    # DRAM sheets: four packages each with ZQ resistor and local decoupling
    for key in ("dram_r0_0_3", "dram_r0_4_7", "dram_r1_0_3", "dram_r1_4_7"):
        refs = [r for r in D.DRAMS if D.dram_sheet(r) == key]
        s = sheets[key]
        for i, ref in enumerate(refs):
            x = 90 + 190 * i
            s.place(D.BY_REF[ref], x, 210)
            s.text(f"{ref}: rank {D.RANK[ref]}, byte lane {D.DRAMS[ref]}", x - 30, 95)
            local = [p for p in parts_on(key) if p.note.endswith(ref) or p.note == f"ZQ {ref}"]
            for k, p in enumerate(local):
                s.place(p, x - 40 + 15 * k, 380)
        s.text("DQ bit order inside each byte lane is swizzled to match the routing; "
               "the mapping is generated by design.dq_swizzle().", 40, 470)
        s.text("ZQ: 240 ohm 1% to VSS per device. TEN tied to VSS. Unused x8 functions "
               "(TDQS_c, C0-C2, A17) left open.", 40, 480)
        if key.startswith("dram_r1"):
            s.text("Rank 1 uses DDR4 address mirroring: A3/A4, A5/A6, A7/A8, A11/A13, BA0/BA1 and "
                   "BG0/BG1 are swapped at the DRAM (SPD byte 131 bit 0 set).", 40, 490)

    # termination
    s = sheets["termination"]
    term = parts_on("termination")
    for k, p in enumerate(term):
        col, row = k % 12, k // 12
        s.place(p, 40 + 40 * col, 60 + 50 * row)
    s.text("Fly-by CA bus: U1 > U2 > U3 > U4 > U6 > U7 > U8 > U9 > 39 ohm to VTT.", 40, 260)
    s.text("Each DRAM position carries a rank 0 (front) and a rank 1 (back) package.", 40, 265)
    s.text("CK0 (rank 0) and CK1 (rank 1) pairs: 2x 36 ohm to a common node, 100 nF to VDD, after U9/U17.",
           40, 275)

    # SPD and bulk
    s = sheets["spd_power"]
    s.place(D.BY_REF["U5"], 80, 90)
    others = [p for p in parts_on("spd_power") if p.ref != "U5"]
    for k, p in enumerate(others):
        s.place(p, 160 + 25 * k, 90)
    s.text("SPD: EE1004-v EEPROM (4 Kbit), address from SA0-SA2, powered from VDDSPD (2.5 V).", 30, 150)
    s.text("Program the SPD image (spd/*.bin) before first use, see docs/spd-programming.md.", 30, 158)

    for page, (k, _, _) in enumerate(SHEETS, start=2):
        sheets[k].write(page)
    write_root(sheets)


def write_root(sheets):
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
        "DDR4 UDIMM, 32 GB, dual rank, x8, non-ECC (x64). 16x 16 Gb DDR4 SDRAM (MT40A2G8SA or equivalent).",
        "Target: DDR4-2400/2666 desktop platforms. VDD = VDDQ = 1.2 V, VPP = 2.5 V, VDDSPD = 2.5 V, VTT = VDD/2.",
        "Topology: point-to-point DQ/DQS/DM per byte lane, fly-by clock/command/address with VTT termination.",
        "Card: 133.35 x 31.25 mm, 8 layers, 1.4 mm, impedance controlled, hard gold contacts with bevel.",
        "All sheets are generated from scripts/design.py. Edit the script, never the schematic by hand.",
    ]
    for i, n in enumerate(notes):
        items.append(f'(text {q(n)} (exclude_from_sim no) (at 30 {num(90 + 8 * i)} 0) (effects (font (size 2 2)) (justify left)) (uuid {q(uid("root", "note", i))}))')
    tb = (f'(title_block (title {q(D.TITLE)}) (date {q(DATE)}) (rev {q(D.REVISION)}) '
          f'(company "DDR Module Reference Designs") (comment 1 "License: CERN-OHL-S-2.0"))')
    body = (f'(kicad_sch (version 20250114) (generator "ddrgen") (generator_version "1.0") '
            f'(uuid {q(ROOT_UUID)}) (paper "A3") {tb} (lib_symbols) ' + "\n".join(items) +
            ' (sheet_instances (path "/" (page "1"))) (embedded_fonts no))\n')
    with open(os.path.join(HW, f"{D.PROJECT}.kicad_sch"), "w") as f:
        f.write(body)


def write_project_files():
    with open(os.path.join(HW, "sym-lib-table"), "w") as f:
        f.write('(sym_lib_table (version 7)\n  (lib (name "ddr_modules")(type "KiCad")'
                '(uri "${KIPRJMOD}/../../../common/kicad/symbols/ddr_modules.kicad_sym")'
                '(options "")(descr "DDR Module Reference Designs shared symbols"))\n)\n')
    with open(os.path.join(HW, "fp-lib-table"), "w") as f:
        f.write('(fp_lib_table (version 7)\n  (lib (name "ddr_modules")(type "KiCad")'
                '(uri "${KIPRJMOD}/../../../common/kicad/footprints/ddr_modules.pretty")'
                '(options "")(descr "DDR Module Reference Designs shared footprints"))\n)\n')


if __name__ == "__main__":
    build()
    write_project_files()
    print("schematic written to", HW)
