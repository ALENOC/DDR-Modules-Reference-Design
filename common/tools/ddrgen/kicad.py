"""Small helpers to read and write KiCad S-expression files."""

import re
import uuid

_NS = uuid.UUID("6f1c3a52-5b7e-4d0e-9a51-1d2f0c7b9e11")


def uid(*parts) -> str:
    """Deterministic UUID so regenerated files diff cleanly."""
    return str(uuid.uuid5(_NS, "/".join(str(p) for p in parts)))


def num(v: float) -> str:
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def q(s: str) -> str:
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


# ---------------------------------------------------------------- parser
_TOKEN = re.compile(r'\s*(?:(\()|(\))|("(?:\\.|[^"\\])*")|([^\s()"]+))')


def parse(text: str):
    """Parse an S-expression into nested lists of str (quoted strings unquoted)."""
    stack, cur = [], []
    pos = 0
    n = len(text)
    while pos < n:
        m = _TOKEN.match(text, pos)
        if not m:
            break
        pos = m.end()
        if m.group(1):
            stack.append(cur)
            cur = []
        elif m.group(2):
            done = cur
            cur = stack.pop()
            cur.append(done)
        elif m.group(3) is not None:
            cur.append(bytes(m.group(3)[1:-1], "utf-8").decode("unicode_escape"))
        elif m.group(4) is not None:
            cur.append(m.group(4))
    return cur[0] if cur else None


def find(node, key):
    for c in node:
        if isinstance(c, list) and c and c[0] == key:
            return c
    return None


def find_all(node, key):
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


def extract_block(text: str, start_marker: str) -> str:
    """Return the balanced S-expression starting at start_marker."""
    i = text.find(start_marker)
    if i < 0:
        raise KeyError(start_marker)
    depth = 0
    in_str = False
    j = i
    while j < len(text):
        ch = text[j]
        if in_str:
            if ch == "\\":
                j += 2
                continue
            if ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
        elif ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
            if depth == 0:
                return text[i:j + 1]
        j += 1
    raise ValueError("unbalanced block")


def symbol_pins(sym_node):
    """Collect (unit, number, name, x, y, angle, etype) for every pin of a parsed
    lib symbol. Unit 0 means common to all units."""
    name = sym_node[1].split(":")[-1]
    out = []
    for sub in find_all(sym_node, "symbol"):
        m = re.match(re.escape(name) + r"_(\d+)_(\d+)$", sub[1])
        unit = int(m.group(1)) if m else 0
        for p in find_all(sub, "pin"):
            at = find(p, "at")
            pname = find(p, "name")[1]
            pnum = find(p, "number")[1]
            out.append((unit, pnum, pname, float(at[1]), float(at[2]),
                        int(float(at[3])) if len(at) > 3 else 0, p[1]))
    return out


# ---------------------------------------------------------------- symbol writer
FONT = "(effects (font (size 1.27 1.27)))"
FONT_HIDE = "(effects (font (size 1.27 1.27)) (hide yes))"


def prop(name, value, x=0.0, y=0.0, hide=False, angle=0):
    eff = FONT_HIDE if hide else FONT
    return f"(property {q(name)} {q(value)} (at {num(x)} {num(y)} {angle}) {eff})"


def pin(etype, x, y, angle, name, number, length=2.54, hide=False, shape="line"):
    h = " (hide yes)" if hide else ""
    return (f"(pin {etype} {shape} (at {num(x)} {num(y)} {angle}) (length {num(length)}){h} "
            f"(name {q(name)} {FONT}) (number {q(number)} {FONT}))")


def rect(x0, y0, x1, y1):
    return (f"(rectangle (start {num(x0)} {num(y0)}) (end {num(x1)} {num(y1)}) "
            f"(stroke (width 0.254) (type default)) (fill (type background)))")


def text_item(s, x, y, size=1.27):
    return f'(text {q(s)} (at {num(x)} {num(y)} 0) (effects (font (size {size} {size}))))'


def block_symbol(name, units, ref="U", value=None, footprint="", datasheet="",
                 description="", keywords="", fp_filters="", pin_names_offset=0.762):
    """Build a lib symbol from units: list of dict(left=[...], right=[...], title=str).

    Each side entry is (name, number, etype) or a list of those to stack on one
    position (first visible, rest hidden), or None for a spacer.
    Pins are 2.54 mm apart; the body width adapts to the longest names."""
    value = value or name
    body = []
    all_rows = 0
    for u in units:
        all_rows = max(all_rows, len(u["left"]), len(u["right"]))
    for ui, u in enumerate(units, start=1):
        rows = max(len(u["left"]), len(u["right"]))
        lmax = max([len(_label(e)) for e in u["left"] if e] + [1])
        rmax = max([len(_label(e)) for e in u["right"] if e] + [1])
        half = max(7.62, 1.27 * 0.62 * (lmax + rmax) / 2 + 3.81)
        half = round(half / 2.54) * 2.54
        top = 2.54 * (rows + 1) / 2
        top = round(top / 2.54) * 2.54
        items = [rect(-half, top, half, top - 2.54 * (rows + 1))]
        if u.get("title"):
            items.append(text_item(u["title"], 0, top + 1.27))
        for side, entries in (("L", u["left"]), ("R", u["right"])):
            for i, e in enumerate(entries):
                if not e:
                    continue
                y = top - 2.54 * (i + 1)
                x = -half - 2.54 if side == "L" else half + 2.54
                ang = 0 if side == "L" else 180
                group = e if isinstance(e, list) else [e]
                for k, (pn, pnum, et) in enumerate(group):
                    # hidden power_in pins would create implicit global nets in
                    # KiCad, so stacked duplicates are passive
                    if k > 0 and et == "power_in":
                        et = "passive"
                    items.append(pin(et, x, y, ang, pn, pnum, hide=k > 0))
        body.append(f'(symbol {q(f"{name}_{ui}_1")} ' + " ".join(items) + ")")
    top_all = 2.54 * (all_rows + 1) / 2 + 2.54
    props = [
        prop("Reference", ref, 0, top_all + 1.27),
        prop("Value", value, 0, -top_all),
        prop("Footprint", footprint, 0, -top_all - 2.54, hide=True),
        prop("Datasheet", datasheet, 0, -top_all - 5.08, hide=True),
        prop("Description", description, 0, 0, hide=True),
        prop("ki_keywords", keywords, 0, 0, hide=True),
    ]
    if fp_filters:
        props.append(prop("ki_fp_filters", fp_filters, 0, 0, hide=True))
    lock = " (exclude_from_sim no) (in_bom yes) (on_board yes)"
    multi = len(units) > 1
    head = f"(symbol {q(name)} (pin_names (offset {num(pin_names_offset)})){lock}"
    if multi:
        head = f"(symbol {q(name)} (pin_names (offset {num(pin_names_offset)})){lock}"
    return head + " " + " ".join(props) + " " + " ".join(body) + ")"


def _label(e):
    g = e if isinstance(e, list) else [e]
    return g[0][0]


def write_symbol_lib(path, symbols):
    with open(path, "w") as f:
        f.write('(kicad_symbol_lib (version 20241209) (generator "ddrgen") '
                '(generator_version "1.0")\n')
        for s in symbols:
            f.write("  " + s + "\n")
        f.write(")\n")
