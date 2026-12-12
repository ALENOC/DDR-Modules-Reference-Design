"""DDR4 x4 3DS SDRAM, JEDEC standard 78-ball FBGA ballout.

Source: Micron "16Gb, 32Gb: x4, x8 3DS DDR4 SDRAM" (Rev. C 02/19), which
states a JEDEC-standard ball-out: 2H 3DS part MT40A4G4 and 4H 3DS part
MT40A8G4, 78-ball FBGA 8.0 mm x 12.0 mm (die rev. G, package codes HPR/KVA).
The ball map itself is the JEDEC 78-ball x4/x8 map, transcribed from Micron
"4Gb: x4, x8, x16 DDR4 SDRAM" Figure 1 "78-Ball x4, x8 Ball Assignments"
(top view), resolved for the x4 3DS configuration:
  * A3, A7 are NF on x4; D2, D8, E3, E7 (DQ4..DQ7 on x8) are NC on x4;
  * C0/CKE1 (G2), C1/CS1_n (G8), C2/ODT1 (F2) carry the 3DS chip IDs C0..C2
    (C0 used on 2H, C0 and C1 on 4H, C2 only on 8H);
  * G9 is TEN (connectivity test enable), N7 is A17 (NC on 8 Gb dies).
Grid: rows A..N (no I), columns 1..3 and 7..9 (4..6 depopulated), 0.8 mm
pitch, ball grid centred on the body.
"""

ROWS = "ABCDEFGHJKLMN"
COLS = (1, 2, 3, 7, 8, 9)
PITCH = 0.8
BODY_WIDTH = 8.0
BODY_HEIGHT = 12.0
MPN = "MT40A8G4"

_MATRIX = {
    "A": ("VDD", "VSSQ", "NF", "NF", "VSSQ", "VSS"),
    "B": ("VPP", "VDDQ", "DQS_c", "DQ1", "VDDQ", "ZQ"),
    "C": ("VDDQ", "DQ0", "DQS_t", "VDD", "VSS", "VDDQ"),
    "D": ("VSSQ", "NC", "DQ2", "DQ3", "NC", "VSSQ"),
    "E": ("VSS", "VDDQ", "NC", "NC", "VDDQ", "VSS"),
    "F": ("VDD", "C2", "ODT", "CK_t", "CK_c", "VDD"),
    "G": ("VSS", "C0", "CKE", "CS_n", "C1", "TEN"),
    "H": ("VDD", "WE_n/A14", "ACT_n", "CAS_n/A15", "RAS_n/A16", "VSS"),
    "J": ("VREFCA", "BG0", "A10/AP", "A12/BC_n", "BG1", "VDD"),
    "K": ("VSS", "BA0", "A4", "A3", "BA1", "VSS"),
    "L": ("RESET_n", "A6", "A0", "A1", "A5", "ALERT_n"),
    "M": ("VDD", "A8", "A2", "A9", "A7", "VPP"),
    "N": ("VSS", "A11", "PAR", "A17", "A13", "VDD"),
}

POWER = {"VDD", "VDDQ", "VSS", "VSSQ", "VPP"}
NO_CONNECT = {"NF", "NC"}


def _type(name):
    if name in POWER:
        return "power_in"
    if name in NO_CONNECT:
        return "no_connect"
    if name.startswith("DQ"):
        return "bidirectional"           # DQ0..DQ3, DQS_t, DQS_c
    if name == "ALERT_n":
        return "open_collector"
    if name == "ZQ":
        return "passive"
    return "input"


BALLS = {}
for _row, _names in _MATRIX.items():
    for _col, _name in zip(COLS, _names):
        BALLS[f"{_row}{_col}"] = (_name, _type(_name))
assert len(BALLS) == 78, len(BALLS)

SIGNALS = [n for n, _t in BALLS.values()]


def ball_offset(ball):
    """Ball centre in footprint coordinates (mm), grid centred on the body:
    x grows with column (column 5 at the centre), y grows with row (row G at
    the centre)."""
    row, col = ball[0], int(ball[1:])
    return (round((col - 5) * PITCH, 4), round((ROWS.index(row) - 6) * PITCH, 4))
