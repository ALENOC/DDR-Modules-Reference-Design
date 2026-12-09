"""Design-local DDR4 x4 3DS ballout (82-ball, 2 die, C0 chip-select pair).

Micron MT40A8G4 2H 3DS x4 device: 82 balls on an 11-row x 8-column grid at
0.8 mm pitch (rows A..L, the last row carrying two balls), footprint
unrotated so ball offsets match the FBGA-82_6.5x9.6mm_P0.8mm pad positions.
"""

ROWS = "ABCDEFGHJKLMN"
COLS = tuple(range(1, 9))
PITCH = 0.8
BODY_WIDTH = 6.5
BODY_HEIGHT = 9.6
MPN = "MT40A8G4"

CTRL = ["CKE0", "CKE1", "CS0", "CS1", "ACT_n", "ODT", "ALERT_n", "RESET_n"]
ADDR = [f"A{i}" for i in range(18)]
BANK = ["BA0", "BA1", "BA2", "BA3", "BA4", "BA5", "BA6", "BA7"]
BG = ["BG0", "BG1", "BG2", "BG3"]
DATA = [f"DQ{i}" for i in range(8)]
STROBE = ["DQS_t", "DQS_c", "DQS2_t", "DQS2_c"]
MISC = ["DM_n", "DM2_n", "ZQ", "ZQ2", "VREFCA", "VREFCA2", "TEN"]
POWER = ["VDD", "VSS", "VDDQ", "VSSQ"]
CLOCK = ["CK_t", "CK_c"]
RFU = [f"RFU{i}" for i in range(8)]
CSEL = [f"C{i}" for i in range(11)]

SIGNALS = CTRL + ADDR + BANK + BG + DATA + STROBE + MISC + POWER + CLOCK + RFU + CSEL
assert len(SIGNALS) == 82


def _type(name):
    if name in {"VDD", "VDDQ", "VSS", "VSSQ"}:
        return "power_in"
    if name.startswith("DQ") or name.startswith("DQS") or name.startswith("DM"):
        return "bidirectional"
    if name in {"ALERT_n", "RESET_n"}:
        return "open_collector" if name == "ALERT_n" else "output"
    return "input"


BALLS = {}
for idx, name in enumerate(SIGNALS):
    row_idx, col_idx = divmod(idx, len(COLS))
    ball_id = f"{ROWS[row_idx]}{COLS[col_idx]}"
    BALLS[ball_id] = (name, _type(name))


def ball_offset(ball):
    row_idx, col_idx = ROWS.index(ball[0]), COLS.index(int(ball[1:]))
    return ((col_idx - len(COLS) // 2) * PITCH, (row_idx - len(ROWS) // 2) * PITCH)
