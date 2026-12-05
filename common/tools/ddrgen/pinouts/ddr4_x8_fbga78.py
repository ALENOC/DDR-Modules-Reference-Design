"""JEDEC DDR4 x8 78-ball FBGA ball assignment (top view).

Source: Micron 16Gb DDR4 SDRAM data sheet, Figure "78-Ball x4, x8 Ball
Assignments" (Rev. H 8/2021); matches the KiCad stock H5AN8G8NAFR symbol.
Ball pitch 0.8 mm, columns 1-3 and 7-9 populated, rows A-N (no I).
Names follow the x8 function; multiplexed pins keep both names.
"""

ROWS = "ABCDEFGHJKLMN"
COLS = (1, 2, 3, 7, 8, 9)
PITCH = 0.8

# ball: (name, kicad electrical type)
BALLS = {
    "A1": ("VDD", "power_in"), "A2": ("VSSQ", "power_in"), "A3": ("TDQS_c", "output"),
    "A7": ("DM_n/DBI_n/TDQS_t", "bidirectional"), "A8": ("VSSQ", "power_in"), "A9": ("VSS", "power_in"),
    "B1": ("VPP", "power_in"), "B2": ("VDDQ", "power_in"), "B3": ("DQS_c", "bidirectional"),
    "B7": ("DQ1", "bidirectional"), "B8": ("VDDQ", "power_in"), "B9": ("ZQ", "passive"),
    "C1": ("VDDQ", "power_in"), "C2": ("DQ0", "bidirectional"), "C3": ("DQS_t", "bidirectional"),
    "C7": ("VDD", "power_in"), "C8": ("VSS", "power_in"), "C9": ("VDDQ", "power_in"),
    "D1": ("VSSQ", "power_in"), "D2": ("DQ4", "bidirectional"), "D3": ("DQ2", "bidirectional"),
    "D7": ("DQ3", "bidirectional"), "D8": ("DQ5", "bidirectional"), "D9": ("VSSQ", "power_in"),
    "E1": ("VSS", "power_in"), "E2": ("VDDQ", "power_in"), "E3": ("DQ6", "bidirectional"),
    "E7": ("DQ7", "bidirectional"), "E8": ("VDDQ", "power_in"), "E9": ("VSS", "power_in"),
    "F1": ("VDD", "power_in"), "F2": ("C2/ODT1", "input"), "F3": ("ODT", "input"),
    "F7": ("CK_t", "input"), "F8": ("CK_c", "input"), "F9": ("VDD", "power_in"),
    "G1": ("VSS", "power_in"), "G2": ("C0/CKE1", "input"), "G3": ("CKE", "input"),
    "G7": ("CS_n", "input"), "G8": ("C1/CS1_n", "input"), "G9": ("TEN", "input"),
    "H1": ("VDD", "power_in"), "H2": ("WE_n/A14", "input"), "H3": ("ACT_n", "input"),
    "H7": ("CAS_n/A15", "input"), "H8": ("RAS_n/A16", "input"), "H9": ("VSS", "power_in"),
    "J1": ("VREFCA", "power_in"), "J2": ("BG0", "input"), "J3": ("A10/AP", "input"),
    "J7": ("A12/BC_n", "input"), "J8": ("BG1", "input"), "J9": ("VDD", "power_in"),
    "K1": ("VSS", "power_in"), "K2": ("BA0", "input"), "K3": ("A4", "input"),
    "K7": ("A3", "input"), "K8": ("BA1", "input"), "K9": ("VSS", "power_in"),
    "L1": ("RESET_n", "input"), "L2": ("A6", "input"), "L3": ("A0", "input"),
    "L7": ("A1", "input"), "L8": ("A5", "input"), "L9": ("ALERT_n", "open_collector"),
    "M1": ("VDD", "power_in"), "M2": ("A8", "input"), "M3": ("A2", "input"),
    "M7": ("A9", "input"), "M8": ("A7", "input"), "M9": ("VPP", "power_in"),
    "N1": ("VSS", "power_in"), "N2": ("A11", "input"), "N3": ("PAR", "input"),
    "N7": ("A17", "input"), "N8": ("A13", "input"), "N9": ("VDD", "power_in"),
}
assert len(BALLS) == 78


def ball_offset(ball: str):
    """Ball centre in footprint coordinates (mm), KiCad stock FBGA-78 convention:
    A1 at (-3.2, -4.8), x grows with column, y grows with row."""
    r = ROWS.index(ball[0])
    c = int(ball[1:])
    return ((c - 5) * PITCH, (r - 6) * PITCH)
