"""SK hynix 32 Gb M-die x8 SDP, 82-ball MO-210-AN, top view.

SK hynix DDR5 SDRAM 32Gb M-die Rev 1.2, sections 1.1 and 2.4.
"""

ROWS = "ABCDEFGHJKLMN"
COLS = (2, 3, 4, 8, 9, 10)
PITCH = 0.8
BODY_WIDTH = 9.0
BODY_HEIGHT = 11.3
MPN = "H5CG58MGBDX051"

_MATRIX = (
    "LBDQ VSS VPP ZQ VSS LBDQS",
    "VDD VDDQ DQ2 DQ3 VDDQ VDD",
    "VSS DQ0 DQS_t DM_n DQ1 VSS",
    "VDDQ VSS DQS_c TDQS_c VSS VDDQ",
    "VDD DQ4 DQ6 DQ7 DQ5 VDD",
    "VSS VDDQ VSS VSS VDDQ VSS",
    "CA_ODT MIR VDD CK_t VDDQ TEN",
    "ALERT_n VSS CS_n CK_c VSS VDD",
    "VDDQ CA4 CA0 CA1 CA5 VDDQ",
    "VDD CA6 CA2 CA3 CA7 VDD",
    "VDDQ VSS CA8 CA9 VSS VDDQ",
    "CAI CA10 CA12 CA13 CA11 RESET_n",
    "VDD VSS VDD VPP VSS VDD",
)


def _type(name):
    if name in {"VDD", "VDDQ", "VPP", "VSS"}:
        return "power_in"
    if name.startswith("DQ") or name == "DM_n":
        return "bidirectional"
    if name == "TDQS_c":
        return "no_connect"
    if name == "ZQ":
        return "passive"
    if name in {"LBDQ", "LBDQS", "ALERT_n"}:
        return "open_collector" if name == "ALERT_n" else "output"
    return "input"


BALLS = {
    f"{row}{col}": (name, _type(name))
    for row, signals in zip(ROWS, _MATRIX, strict=True)
    for col, name in zip(COLS, signals.split(), strict=True)
}
BALLS.update({pin: ("DNU", "no_connect") for pin in ("A1", "A11", "N1", "N11")})


def ball_offset(ball):
    row, col = ball[0], int(ball[1:])
    return (col - 6) * PITCH, (ROWS.index(row) - 6) * PITCH
