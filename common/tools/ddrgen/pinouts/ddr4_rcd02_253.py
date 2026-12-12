"""DDR4 RCD02 253-ball FCBGA, MO-307A dual-pitch grid.

Ballout transcribed cell by cell from JEDEC JESD82-31A.01 Table 20 ("Ball
Assignment - 253-ball FCBGA, 15 x 20 Grid, TOP VIEW", standard page 60) and the
pin types from Table 21 ("Terminal Functions", pages 61 to 63). Package per the
ddr_modules footprint FBGA-253_8x13.5mm_P0.5x0.65mm: MO-307A dual pitch,
0.5 mm per column and 0.65 mm per row, 8.0 mm x 13.5 mm body, 20 row letters
(A..Y, no I/O/Q/S/X/Z) over 15 columns, 253 balls over 300 cells, 47 empty.

Naming follows the standard: the D* balls are the host side inputs from the
edge connector, the QA* balls drive the DRAMs of side A, the QB* balls the
DRAMs of side B, Y0..Y3 are the redriven DRAM clocks. Dual-function balls keep
both names joined by "/" (RDIMM function first). The B* balls (BCOM, BCK,
BODT, BCKE, BVrefCA) serve LRDIMM data buffers and are unused on an RDIMM.
"""

ROWS = "ABCDEFGHJKLMNPRTUVWY"
COLS = tuple(range(1, 16))
PITCH_X = 0.50   # column pitch, 0.5 mm (MO-307A dual pitch)
PITCH_Y = 0.65   # row pitch, 0.65 mm (MO-307A dual pitch)
BODY_WIDTH = 8.0
BODY_HEIGHT = 13.5
MPN = "4RCD0232K"

_ = ""
_MATRIX = {
    "A": ("NU", "QAPAR", "QAA17", "QAA13", "QAA11", "QAA8", "RFU0", "ZQCAL", "RFU1",
          "QBA8", "QBA11", "QBA13", "QBA17", "QBPAR", "NU"),
    "B": ("QAA9", "QAA2", "VSS", "VSS", "QAA7", _, "VDD", "VDD", "VDD",
          _, "QBA7", "VSS", "VSS", "QBA2", "QBA9"),
    "C": ("QAA0", "VDD", "VDD", "QAA5", _, "VSS", "VSS", "VDD", "VSS",
          "VSS", _, "QBA5", "VDD", "VDD", "QBA0"),
    "D": ("QAA1", "QAA6", "VSS", "VSS", "QAA3", _, "VDD", "VDD", "VDD",
          _, "QBA3", "VSS", "VSS", "QBA6", "QBA1"),
    "E": ("QAA10", "VDD", "VDD", "QABG0", _, "QABA1", _, "VDD", _,
          "QBBA1", _, "QBBG0", "VDD", "VDD", "QBA10"),
    "F": ("QAA4", "QABA0", "VSS", "VSS", "QABG1", _, "VSS", "VSS", "VSS",
          _, "QBBG1", "VSS", "VSS", "QBBA0", "QBA4"),
    "G": ("QAA12", "VDD", "VDD", "QAC0/QACS2_n", _, "VDD", "VDD", "VSS", "VDD",
          "VDD", _, "QBC0/QBCS2_n", "VDD", "VDD", "QBA12"),
    "H": ("QAA14/QAWE_n", "QAA16/QARAS_n", "VSS", "VSS", "QACKE0", _, "VSS", "VSS", "VSS",
          _, "QBCKE0", "VSS", "VSS", "QBA16/QBRAS_n", "QBA14/QBWE_n"),
    "J": ("QAACT_n", "VDD", "VDD", "QAC1/QACS3_n", _, "VDD", "VDD", "VSS", "VDD",
          "VDD", _, "QBC1/QBCS3_n", "VDD", "VDD", "QBACT_n"),
    "K": ("QAA15/QACAS_n", "QACS0_n", "VSS", "VSS", "QACS1_n", _, "VSS", "VSS", "VSS",
          _, "QBCS1_n", "VSS", "VSS", "QBCS0_n", "QBA15/QBCAS_n"),
    "L": ("QACKE1", "VDD", "VDD", "QAODT1", _, "VDD", "VDD", "VSS", "VDD",
          "VDD", _, "QBODT1", "VDD", "VDD", "QBCKE1"),
    "M": ("QAC2", "QAODT0", "VSS", "VSS", "ALERT_n", _, "VSS", "VSS", "VSS",
          _, "QRST_n", "VSS", "VSS", "QBODT0", "QBC2"),
    "N": ("RFU2/LCKE", "SA2", "VDD", "BCOM3", _, "BCKE", _, "BCOM1", _,
          "BVrefCA", _, "VDDSPD", "VDD", "SCL", "SDA"),
    "P": ("DRST_n", "ERROR_IN_n", "VDD", _, "BCK_t", _, "BCOM0", _, "SA0",
          _, "BCOM2", _, "VDD", "DC1/DCS3_n", "DC0/DCS2_n"),
    "R": ("DCKE1", "DCKE0", "VSS", _, "BCK_c", _, "QVrefCA", "PVSS", _,
          "VrefCA", "AVDD", "AVDD", "VSS", "DA13", "DA17"),
    "T": ("DACT_n", "DBG0", "VSS", _, "RFU3/LCOM2", _, "BODT", "PVSS", "SA1",
          _, "AVSS", "AVSS", "VSS", "DODT1", "DC2"),
    "U": ("DA11", "DA12", "VDD", _, "Y1_t", _, "Y3_t/LCK_t", "PVDD", "Y2_t/LCOM1",
          _, "Y0_t", _, "VDD", "DCS1_n", "DA14/DWE_n"),
    "V": ("DA9", "DBG1", "VDD", _, "Y1_c", _, "Y3_c/LCK_c", "PVDD", "Y2_c/LCOM0",
          _, "Y0_c", _, "VDD", "DA15/DCAS_n", "DODT0"),
    "W": ("DA7", "DA8", "VSS", "VSS", "VDD", "VDD", "BFUNC", "VSS", "VSS",
          "VDD", "VDD", "VSS", "VSS", "DA16/DRAS_n", "DCS0_n"),
    "Y": ("NU", "DA5", "DA6", "DA4", "DA3", "DA1", "DA2", "CK_t", "CK_c",
          "DPAR", "DA0", "DBA1", "DBA0", "DA10", "NU"),
}

POWER = {"VDD", "VSS", "AVDD", "AVSS", "PVDD", "PVSS", "VDDSPD"}
NO_CONNECT = {"NU", "RFU0", "RFU1", "RFU2/LCKE", "RFU3/LCOM2"}


def _type(name):
    """KiCad pin type from JESD82-31A.01 Table 21."""
    base = name.split("/")[0]
    if name in POWER:
        return "power_in"
    if name in NO_CONNECT:
        return "no_connect"
    if base == "ALERT_n":
        return "open_collector"          # open drain error output
    if base == "SDA":
        return "bidirectional"           # open drain I/O
    if base == "ZQCAL":
        return "passive"                 # driver calibration reference
    if base.startswith(("QA", "QB", "Y")) or base == "QRST_n" or base == "QVrefCA":
        return "output"                  # register outputs to the DRAMs
    if base.startswith(("BCOM", "BCK", "BODT", "BCKE", "BVrefCA")):
        return "output"                  # LRDIMM data buffer control, unused here
    return "input"                       # D* host inputs, CK, DRST_n, ERROR_IN_n, SA, SCL, BFUNC, VrefCA


BALLS = {}
for row, signals in _MATRIX.items():
    assert len(signals) == len(COLS), row
    for col_idx, name in enumerate(signals):
        if name:
            BALLS[f"{row}{COLS[col_idx]}"] = (name, _type(name))
assert len(BALLS) == 253, len(BALLS)


def ball_offset(ball):
    """Ball centre in footprint coordinates (mm), grid centred on the body:
    x grows with column at 0.5 mm, y grows with row at 0.65 mm."""
    row, col = ball[0], int(ball[1:])
    return ((col - 8) * PITCH_X,
            round((ROWS.index(row) - (len(ROWS) - 1) / 2) * PITCH_Y, 4))
