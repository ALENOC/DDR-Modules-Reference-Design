"""DDR4 288-pin UDIMM edge connector pinout and contact geometry.

Source: Micron DDR4 SDRAM UDIMM data sheets (Table "Pin Assignments", e.g.
atf4c512x64az Rev. E and atf16c2gx64az Rev. F), which reproduce the JEDEC
288-pin UDIMM assignment. Front side carries pins 1-144, back side 145-288;
pin 145 sits directly behind pin 1.

Geometry (Micron module drawing, JEDEC MO-309 family):
  * contact pitch 0.85 mm, contact width 0.60 mm
  * pin 1 and pin 144 centres are 3.35 mm from the left/right card edges
  * key gap between pins 77/78 (front) and 221/222 (back): 5.95 mm centre to
    centre, so pins 78..144 are shifted by 5.10 mm compared with a uniform pitch
  * curved contact edge: the card bottom is 0.5 mm higher at both ends. Seen from
    the front with pin 1 on the left: 28.9 mm raised from pin 1, 10.2 mm ramp,
    25.5 mm low up to pin 77; after the key 22.95 mm low, 10.2 mm ramp, 22.95 mm
    raised up to pin 144.
"""

PITCH = 0.85
CONTACT_WIDTH = 0.60
PIN1_X = 3.35            # from the left card edge (front view)
KEY_PITCH = 5.95         # pin 77 to pin 78 centre distance
CARD_LENGTH = 133.35
CARD_HEIGHT = 31.25
EDGE_RISE = 0.50         # bottom edge rise at both ends
# Ramp definition along x (front view), measured on the card edge
RAMP_LEFT = (PIN1_X + 28.9, PIN1_X + 28.9 + 10.2)                  # 32.25 .. 42.45
_PIN78_X = PIN1_X + 76 * PITCH + KEY_PITCH                          # 73.90
RAMP_RIGHT = (_PIN78_X + 22.95, _PIN78_X + 22.95 + 10.2)            # 96.85 .. 107.05
KEY_CENTER_X = PIN1_X + 76 * PITCH + KEY_PITCH / 2                  # 70.925
KEY_WIDTH = 1.50          # 0.75 mm radius slot
KEY_DEPTH = 4.0           # notch depth from the lowest edge (approximate, verify)

FRONT = {
    1: "NC", 2: "VSS", 3: "DQ4", 4: "VSS", 5: "DQ0", 6: "VSS", 7: "DM0_n/DBI0_n", 8: "NC",
    9: "VSS", 10: "DQ6", 11: "VSS", 12: "DQ2", 13: "VSS", 14: "DQ12", 15: "VSS", 16: "DQ8",
    17: "VSS", 18: "DM1_n/DBI1_n", 19: "NC", 20: "VSS", 21: "DQ14", 22: "VSS", 23: "DQ10",
    24: "VSS", 25: "DQ20", 26: "VSS", 27: "DQ16", 28: "VSS", 29: "DM2_n/DBI2_n", 30: "NC",
    31: "VSS", 32: "DQ22", 33: "VSS", 34: "DQ18", 35: "VSS", 36: "DQ28", 37: "VSS", 38: "DQ24",
    39: "VSS", 40: "DM3_n/DBI3_n", 41: "NC", 42: "VSS", 43: "DQ30", 44: "VSS", 45: "DQ26",
    46: "VSS", 47: "CB4", 48: "VSS", 49: "CB0", 50: "VSS", 51: "DM8_n/DBI8_n", 52: "NC",
    53: "VSS", 54: "CB6", 55: "VSS", 56: "CB2", 57: "VSS", 58: "RESET_n", 59: "VDD",
    60: "CKE0", 61: "VDD", 62: "ACT_n", 63: "BG0", 64: "VDD", 65: "A12/BC_n", 66: "A9",
    67: "VDD", 68: "A8", 69: "A6", 70: "VDD", 71: "A3", 72: "A1", 73: "VDD", 74: "CK0_t",
    75: "CK0_c", 76: "VDD", 77: "VTT", 78: "EVENT_n", 79: "A0", 80: "VDD", 81: "BA0",
    82: "RAS_n/A16", 83: "VDD", 84: "CS0_n", 85: "VDD", 86: "CAS_n/A15", 87: "ODT0",
    88: "VDD", 89: "CS1_n", 90: "VDD", 91: "ODT1", 92: "VDD", 93: "NC", 94: "VSS",
    95: "DQ36", 96: "VSS", 97: "DQ32", 98: "VSS", 99: "DM4_n/DBI4_n", 100: "NC", 101: "VSS",
    102: "DQ38", 103: "VSS", 104: "DQ34", 105: "VSS", 106: "DQ44", 107: "VSS", 108: "DQ40",
    109: "VSS", 110: "DM5_n/DBI5_n", 111: "NC", 112: "VSS", 113: "DQ46", 114: "VSS",
    115: "DQ42", 116: "VSS", 117: "DQ52", 118: "VSS", 119: "DQ48", 120: "VSS",
    121: "DM6_n/DBI6_n", 122: "NC", 123: "VSS", 124: "DQ54", 125: "VSS", 126: "DQ50",
    127: "VSS", 128: "DQ60", 129: "VSS", 130: "DQ56", 131: "VSS", 132: "DM7_n/DBI7_n",
    133: "NC", 134: "VSS", 135: "DQ62", 136: "VSS", 137: "DQ58", 138: "VSS", 139: "SA0",
    140: "SA1", 141: "SCL", 142: "VPP", 143: "VPP", 144: "NC",
}

BACK = {
    145: "NC", 146: "VREFCA", 147: "VSS", 148: "DQ5", 149: "VSS", 150: "DQ1", 151: "VSS",
    152: "DQS0_c", 153: "DQS0_t", 154: "VSS", 155: "DQ7", 156: "VSS", 157: "DQ3", 158: "VSS",
    159: "DQ13", 160: "VSS", 161: "DQ9", 162: "VSS", 163: "DQS1_c", 164: "DQS1_t", 165: "VSS",
    166: "DQ15", 167: "VSS", 168: "DQ11", 169: "VSS", 170: "DQ21", 171: "VSS", 172: "DQ17",
    173: "VSS", 174: "DQS2_c", 175: "DQS2_t", 176: "VSS", 177: "DQ23", 178: "VSS", 179: "DQ19",
    180: "VSS", 181: "DQ29", 182: "VSS", 183: "DQ25", 184: "VSS", 185: "DQS3_c", 186: "DQS3_t",
    187: "VSS", 188: "DQ31", 189: "VSS", 190: "DQ27", 191: "VSS", 192: "CB5", 193: "VSS",
    194: "CB1", 195: "VSS", 196: "DQS8_c", 197: "DQS8_t", 198: "VSS", 199: "CB7", 200: "VSS",
    201: "CB3", 202: "VSS", 203: "CKE1", 204: "VDD", 205: "NC", 206: "VDD", 207: "BG1",
    208: "ALERT_n", 209: "VDD", 210: "A11", 211: "A7", 212: "VDD", 213: "A5", 214: "A4",
    215: "VDD", 216: "A2", 217: "VDD", 218: "CK1_t", 219: "CK1_c", 220: "VDD", 221: "VTT",
    222: "PARITY", 223: "VDD", 224: "BA1", 225: "A10/AP", 226: "VDD", 227: "NC",
    228: "WE_n/A14", 229: "VDD", 230: "NC", 231: "VDD", 232: "A13", 233: "VDD", 234: "NC",
    235: "NC", 236: "VDD", 237: "NC", 238: "SA2", 239: "VSS", 240: "DQ37", 241: "VSS",
    242: "DQ33", 243: "VSS", 244: "DQS4_c", 245: "DQS4_t", 246: "VSS", 247: "DQ39", 248: "VSS",
    249: "DQ35", 250: "VSS", 251: "DQ45", 252: "VSS", 253: "DQ41", 254: "VSS", 255: "DQS5_c",
    256: "DQS5_t", 257: "VSS", 258: "DQ47", 259: "VSS", 260: "DQ43", 261: "VSS", 262: "DQ53",
    263: "VSS", 264: "DQ49", 265: "VSS", 266: "DQS6_c", 267: "DQS6_t", 268: "VSS", 269: "DQ55",
    270: "VSS", 271: "DQ51", 272: "VSS", 273: "DQ61", 274: "VSS", 275: "DQ57", 276: "VSS",
    277: "DQS7_c", 278: "DQS7_t", 279: "VSS", 280: "DQ63", 281: "VSS", 282: "DQ59", 283: "VSS",
    284: "VDDSPD", 285: "SDA", 286: "VPP", 287: "VPP", 288: "VPP",
}

PINS = {**FRONT, **BACK}
assert len(PINS) == 288 and sorted(PINS) == list(range(1, 289))


def contact_x(pin: int) -> float:
    """Contact centre x in mm from the left card edge, front view."""
    i = pin - 1 if pin <= 144 else pin - 145
    x = PIN1_X + i * PITCH
    if i >= 77:  # pins 78..144 / 222..288 are past the key
        x += KEY_PITCH - PITCH
    return x


def edge_rise(x: float) -> float:
    """Height of the card bottom edge above its lowest point at position x."""
    a0, a1 = RAMP_LEFT
    b0, b1 = RAMP_RIGHT
    if x <= a0 or x >= b1:
        return EDGE_RISE
    if x < a1:
        return EDGE_RISE * (a1 - x) / (a1 - a0)
    if x <= b0:
        return 0.0
    return EDGE_RISE * (x - b0) / (b1 - b0)


def side(pin: int) -> str:
    return "front" if pin <= 144 else "back"
