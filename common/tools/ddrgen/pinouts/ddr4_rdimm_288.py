"""288-pin DDR4 RDIMM edge contacts (x4 RDIMM functions).

Starts from the shared 288-pin table (common/tools/ddrgen/pinouts/ddr4_udimm_288.py)
and applies the RDIMM assignments of Micron "288-Pin DDR4 RDIMM" Table 4 (Pin
Assignments, asf36c4gx72pz Rev. F): on an x4 RDIMM the DM/DBI contacts and their
NC neighbours carry the second nibble strobes DQS9..DQS17, and the register chip
ID inputs C0..C2 and address A17 are present. The other 267 contacts are
identical in both tables (checked contact by contact against Table 4).
"""

from ddrgen.pinouts.ddr4_udimm_288 import PINS as _UDIMM

RDIMM_OVERRIDES = {
    7: "DQS9_t", 8: "DQS9_c",
    18: "DQS10_t", 19: "DQS10_c",
    29: "DQS11_t", 30: "DQS11_c",
    40: "DQS12_t", 41: "DQS12_c",
    51: "DQS17_t", 52: "DQS17_c",
    99: "DQS13_t", 100: "DQS13_c",
    110: "DQS14_t", 111: "DQS14_c",
    121: "DQS15_t", 122: "DQS15_c",
    132: "DQS16_t", 133: "DQS16_c",
    93: "CS2_n/C0",
    234: "A17",
    235: "NC/C2",
    237: "CS3_n/C1",
}

PINS = dict(_UDIMM)
PINS.update(RDIMM_OVERRIDES)
assert len(PINS) == 288
