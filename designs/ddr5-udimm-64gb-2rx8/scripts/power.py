"""DDR5 UDIMM PMIC and SPD hub reference circuit.

Richtek RTQ5132 DSQ5132-07, sections 7-8 and Figure 4.
Renesas SPD5118 R10DS0299EU0111, sections 1.1-1.2 and 2.6.1.
JEDEC JESD308B, sections 6 and 8.9, and JESD301-2, Figure 17.

Require independent SWA/SWB outputs, the correct voltage and enable sequence,
and the JESD308B soft-stop settings. Verify the PMIC order code and MTP
configuration before powering DRAM. Check loading and effective capacitance
on all rails, and route feedback with dedicated sense paths to the load.
"""

PMIC = "RTQ5132"
HUB = "SPD5118"
POWER_IC_PINS = {
    PMIC: {
        "1": ("NC", "passive"),
        "2": ("BOOT_SWA", "passive"),
        "3": ("VINA", "power_in"),
        "4": ("SWA", "power_out"),
        "5": ("PGND", "power_in"),
        "6": ("SWB", "power_out"),
        "7": ("VINB", "power_in"),
        "8": ("BOOT_SWB", "passive"),
        "9": ("NC", "passive"),
        "10": ("PID", "input"),
        "11": ("SWB_FB_P", "input"),
        "12": ("VIN", "power_in"),
        "13": ("AGND", "power_in"),
        "14": ("VLDO_1.8V", "power_out"),
        "15": ("NC", "passive"),
        "16": ("VLDO_1.0V", "power_out"),
        "17": ("SDA", "bidirectional"),
        "18": ("SCL", "input"),
        "19": ("PGND", "power_in"),
        "20": ("SWC", "power_out"),
        "21": ("VINC", "power_in"),
        "22": ("BOOT_SWC", "passive"),
        "23": ("NC", "passive"),
        "24": ("GSI_n", "passive"),  # Open-drain output strapped to VSS per JESD308B.
        "25": ("SWC_FB_P", "input"),
        "26": ("PWR_GOOD", "bidirectional"),
        "27": ("SWA_FB_P", "input"),
        "28": ("VR_EN", "input"),
    },
    HUB: {
        "1": ("LSDA", "bidirectional"),
        "2": ("HSDA", "bidirectional"),
        "3": ("HSCL", "input"),
        "4": ("LSCL", "output"),
        "5": ("VDDSPD", "power_in"),
        "6": ("VSS", "power_in"),
        "7": ("VIO", "power_in"),
        "8": ("HSA", "input"),
        "9": ("EP", "power_in"),
    },
}
# the four corner pins have no connection inside the chip; ground copper on them carries heat away (data sheet 16.7)
PMIC_CORNERS = ("1", "9", "15", "23")
PMIC_NETS = dict(zip(POWER_IC_PINS[PMIC], (
    "GND", "BOOT_SWA", "VIN_BULK", "SWA", "GND", "SWB", "VIN_BULK", "BOOT_SWB",
    "GND", "GND", "VDDQ", "VIN_BULK", "GND", "VDDSPD", "GND", "VIO_1V0",
    "LSDA", "LSCL", "GND", "SWC", "VIN_BULK", "BOOT_SWC", "GND", "GND",
    "VPP", "PWR_GOOD", "VDD", "PWR_EN",
), strict=True))
HUB_NETS = dict(zip(POWER_IC_PINS[HUB], (
    "LSDA", "HSDA", "HSCL", "LSCL", "VDDSPD", "GND", "VIO_1V0", "HSA", "GND",
), strict=True))

FP_PMIC = "ddr5_modules:RTQ5132_WQFN-28_3x4mm"
FP_HUB = "ddr5_modules:SPD5118_DFN-8-1EP_2x3mm_P0.5mm"
FP_L = "Inductor_SMD:L_Taiyo-Yuden_MD-3030"
FP_R = "Resistor_SMD:R_0402_1005Metric"
FP_C = {
    "0402": "Capacitor_SMD:C_0402_1005Metric",
    "0603": "Capacitor_SMD:C_0603_1608Metric",
    "0805": "Capacitor_SMD:C_0805_2012Metric",
}

# The supply capacitors listed here are local to the PMIC and hub. The
# reference circuit's distributed capacitance represents the complete module.
CAPACITORS = (
    ("100n 10V", "0402", "BOOT_SWA", "SWA", "SWA bootstrap", (63.8, 6.7, 90, False)),
    ("100n 10V", "0402", "BOOT_SWB", "SWB", "SWB bootstrap", (63.8, 9.3, 90, False)),
    ("100n 10V", "0402", "BOOT_SWC", "SWC", "SWC bootstrap", (70.1, 6.1, 90, False)),
    ("100n 10V", "0402", "VIN_BULK", "GND", "VINA bypass", (64.8, 6.2, 0, True)),
    ("100n 10V", "0402", "VIN_BULK", "GND", "VINB bypass", (64.8, 10.1, 0, True)),
    ("100n 10V", "0402", "VIN_BULK", "GND", "VINC bypass", (69.4, 6.2, 0, True)),
    ("100n 10V", "0402", "VIN_BULK", "GND", "VIN analog bypass", (66.8, 10.9, 0, True)),
    ("22u 10V", "0805", "VIN_BULK", "GND", "VINA bulk", (61.0, 5.2, 0, True)),
    ("22u 10V", "0805", "VIN_BULK", "GND", "VINA bulk", (61.0, 7.6, 0, True)),
    ("22u 10V", "0805", "VIN_BULK", "GND", "VINB bulk", (61.0, 10.0, 0, True)),
    ("22u 10V", "0805", "VIN_BULK", "GND", "VINB bulk", (61.0, 12.4, 0, True)),
    ("22u 10V", "0805", "VIN_BULK", "GND", "VINC bulk", (73.0, 5.2, 0, True)),
    ("22u 10V", "0805", "VIN_BULK", "GND", "VINC bulk", (73.0, 7.6, 0, True)),
    ("4.7u 10V", "0603", "VIN_BULK", "GND", "VIN analog", (66.8, 12.6, 0, True)),
    ("4.7u", "0603", "VDDSPD", "GND", "1.8 V LDO output", (69.1, 12.3, 90, False)),
    ("4.7u", "0603", "VIO_1V0", "GND", "1.0 V LDO output", (70.7, 11.0, 90, False)),
    ("47u 6.3V", "0805", "VDD", "GND", "VDD output", (60.8, 2.8, 0, False)),
    ("47u 6.3V", "0805", "VDD", "GND", "VDD output", (64.4, 2.8, 0, False)),
    ("47u 6.3V", "0805", "VDDQ", "GND", "VDDQ output", (60.8, 13.2, 0, False)),
    ("47u 6.3V", "0805", "VDDQ", "GND", "VDDQ output", (60.8, 15.6, 0, False)),
    ("47u 6.3V", "0805", "VPP", "GND", "VPP output", (73.4, 10.8, 0, False)),
    ("47u 6.3V", "0805", "VPP", "GND", "VPP output", (73.4, 13.2, 0, False)),
    ("100n", "0402", "VDDSPD", "GND", "SPD supply bypass", (66.6, 15.9, 0, False)),
    ("1u", "0402", "VIO_1V0", "GND", "SPD local I/O bypass", (70.0, 14.8, 90, False)),
)
INDUCTORS = (
    ("L1", "0.47u", "SWA", "VDD", (61.0, 5.9, 180, False)),
    ("L2", "0.47u", "SWB", "VDDQ", (61.0, 10.0, 180, False)),
    ("L3", "1u", "SWC", "VPP", (73.0, 7.5, 0, False)),
)
PLACEMENT = {
    "U17": (67.0, 8.0, 0, False),
    "U18": (66.6, 13.4, 0, False),
    "R81": (67.5, 4.2, 0, False),
    **{ref: pos for ref, _, _, _, pos in INDUCTORS},
    **{f"C{i}": pos for i, (_, _, _, _, _, pos) in enumerate(CAPACITORS, 81)},
}


def add_parts(add):
    add("U17", f"ddr5_modules:{PMIC}", PMIC, FP_PMIC, PMIC_NETS, "power",
        "RTQ5132GQWF-310", "Single-phase PMIC; verify MTP before power-up")
    add("U18", f"ddr5_modules:{HUB}", HUB, FP_HUB, HUB_NETS, "power",
        "SPD5118-Y1B000NCG8", "1.0 V local bus with internal hub pull-ups")
    add("R81", "Device:R", "100k", FP_R, {"1": "PWR_GOOD", "2": "VDDSPD"},
        "power", note="Open-drain PWR_GOOD pull-up per RTQ5132 Figure 4")
    for ref, value, switch, rail, _ in INDUCTORS:
        add(ref, "Device:L", value, FP_L, {"1": switch, "2": rail},
            "power", note=f"{rail} buck inductor; verify ripple and saturation")
    for i, (value, size, rail, return_net, note, _) in enumerate(CAPACITORS, 81):
        add(f"C{i}", "Device:C", value, FP_C[size], {"1": rail, "2": return_net},
            "power", note=note)
