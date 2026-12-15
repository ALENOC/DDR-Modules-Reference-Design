"""Build a DDR5 UDIMM engineering SPD from verified, lot-specific fields.

Byte positions follow JESD400-5. Electrical timing follows SK hynix
32Gb DDR5 SDRAM M-die Rev. 1.2, sections 1.1, 1.2, 10.7 and 13.3.3 and
Table 67. The generator requires external data for the remaining fields.
"""

import argparse
from binascii import crc_hqx
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


# Supplied fields are already encoded per the corresponding JESD400-5 table.
# The same SDRAM design is installed on both ranks, so the second SDRAM
# feature and refresh fields for an asymmetric module stay zero.
PROFILE_FIELDS = {
    "dram_features": (12, 3),
    "rfm": (54, 2),
    "arfm_a": (58, 2),
    "arfm_b": (62, 2),
    "arfm_c": (66, 2),
    "spd_hub": (194, 4),
    "pmic": (198, 4),
    "module_thickness": (231, 1),
    "module_attributes": (233, 1),
    "assembly_identity": (512, 9),
    "dram_identity": (552, 3),
}

CAS_LATENCIES = (22, 26, 28, 30, 32, 36, 40, 42, 46, 50)
TIMINGS = (
    (20, 357),     # tCKAVGmin, ps
    (22, 1010),    # tCKAVGmax, ps
    (30, 16000),   # tAA, ps
    (32, 16000),   # tRCD, ps
    (34, 16000),   # tRP, ps
    (36, 32000),   # tRAS, ps
    (38, 48000),   # tRC, ps
    (40, 30000),   # tWR, ps
    (42, 410),     # tRFC1, ns
    (44, 220),     # tRFC2, ns
    (46, 190),     # tRFCsb, ns
)
SECONDARY = (
    (70, 5000, 8),     # tRRD_L
    (73, 5000, 8),     # tCCD_L, BL16
    (76, 20000, 32),   # tCCD_L_WR
    (79, 10000, 16),   # tCCD_L_WR2
    (82, 11428, 32),   # tFAW, x8 (1 KB page)
    (85, 10000, 16),   # tCCD_L_WTR
    (88, 2500, 4),     # tCCD_S_WTR
    (91, 7500, 12),    # tRTP
)


def profile_bytes(profile, name, size):
    value = profile.get(name)
    if not isinstance(value, str):
        raise ValueError(f"{name} requires {size} verified bytes in hexadecimal")
    try:
        data = bytes.fromhex(value)
    except ValueError as exc:
        raise ValueError(f"{name} is not valid hexadecimal") from exc
    if len(data) != size:
        raise ValueError(f"{name} requires exactly {size} bytes, got {len(data)}")
    if name in {"spd_hub", "pmic", "dram_identity"} and not any(data):
        raise ValueError(f"{name} must identify the installed component")
    return data


def build(profile):
    if not isinstance(profile, dict):
        raise ValueError("the profile must be a JSON object")
    missing = PROFILE_FIELDS.keys() - profile.keys()
    unexpected = profile.keys() - PROFILE_FIELDS.keys()
    if missing or unexpected:
        raise ValueError(f"missing fields: {', '.join(sorted(missing)) or 'none'}; "
                         f"unknown fields: {', '.join(sorted(unexpected)) or 'none'}")

    spd = bytearray(1024)
    spd[0] = 0x30  # 1024-byte hub, production encoding
    spd[1] = 0x10  # Base configuration revision 1.0
    spd[2] = 0x12  # DDR5 SDRAM
    spd[3] = 0x02  # UDIMM, non-hybrid
    spd[4] = 0x06  # 32 Gb, monolithic die
    spd[5] = 0x01  # 17 row bits, 10 column bits
    spd[6] = 0x20  # x8 DQ width
    spd[7] = 0x62  # Eight bank groups, four banks per group
    # Bytes 16-19 are zero for nominal VDD/VDDQ 1.1 V, VPP 1.8 V and
    # standard SDRAM core timings.
    for offset, value in TIMINGS:
        spd[offset:offset + 2] = value.to_bytes(2, "little")
    cl_bitmap = sum(1 << ((latency - 20) // 2) for latency in CAS_LATENCIES)
    spd[24:29] = cl_bitmap.to_bytes(5, "little")
    for offset, ps, nck in SECONDARY:
        spd[offset:offset + 2] = ps.to_bytes(2, "little")
        spd[offset + 2] = nck

    spd[192] = 0x10  # Module-specific revision 1.0
    spd[230] = 0x11  # 31.25 mm nominal board outline
    spd[232] = 0x1F  # Custom module with no matching JEDEC raw card
    spd[234] = 0x08  # Two symmetrical package ranks per channel
    spd[235] = 0x22  # Two 32-bit subchannels, no external ECC
    spd[521:551] = b"DMRD-D5U64G2R8-5600".ljust(30, b" ")
    spd[551] = 0x01  # PCB revision 0.1

    for name, (offset, size) in PROFILE_FIELDS.items():
        spd[offset:offset + size] = profile_bytes(profile, name, size)

    spd[510:512] = crc_hqx(spd[:510], 0).to_bytes(2, "little")
    return bytes(spd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path,
                        help="JSON file with measured or supplier-specified SPD fields")
    parser.add_argument("--output", required=True, type=Path,
                        help="explicit output path for the 1024-byte engineering image")
    parser.add_argument("--spdr", default=shutil.which("spdr"),
                        help="optional independent SPD decoder, defaults to spdr on PATH")
    args = parser.parse_args()
    try:
        image = build(json.loads(args.profile.read_text(encoding="utf-8")))
        if args.spdr:
            executable = shutil.which(args.spdr)
            if executable is None:
                raise ValueError(f"SPD decoder not found: {args.spdr}")
            with tempfile.TemporaryDirectory(prefix="ddr5-spd-") as directory:
                candidate = Path(directory) / "candidate.bin"
                candidate.write_bytes(image)
                subprocess.run([executable, "decode", str(candidate)], check=True)
                lint = subprocess.run([executable, "lint", "--json", str(candidate)],
                                      capture_output=True, text=True)
                if lint.returncode not in (0, 1):
                    raise ValueError(f"spdr lint exited with status {lint.returncode}: {lint.stderr}")
                findings = json.loads(lint.stdout)
                for finding in findings:
                    print(f"spdr {finding['severity']}: {finding['message']}")
                if any(finding["severity"] == "error" for finding in findings):
                    raise ValueError("the independent SPD linter reported errors")
        args.output.write_bytes(image)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f"SPD generation failed: {exc}\n")
    print(f"Wrote {len(image)} bytes to {args.output}")


if __name__ == "__main__":
    main()
