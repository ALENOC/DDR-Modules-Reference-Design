"""Inventory IBIS models for the DDR4 RDIMM 128GB parts.

The board carries the Micron MT40A8G4 32Gb x4 3DS DRAM and a single
DDR4RCD02 register. Neither has a publicly redistributable IBIS file, so this
script downloads nothing and only reports the access requirements; the IBIS
driven checks (si_ibis.py, si_overclock.py) are skipped on this board.
"""

import hashlib
import os
import sys
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
DESIGN_DIR = os.path.dirname(HERE)
IBIS_DIR = os.path.join(DESIGN_DIR, "models", "ibis")

MODELS = [
    {
        "vendor": "Micron",
        "part": "MT40A8G4 3DS (32Gb x4)",
        "file": None,
        "url": "https://www.micron.com/products/memory/dram-components/ddr4-sdram/part-catalog/part-detail/mt40a8g4",
        "access": "login (My Micron) / FAE",
        "note": "Requires My Micron portal login or an FAE request; no public IBIS for the x4 3DS part.",
    },
    {
        "vendor": "Renesas",
        "part": "DDR4RCD02 register",
        "file": None,
        "url": "https://www.renesas.com/en/products/memory-channel/ddr4/ddr4-rcd02",
        "access": "login / FAE",
        "note": "Register IBIS behind the Renesas portal or an FAE request.",
    },
]

def download_file(url, dst):
    req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0 DDR-Reference-Design/1.0"})
    with urllib.request.urlopen(req, timeout=30) as resp:
        data = resp.read()
    text = data.decode("latin1", errors="ignore")
    if "[IBIS Ver]" not in text:
        raise RuntimeError(f"Downloaded payload from {url} is not a valid IBIS file")
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    with open(dst, "wb") as f:
        f.write(data)
    return len(data), hashlib.sha256(data).hexdigest()


def main():
    force = "--force" in sys.argv
    os.makedirs(IBIS_DIR, exist_ok=True)
    for m in MODELS:
        if m["file"]:
            dst = os.path.join(IBIS_DIR, m["file"])
            if os.path.isfile(dst) and not force:
                raw = open(dst, "rb").read()
                sz, sha = len(raw), hashlib.sha256(raw).hexdigest()
                status = f"cached ({sz} B, sha256={sha[:12]}...)"
            else:
                sz, sha = download_file(m["url"], dst)
                status = f"downloaded ({sz} B, sha256={sha[:12]}...)"
            print(f"[OK]   {m['vendor']:18s} {m['part']:30s} -> {status}")
        else:
            print(f"[INFO] {m['vendor']:18s} {m['part']:30s} -> {m['access']} ({m['note']})")


if __name__ == "__main__":
    main()
