"""Download and inventory IBIS models for supported DDR4-16Gb x8 DRAMs.

Downloads publicly redistributable IBIS files (Alliance Memory AS4C2G8D4A-62BCN,
which shares the Micron 16Gb Rev. F die) into models/ibis/ (gitignored) and
reports access requirements for vendor-gated parts (Micron, SK hynix,
Intelligent Memory).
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
        "vendor": "Alliance Memory",
        "part": "AS4C2G8D4A-62BCN",
        "file": "as4c1g16d4a-ibis.ibs",
        "url": "https://www.alliancememory.com/wp-content/uploads/as4c1g16d4a-ibis.ibs",
        "access": "public",
        "note": "Official IBIS 5.0 (Rev 1.0, Aug/2024). Die Rev. F silicon equivalent to MT40A2G8SA-062E:F.",
    },
    {
        "vendor": "Micron",
        "part": "MT40A2G8SA-062E:F / IT:F",
        "file": None,
        "url": "https://www.micron.com/products/memory/dram-components/ddr4-sdram/part-catalog/part-detail/mt40a2g8sa-062e-f",
        "access": "login (My Micron)",
        "note": "Requires free My Micron portal login (Z42B / Rev. F IBIS); electrical die matches Alliance AS4C2G8D4A-62BCN.",
    },
    {
        "vendor": "SK hynix",
        "part": "H5ANAG8NCJR-XNC",
        "file": None,
        "url": "https://www.skhynix.com",
        "access": "portal / FAE",
        "note": "Requires SK hynix Designer Portal or FAE request; covered by datasheet Rev 1.5 capacitance/ODT corners.",
    },
    {
        "vendor": "Intelligent Memory",
        "part": "IMAG08D4GBBG-062 / -062I / -075",
        "file": None,
        "url": "https://www.intelligentmemory.com/products/components/IMAG08D4GBBG-062",
        "access": "portal / FAE",
        "note": "Requires manufacturer or distributor FAE request; covered by datasheet Rev 1.0 capacitance/ODT corners.",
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
