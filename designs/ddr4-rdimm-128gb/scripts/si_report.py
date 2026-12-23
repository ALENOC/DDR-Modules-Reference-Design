"""Signal integrity report with KiSI (the same tool flow as the RadioDesk review).

Runs `kisi overview`, `kisi check --all` and `kisi crosstalk` on a copy of the
routed board with hardware/<project>.kisi.json, keeps the raw JSON in
docs/si/, and writes docs/si-report.md. The first routing pass is kept in
docs/si/baseline-*.json for the before/after table.

Usage: python3 si_report.py [--baseline] [--board PCB] [--kisi-config JSON] [--out DIR]
(--baseline stores this run as the baseline). The .kicad_pro and .kicad_dru that sit
next to the board are copied with it. With --out the JSON goes to DIR/si and the
report to DIR/si-report.md, otherwise docs/ of the design.
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import design as D  # noqa: E402

KISI = os.environ.get("KISI", os.path.expanduser("~/.local/opt/kisi-release/kisi.mjs"))
HW = os.path.join(os.path.dirname(D.HERE), "hardware")
DOCS = os.path.join(os.path.dirname(D.HERE), "docs")
OUT = os.path.join(DOCS, "si")
BOARD = os.path.join(HW, f"{D.PROJECT}.kicad_pcb")
KISI_CFG = os.path.join(HW, f"{D.PROJECT}.kisi.json")


def plain(v):
    """KiSI writes en dashes in its notes; the repository keeps plain hyphens."""
    if isinstance(v, str):
        return v.replace("\u2013", "-").replace("\u2014", "-")
    if isinstance(v, list):
        return [plain(x) for x in v]
    if isinstance(v, dict):
        return {k: plain(x) for k, x in v.items()}
    return v


def run_kisi(board=BOARD, kisi_cfg=KISI_CFG):
    tmp = tempfile.mkdtemp(prefix="kisi-")
    stem = os.path.splitext(board)[0]
    for ext in ("kicad_pcb", "kicad_pro", "kicad_dru"):
        if os.path.exists(f"{stem}.{ext}"):
            shutil.copy(f"{stem}.{ext}", os.path.join(tmp, f"board.{ext}"))
    cfg = json.load(open(kisi_cfg))
    cfg["board"] = "board.kicad_pcb"
    json.dump(cfg, open(os.path.join(tmp, "board.kisi.json"), "w"))
    res = {}
    for name, args in (("overview", ["overview"]), ("check", ["check", "--all", "--max", "400"]),
                       ("crosstalk", ["crosstalk", "--max", "80", "--rise-ps", "150"])):
        p = subprocess.run(["node", KISI] + args + [os.path.join(tmp, "board.kicad_pcb")],
                           capture_output=True, text=True, timeout=3600)
        res[name] = plain(json.loads(p.stdout))
    shutil.rmtree(tmp)
    return res


def summarize(res):
    s = {"classes": {}, "lanes": {}, "xtalk": []}
    for c in res["overview"].get("classes", []):
        s["classes"][c["class"]] = {"target": c["target_ohm"], "diff": c["diff"], "nets": c["nets"]}
    per = defaultdict(list)
    for r in res["check"]["rows"]:
        crit = {c["key"]: c["value"] for c in r["criteria"]}
        # bus rows carry "lane"; single-ended rows with no devices found carry
        # "net" instead (e.g. an SPD strap line KiSI cannot map to a bus).
        lane = r.get("lane") or r.get("net") or r.get("bus")
        per[r["class"]].append({"lane": lane, "status": r["status"], "z": crit.get("z"),
                                "eye_h": crit.get("eye_h"), "rl": crit.get("rl"), "skew": crit.get("skew"),
                                "il": crit.get("il"), "kind": r["kind"]})
    s["lanes"] = per
    s["summary"] = res["check"]["summary"]
    for v in res["crosstalk"].get("rows", [])[:12]:
        s["xtalk"].append({"net": v["net"], "aggressor": v.get("worst_aggressor") or v.get("worst_aggressor_pair"),
                           "next": v.get("next"), "fext": v.get("fext")})
    return s


def rng(vals, fmt="{:.0f}"):
    vals = [v for v in vals if isinstance(v, (int, float))]
    if not vals:
        return "-"
    return (fmt + " to " + fmt).format(min(vals), max(vals))


def table(s):
    out = ["| Class | lanes | green / yellow / red | Z mean (ohm) | eye height (UI share) | RL (dB) | skew (ps) |",
           "|---|---|---|---|---|---|---|"]
    for cls in ("DDR_DATA", "DDR_STROBE", "DDR_CMD", "DDR_CLK"):
        ls = s["lanes"].get(cls, [])
        if not ls:
            out.append(f"| {cls} | 0 | not checked | | | | |")
            continue
        cnt = defaultdict(int)
        for x in ls:
            cnt[x["status"]] += 1
        out.append(f"| {cls} | {len(ls)} | {cnt['green']} / {cnt['yellow']} / {cnt['red']} | "
                   f"{rng([x['z'] for x in ls])} | {rng([x['eye_h'] for x in ls], '{:.2f}')} | "
                   f"{rng([x['rl'] for x in ls], '{:.1f}')} | {rng([x['skew'] for x in ls], '{:.1f}')} |")
    return out


def main():
    global DOCS, OUT
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--baseline", action="store_true")
    ap.add_argument("--board", default=BOARD)
    ap.add_argument("--kisi-config", default=KISI_CFG)
    ap.add_argument("--out", default=None, help="directory for si/ and si-report.md (default: docs/)")
    args = ap.parse_args()
    if args.out:
        DOCS = args.out
        OUT = os.path.join(DOCS, "si")
    os.makedirs(OUT, exist_ok=True)
    res = run_kisi(args.board, args.kisi_config)
    tag = "baseline" if args.baseline else "current"
    for k, v in res.items():
        json.dump(v, open(os.path.join(OUT, f"{tag}-{k}.json"), "w"))
    cur = summarize(res)
    out = ["# Signal integrity report", "",
           "Generated by `scripts/si_report.py` with KiSI (2D field solver impedance, lane channel",
           "check with the DDR4 interface profiles, crosstalk scan), plus the fly-by eye model in",
           "[si-flyby.md](si-flyby.md). Targets and connector model: `hardware/" + D.PROJECT + ".kisi.json`.",
           "Raw KiSI output: [si/](si/).", "",
           "Pre-production simulation only: no measured stackup, no IBIS models, no jitter or",
           "crosstalk in the eyes. It does not replace measurements on a built module.", ""]
    out += ["## Current routing", ""] + table(cur) + [""]
    if tag == "current":
        out += ["## DQS intra-pair skew", "",
                "![Absolute skew between the legs of each DQS pair](images/si-dqs-skew.svg)", ""]
    out += ["## How to read the command/address and clock rows", "",
            "The generic KiSI CA profile applies 39 ohm plus 1.2 pF at every DRAM.",
            "The board uses high-impedance CA inputs and one far-end 28.7 ohm termination",
            "to VTT per signal. Use the [fly-by eyes](si-flyby.md) and the [speed study](overclocking.md)",
            "for the command/address chains and the clocks.",
            "The generic CA and CK eye verdicts are excluded from board sign-off.", "",
            "## Worst crosstalk (KiSI scan)", "",
            "At the 150 ps edge of the register, all aggressors of a victim summed. Tracks on adjacent layers are",
            "not part of this scan, see [si-crosstalk.md](si-crosstalk.md).", "",
            "| Victim | worst aggressor | NEXT % | FEXT % |", "|---|---|---|---|"]
    for x in cur["xtalk"]:
        out.append(f"| {x['net']} | {x['aggressor']} | {100 * x['next']:.1f} | {100 * x['fext']:.1f} |")
    with open(os.path.join(DOCS, "si-report.md"), "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(out))


if __name__ == "__main__":
    main()
