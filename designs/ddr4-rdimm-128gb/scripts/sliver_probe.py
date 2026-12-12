"""Copper sliver probe for route.py (one KiCad DRC per call, own process).

usage: sliver_probe.py BOARD [LAYER NET]
Prints "SLIVERS <layer>,<layer>,..." with the layer of every copper_sliver
violation of BOARD; with LAYER and NET the tracks of NET on LAYER are removed
first, so the caller learns whether that net makes the sliver."""
import json
import os
import subprocess
import sys
import tempfile

import pcbnew as P


def main():
    src = sys.argv[1]
    if len(sys.argv) > 3:
        lay, net = sys.argv[2], sys.argv[3]
        b = P.LoadBoard(src)
        lid = b.GetLayerID(lay)
        for t in [t for t in b.GetTracks()
                  if t.GetClass() == "PCB_TRACK" and t.GetLayer() == lid and t.GetNetname() == net]:
            b.Delete(t)
        fd, path = tempfile.mkstemp(suffix=".kicad_pcb")
        os.close(fd)
        P.SaveBoard(path, b)
    else:
        path = src
    out = path + ".drc.json"
    subprocess.run(["kicad-cli", "pcb", "drc", "--severity-all", "--format", "json", "-o", out, path],
                   capture_output=True)
    d = json.load(open(out))
    lays = [v["description"].split("(")[-1].rstrip(")") for v in d["violations"]
            if v["type"] == "copper_sliver"]
    print("SLIVERS " + ",".join(lays))
    os.remove(out)
    if path != src:
        os.remove(path)


if __name__ == "__main__":
    main()
