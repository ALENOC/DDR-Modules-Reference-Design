"""Fill the copper zones of a board with its custom rules and store the result.

`kicad-cli pcb drc --refill-zones --save-board` checks the new fills but may leave the
old ones in the file. The Gerbers and a check without refill then use copper that
ignores the rules in the .kicad_dru file next to the board.
usage: fill_zones.py <board.kicad_pcb>"""
import os
import sys

import pcbnew


def fill(path):
    pro = os.path.splitext(path)[0] + ".kicad_pro"
    keep = open(pro, "rb").read() if os.path.exists(pro) else None
    board = pcbnew.LoadBoard(path)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(path, board)
    if keep is not None:                # SaveBoard rewrites the project settings
        with open(pro, "wb") as f:
            f.write(keep)


if __name__ == "__main__":
    fill(sys.argv[1])
