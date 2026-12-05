"""Remove front and back silkscreen artwork from a DDR4 UDIMM board."""

import argparse

import pcbnew as P


FAB_LAYER = {P.F_SilkS: P.F_Fab, P.B_SilkS: P.B_Fab}


def remove_silkscreen(board):
    """Clear the board artwork and retain footprint field metadata on Fab."""
    for item in list(board.GetDrawings()):
        if item.GetLayer() in FAB_LAYER:
            board.Delete(item)
    for footprint in board.GetFootprints():
        for item in list(footprint.GraphicalItems()):
            if item.GetLayer() in FAB_LAYER:
                footprint.Delete(item)
        for field in footprint.GetFields():
            fab_layer = FAB_LAYER.get(field.GetLayer())
            if fab_layer is not None:
                field.SetLayer(fab_layer)
                field.SetVisible(False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", help="source KiCad PCB")
    parser.add_argument("output", help="KiCad PCB to write")
    args = parser.parse_args()
    board = P.LoadBoard(args.board)
    if board is None:
        parser.exit(1, f"Could not load {args.board}\n")
    remove_silkscreen(board)
    if not P.SaveBoard(args.output, board):
        parser.exit(1, f"Could not save {args.output}\n")


if __name__ == "__main__":
    main()
