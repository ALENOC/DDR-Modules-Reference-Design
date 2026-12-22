"""Module name on the silkscreen: lines of text centred on a point of the front face."""
import pcbnew as P


def put(board, lines, layer=P.F_SilkS):
    """lines: [(text, height mm, stroke mm, x, y)]. A line that is on the board already is replaced."""
    words = {x[0] for x in lines}
    for d in list(board.GetDrawings()):
        if d.GetClass() == "PCB_TEXT" and d.GetLayer() == layer and d.GetText() in words:
            board.Delete(d)
    for text, h, w, x, y in lines:
        t = P.PCB_TEXT(board)
        t.SetText(text)
        t.SetLayer(layer)
        t.SetTextSize(P.VECTOR2I(P.FromMM(h), P.FromMM(h)))
        t.SetTextThickness(P.FromMM(w))
        t.SetHorizJustify(P.GR_TEXT_H_ALIGN_CENTER)
        t.SetVertJustify(P.GR_TEXT_V_ALIGN_CENTER)
        t.SetPosition(P.VECTOR2I(P.FromMM(x), P.FromMM(y)))
        board.Add(t)
