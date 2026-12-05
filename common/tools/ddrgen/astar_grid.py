"""ctypes wrapper of astar_grid.c, compiled on first use next to this file."""

import ctypes
import os
import subprocess

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, "astar_grid.c")
_LIB = os.path.join(_HERE, "__pycache__", "astar_grid.so")
_lib = None


def _load():
    global _lib
    if _lib is not None:
        return _lib
    if not os.path.exists(_LIB) or os.path.getmtime(_LIB) < os.path.getmtime(_SRC):
        os.makedirs(os.path.dirname(_LIB), exist_ok=True)
        subprocess.run(["gcc", "-O2", "-shared", "-fPIC", "-o", _LIB, _SRC], check=True)
    lib = ctypes.CDLL(_LIB)
    P = ctypes.c_void_p
    lib.astar.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, P, P, P, P, P,
                          P, ctypes.c_int, P, ctypes.c_int, P, ctypes.c_int, ctypes.c_long]
    lib.astar.restype = ctypes.c_int
    _lib = lib
    return lib


def astar(hard, cost, via_ok, vcost, dircost, starts, targets, i0, j0, max_expand=20_000_000):
    """hard/cost: lists of per-layer (wy, wx) arrays; starts/targets: (layer, i, j)
    in board cells. Returns the path as a list of (layer, i, j) or None."""
    lib = _load()
    nl = len(hard)
    wy, wx = hard[0].shape
    N = wx * wy
    H = np.ascontiguousarray(np.stack(hard).astype(np.uint8))
    C = np.ascontiguousarray(np.stack(cost).astype(np.float32))
    V = np.ascontiguousarray(via_ok.astype(np.uint8))
    VC = np.ascontiguousarray(vcost.astype(np.float32))
    DC = np.ascontiguousarray(np.array(dircost, np.float32).reshape(-1))
    src = np.array([li * N + (j - j0) * wx + (i - i0) for (li, i, j) in starts], np.int32)
    tgt = np.array([li * N + (j - j0) * wx + (i - i0) for (li, i, j) in targets], np.int32)
    out = np.zeros(200_000, np.int32)
    n = lib.astar(nl, wx, wy, H.ctypes.data, C.ctypes.data, V.ctypes.data, VC.ctypes.data,
                  DC.ctypes.data, src.ctypes.data, len(src), tgt.ctypes.data, len(tgt),
                  out.ctypes.data, len(out), max_expand)
    if n <= 0:
        return None
    path = []
    for node in out[:n][::-1]:
        li, r = divmod(int(node), N)
        y, x = divmod(r, wx)
        path.append((li, x + i0, y + j0))
    return path
