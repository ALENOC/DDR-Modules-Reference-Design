"""ctypes wrapper of astar_oct.c (octilinear A*, 45 degree turns only),
compiled on first use next to this file."""

import ctypes
import os
import subprocess

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, "astar_oct.c")
_LIB = os.path.join(_HERE, "__pycache__", "astar_oct.so")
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
    lib.astar_oct.argtypes = [ctypes.c_int, ctypes.c_int, P, P, ctypes.c_float,
                              ctypes.c_int, ctypes.c_int, ctypes.c_int, P, ctypes.c_int, P, ctypes.c_int,
                              P, ctypes.c_int, ctypes.c_long]
    lib.astar_oct.restype = ctypes.c_int
    lib.astar_oct_ml.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, P, P, P, ctypes.c_float,
                                 ctypes.c_float, ctypes.c_int, P, P, ctypes.c_int, P, ctypes.c_int,
                                 P, ctypes.c_int, ctypes.c_long]
    lib.astar_oct_ml.restype = ctypes.c_int
    _lib = lib
    return lib


def astar(ok, cost, starts, targets, turn=0.6, seam=None, min_run=1, max_expand=30_000_000):
    """ok: (wy, wx) bool array of cells that may hold the track centre; cost:
    (wy, wx) float extra entry cost; starts/targets: lists of (x, y) cells.
    seam: (x0, x1) column range that may only be crossed horizontally.
    min_run: straight steps required between two bends (1: no limit).
    Returns the path as a list of (x, y) from a start to a target, or None."""
    lib = _load()
    wy, wx = ok.shape
    OK = np.ascontiguousarray(ok.astype(np.uint8))
    C = np.ascontiguousarray(cost.astype(np.float32))
    src = np.array([y * wx + x for x, y in starts], np.int32)
    tgt = np.array([y * wx + x for x, y in targets], np.int32)
    out = np.zeros(400_000, np.int32)
    x0, x1 = seam if seam else (0, 0)
    n = lib.astar_oct(wx, wy, OK.ctypes.data, C.ctypes.data, float(turn), int(x0), int(x1), int(min_run),
                      src.ctypes.data, len(src), tgt.ctypes.data, len(tgt),
                      out.ctypes.data, len(out), int(max_expand))
    if n <= 0:
        return None
    cells = [(int(c % wx), int(c // wx)) for c in out[:n][::-1]]
    return cells


DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]


def astar_ml(ok, cost, via_ok, starts, targets, via_cost=15.0, turn=0.6, min_run=3,
             dir_cost=None, max_expand=60_000_000):
    """Multi-layer octilinear A*. ok, cost: (nl, wy, wx); via_ok: (wy, wx).
    starts: [(layer, x, y, dir, run)] with dir 0..7 (index in DIRS, continuing
    a track) or 8 (fresh: a pad or via); targets: [(layer, x, y, dir)] with dir
    -1 for any arrival direction. Returns [(layer, x, y)] from start to
    target, or None."""
    lib = _load()
    nl, wy, wx = ok.shape
    OK = np.ascontiguousarray(ok.astype(np.uint8))
    C = np.ascontiguousarray(cost.astype(np.float32))
    V = np.ascontiguousarray(via_ok.astype(np.uint8))
    src = np.array([v for (l, x, y, d, r) in starts for v in (l, y * wx + x, d, r)], np.int32)
    tgt = np.array([v for (l, x, y, d) in targets for v in (l, y * wx + x, d)], np.int32)
    out = np.zeros(400_000, np.int32)
    DC = np.ascontiguousarray(np.array(dir_cost if dir_cost is not None else [0.0] * 8, np.float32))
    n = lib.astar_oct_ml(nl, wx, wy, OK.ctypes.data, C.ctypes.data, V.ctypes.data, float(via_cost),
                         float(turn), int(min_run), DC.ctypes.data, src.ctypes.data, len(starts), tgt.ctypes.data,
                         len(targets), out.ctypes.data, len(out), int(max_expand))
    if n <= 0:
        return None
    pairs = out[:2 * n].reshape(-1, 2)[::-1]
    return [(int(l), int(c % wx), int(c // wx)) for l, c in pairs]
