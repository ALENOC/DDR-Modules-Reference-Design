"""Crosstalk coefficients of parallel tracks from a 2D electrostatic field solution.

`coefficients` solves the cross-section of two tracks between their reference planes
twice, with and without the dielectrics, and returns the backward (saturated NEXT)
and forward coupling. Tracks may lie on the same layer or on two adjacent signal
layers without a plane between them (broadside coupling).
"""
import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

E0 = 8.854e-12
C0 = 2.998e8


def _caps(stack, conductors, half=1.2, dx=0.01, dy=0.005):
    """2x2 Maxwell capacitance matrix, F/m. stack: [(thickness mm, er)] bottom to top;
    conductors: [(x centre, width, y bottom, thickness)]. Every border is ground."""
    H = sum(t for t, _e in stack)
    nx, ny = int(round(2 * half / dx)), int(round(H / dy))
    yc = (np.arange(ny) + 0.5) * dy
    edges = np.cumsum([t for t, _e in stack])
    er = np.array([e for _t, e in stack])[np.minimum(np.searchsorted(edges, yc), len(stack) - 1)]
    N = (nx + 1) * (ny + 1)
    idx = np.arange(N).reshape(ny + 1, nx + 1)
    # edge weights: a horizontal edge sees the cells above and below, a vertical edge its own row
    e_node = np.concatenate(([er[0]], (er[1:] + er[:-1]) / 2, [er[-1]]))
    r, c, w = [], [], []
    for a, b, g in ((idx[:, :-1], idx[:, 1:], np.repeat(e_node[:, None], nx, 1) * dy / dx),
                    (idx[:-1, :], idx[1:, :], np.repeat(er[:, None], nx + 1, 1) * dx / dy)):
        r.append(a.ravel())
        c.append(b.ravel())
        w.append(g.ravel())
    r, c, w = (np.concatenate(z) for z in (r, c, w))
    A = coo_matrix((np.concatenate((w, w, -w, -w)), (np.concatenate((r, c, r, c)), np.concatenate((r, c, c, r)))),
                   shape=(N, N)).tocsr()
    X = np.arange(nx + 1) * dx - half
    Y = np.arange(ny + 1) * dy
    kind = np.full((ny + 1, nx + 1), -1)
    kind[0, :] = kind[-1, :] = kind[:, 0] = kind[:, -1] = 9
    for i, (x, wd, y, t) in enumerate(conductors):
        kind[np.ix_((Y > y - 1e-6) & (Y < y + t + 1e-6), (X > x - wd / 2 - 1e-6) & (X < x + wd / 2 + 1e-6))] = i
    k = kind.ravel()
    free = np.where(k < 0)[0]
    lu = splu(A[free][:, free].tocsc())
    C = np.zeros((2, 2))
    for j in range(2):
        v = np.where(k == j, 1.0, 0.0)
        v[free] = lu.solve(-A[free] @ v)
        q = A @ v
        for i in range(2):
            C[i, j] = q[k == i].sum() * E0
    return (C + C.T) / 2


def coefficients(stack, a, b):
    """(kb, kf ps/mm, z0 a, z0 b): kb is the saturated backward crosstalk as a share of the
    aggressor swing, kf the forward crosstalk per mm divided by the rise time in ps."""
    C = _caps(stack, (a, b))
    L = np.linalg.inv(_caps([(t, 1.0) for t, _e in stack], (a, b))) / C0 ** 2
    kc = -C[0, 1] / math.sqrt(C[0, 0] * C[1, 1])
    kl = L[0, 1] / math.sqrt(L[0, 0] * L[1, 1])
    td = math.sqrt(math.sqrt(L[0, 0] * C[0, 0] * L[1, 1] * C[1, 1])) * 1e12 / 1e3      # ps/mm
    return (kc + kl) / 4, (kc - kl) / 2 * td, math.sqrt(L[0, 0] / C[0, 0]), math.sqrt(L[1, 1] / C[1, 1])
