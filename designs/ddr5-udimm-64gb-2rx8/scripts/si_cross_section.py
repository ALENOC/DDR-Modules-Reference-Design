"""Independent scikit-fem cross-section estimates for the nominal DDR5 stackup."""

import argparse
import re
from math import sqrt
from pathlib import Path

import numpy as np
from skfem import Basis, BilinearForm, ElementTriP1, MeshTri, asm, condense, solve
from skfem.helpers import dot, grad

EPS0 = 8.8541878128e-12
C0 = 299792458.0
FR4 = 4.1
SOLDER_MASK = 3.8


def axis(edges, mesh_step):
    return np.unique(np.concatenate([
        np.linspace(a, b, max(2, int(np.ceil((b - a) / mesh_step)) + 1))
        for a, b in zip(edges, edges[1:])
    ]))


def impedance(width, thickness, below, above, step=0.0125, gap=None):
    """Solve a single trace or odd-mode pair, dimensions in mm."""
    half = width / 2
    right = (gap / 2, gap / 2 + width) if gap is not None else (-half, half)
    left = (-right[1], -right[0]) if gap is not None else None
    extent = (below + (above or below) + thickness) * 6 + right[1]
    top = thickness + (above if above is not None else below * 6)
    edges = [*left, *right] if left else list(right)
    x = axis([-extent, *edges, extent], step)
    y_edges = [-below, 0, thickness]
    if above is None:
        y_edges.append(thickness + 0.01)
    y = axis([*y_edges, top], step)
    mesh = MeshTri.init_tensor(x, y)
    basis = Basis(mesh, ElementTriP1())
    nx, ny = mesh.p
    in_metal_y = (ny >= -1e-10) & (ny <= thickness + 1e-10)
    pos = (nx >= right[0] - 1e-10) & (nx <= right[1] + 1e-10) & in_metal_y
    neg = ((nx >= left[0] - 1e-10) & (nx <= left[1] + 1e-10) & in_metal_y
           if left else np.zeros(nx.size, bool))
    fixed = np.flatnonzero(pos | neg | np.isclose(abs(nx), extent)
                           | np.isclose(ny, -below) | np.isclose(ny, top))
    values = pos.astype(float) - neg.astype(float)
    voltage = 2 if gap is not None else 1

    def capacitance(real_dielectric):
        @BilinearForm
        def energy(u, v, w):
            if not real_dielectric:
                return dot(grad(u), grad(v))
            if above is not None:
                relative = FR4
            else:
                relative = np.where(w.x[1] < 0, FR4,
                                    np.where(w.x[1] < thickness + 0.01, SOLDER_MASK, 1.0))
            return relative * dot(grad(u), grad(v))

        matrix = asm(energy, basis)
        potential = solve(*condense(matrix, np.zeros(basis.N), x=values.copy(), D=fixed))
        return EPS0 * (potential @ (matrix @ potential)) / voltage**2

    cap = capacitance(True)
    air = capacitance(False)
    return 1 / (C0 * sqrt(cap * air))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--width", type=float, default=0.10)
    parser.add_argument("--step", type=float, default=0.010)
    parser.add_argument("--gap", type=float, help="edge gap in mm for a differential pair")
    parser.add_argument("--baseline", action="store_true", help="use the original dielectric spacing")
    args = parser.parse_args()
    if args.baseline:
        outer, near, far = 0.066, 0.105, 0.170
    else:
        board_path = next((Path(__file__).resolve().parents[1] / "hardware").glob("*.kicad_pcb"))
        match = re.findall(r'\(layer "dielectric [123]"\s+\(type "[^"]+"\)\s+\(thickness ([\d.]+)\)',
                           board_path.read_text())
        outer, near, far = map(float, match)
    for name, thickness, below, above in (
        ("F.Cu / B.Cu", 0.035, outer, None),
        ("In2.Cu / In7.Cu", 0.017, near, far),
    ):
        result = impedance(args.width, thickness, below, above, args.step, args.gap)
        print(f"{name}: {result:.2f} ohm (trace width {args.width:.3f} mm)")


if __name__ == "__main__":
    main()
