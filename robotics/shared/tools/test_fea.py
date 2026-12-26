"""Checks the FEA helper on a cantilever beam with a known solution."""
import cadquery as cq
from cadlib import fea
L, b, h, F, E = 100, 10, 10, 50, 2000
r = fea(cq.Workplane("XY").box(L, b, h, centered=(False, True, True)), lambda x, y, z: x < 1e-3,
        [(lambda x, y, z: x > L - 1e-3, (0, 0, -F))], E, 0.35, 4)
I = b * h**3 / 12
d_th = F * L**3 / (3 * E * I) * (1 + 0.6 * 1.35 * (h / L)**2 * 1.2)     # with shear correction
d = -r["u"][:, 2].min()
mid = abs(r["xyz"][:, 0] - 50) < 2
s_th, s = F * 50 * 5 / I, r["vm"][mid].max()
print(f"tip deflection {d:.3f} mm, theory {d_th:.3f} mm | mid-span stress {s:.2f} MPa, theory {s_th:.2f} MPa")
assert abs(d / d_th - 1) < 0.02 and abs(s / s_th - 1) < 0.06
print("FEA check passed")
