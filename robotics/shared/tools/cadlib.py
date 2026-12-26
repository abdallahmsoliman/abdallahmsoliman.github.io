"""Helpers shared by the CAD projects: involute gears, export, rendering and a small FEA wrapper.

FEA chain: STEP -> gmsh (10-node tetrahedra) -> CalculiX -> von Mises stress and displacement.
"""
import math, os, subprocess, tempfile
import cadquery as cq
import numpy as np


# ---------- involute gears ----------
def gear_wire(m, z, alpha=20.0, add=1.0, ded=1.25, thin=0.0):
    """Closed XY outline of an involute spur gear, one tooth centred on +X. thin = tooth thinning [mm]."""
    a = math.radians(alpha)
    rp, rb = m * z / 2, m * z / 2 * math.cos(a)
    ra, rf = rp + add * m, rp - ded * m
    inv = lambda x: math.tan(x) - x
    half = (math.pi * m / 2 - thin) / (2 * rp)                   # half tooth angle at the pitch circle
    ang = lambda r: half + inv(a) - inv(math.acos(min(1, rb / r)))
    r0 = max(rb, rf)
    rs = np.linspace(r0, ra, 7)
    pol = lambda r, t: (r * math.cos(t), r * math.sin(t))
    w, pitch = None, 2 * math.pi / z
    for k in range(z):
        c = k * pitch
        up = [pol(r, c - ang(r)) for r in rs]
        dn = [pol(r, c + ang(r)) for r in rs[::-1]]
        root0 = pol(rf, c - ang(r0))
        if w is None:
            w = cq.Workplane("XY").moveTo(*root0)
        if rf < rb - 1e-6:
            w = w.lineTo(*up[0])
        w = w.spline(up[1:], includeCurrent=True)
        w = w.threePointArc(pol(ra, c), dn[0]).spline(dn[1:], includeCurrent=True)
        root1 = pol(rf, c + ang(r0))
        if rf < rb - 1e-6:
            w = w.lineTo(*root1)
        nxt = pol(rf, c + pitch - ang(r0))
        mid = pol(rf, c + pitch / 2)
        w = w.threePointArc(mid, nxt) if k < z - 1 else w.threePointArc(mid, pol(rf, -ang(r0)))
    return w.close()


# ---------- export and rendering ----------
def export(parts, folder):
    os.makedirs(folder, exist_ok=True)
    for name, p in parts.items():
        cq.exporters.export(p, f"{folder}/{name}.step")
        cq.exporters.export(p, f"{folder}/{name}.stl", tolerance=0.05, angularTolerance=0.2)


def render(items, png, view=(1, -1.3, 0.8), size=(1400, 1000), zoom=1.25):
    """items: list of (shape, (r,g,b))"""
    import vtk
    ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1)
    for shp, col in items:
        s = shp.val() if isinstance(shp, cq.Workplane) else shp
        pd = s.toVtkPolyData(0.05, 0.15, True)
        n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(25)
        mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(n.GetOutputPort()); mp.ScalarVisibilityOff()
        ac = vtk.vtkActor(); ac.SetMapper(mp); pr = ac.GetProperty()
        pr.SetColor(*col); pr.SetSpecular(0.2); pr.SetAmbient(0.25); pr.SetDiffuse(0.8)
        ren.AddActor(ac)
        fe = vtk.vtkFeatureEdges(); fe.SetInputData(pd); fe.SetFeatureAngle(30)
        fe.ManifoldEdgesOff(); fe.NonManifoldEdgesOff(); fe.ColoringOff()
        em = vtk.vtkPolyDataMapper(); em.SetInputConnection(fe.GetOutputPort()); em.ScalarVisibilityOff()
        ea = vtk.vtkActor(); ea.SetMapper(em); ea.GetProperty().SetColor(.15, .15, .15); ren.AddActor(ea)
    cam = ren.GetActiveCamera(); cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*view)
    cam.SetViewUp(0, 0, 1) if abs(view[2]) < 5 * (abs(view[0]) + abs(view[1])) else cam.SetViewUp(0, 1, 0)
    ren.ResetCamera(); cam.Zoom(zoom)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.SetMultiSamples(8)
    win.SetSize(*size); win.AddRenderer(ren); win.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(win); g.ReadFrontBufferOff()
    wr = vtk.vtkPNGWriter(); wr.SetFileName(png); wr.SetInputConnection(g.GetOutputPort()); wr.Write()


# ---------- FEA ----------
def fea(shape, fixed, loads, E, nu, size, refine=None):
    """fixed: f(x,y,z)->bool on face centres. loads: list of (selector, (Fx,Fy,Fz)) spread evenly on faces.
    refine: optional (point, radius, local_size). Units N, mm, MPa.
    Returns dict: xyz, tri (surface corner nodes), vm, u, n_nodes, reaction check is left to CalculiX."""
    import gmsh
    with tempfile.TemporaryDirectory() as d:
        cq.exporters.export(cq.Workplane(obj=shape.val() if isinstance(shape, cq.Workplane) else shape), d + "/p.step")
        gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.occ.importShapes(d + "/p.step"); gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMax", size); gmsh.option.setNumber("Mesh.MeshSizeMin", size / 20)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 10)
        if refine:
            (px, py, pz), rad, ls = refine
            f = gmsh.model.mesh.field.add("Ball")
            for k, v in dict(XCenter=px, YCenter=py, ZCenter=pz, Radius=rad, VIn=ls, VOut=size, Thickness=rad).items():
                gmsh.model.mesh.field.setNumber(f, k, v)
            gmsh.model.mesh.field.setAsBackgroundMesh(f)
        gmsh.model.mesh.generate(3); gmsh.model.mesh.setOrder(2)
        tags, xyz, _ = gmsh.model.mesh.getNodes()
        idx = {int(t): i for i, t in enumerate(tags)}; X = xyz.reshape(-1, 3)
        _, tet = gmsh.model.mesh.getElementsByType(11)
        T = np.vectorize(idx.get)(tet.astype(np.int64)).reshape(-1, 10)
        faces = {}
        for _, s in gmsh.model.getEntities(2):
            _, tr = gmsh.model.mesh.getElementsByType(9, s)
            faces[s] = (gmsh.model.occ.getCenterOfMass(2, s), np.vectorize(idx.get)(tr.astype(np.int64)).reshape(-1, 6))
        gmsh.finalize()
        fix = {n for c, tr in faces.values() if fixed(*c) for n in tr.ravel()}
        assert fix, "no fixed face selected"
        F = np.zeros((len(X), 3))
        for sel, vec in loads:
            chosen = [tr for c, tr in faces.values() if sel(*c)]
            assert chosen, "no loaded face selected"
            tr = np.vstack(chosen)
            ar = np.linalg.norm(np.cross(X[tr[:, 1]] - X[tr[:, 0]], X[tr[:, 2]] - X[tr[:, 0]]), axis=1) / 2
            for j in (3, 4, 5):               # uniform pressure on tri6 acts on the mid-side nodes only
                np.add.at(F, tr[:, j], np.outer(ar / ar.sum() / 3, vec))
        with open(d + "/j.inp", "w") as f:
            f.write("*NODE,NSET=NALL\n"); f.writelines(f"{i+1},{a:.8g},{b:.8g},{c:.8g}\n" for i, (a, b, c) in enumerate(X))
            f.write("*ELEMENT,TYPE=C3D10,ELSET=EALL\n")
            for e, n in enumerate(T[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]] + 1):      # gmsh -> CalculiX order
                f.write(f"{e+1}," + ",".join(map(str, n)) + "\n")
            f.write("*NSET,NSET=FIX\n"); f.writelines(f"{n+1}\n" for n in sorted(fix))
            f.write(f"*MATERIAL,NAME=M\n*ELASTIC\n{E},{nu}\n*SOLID SECTION,ELSET=EALL,MATERIAL=M\n*STEP\n*STATIC\n*BOUNDARY\nFIX,1,3\n*CLOAD\n")
            for i, k in zip(*np.nonzero(F)):
                f.write(f"{i+1},{k+1},{F[i,k]:.8g}\n")
            f.write("*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n")
        out = subprocess.run(["ccx", "j"], cwd=d, capture_output=True, text=True, env={**os.environ, "OMP_NUM_THREADS": "2"})
        assert os.path.exists(d + "/j.frd") and "ERROR" not in out.stdout, out.stdout[-800:]
        U, Sg, cur = np.zeros((len(X), 3)), np.zeros((len(X), 6)), None
        for ln in open(d + "/j.frd"):
            if ln.startswith(" -4"): cur = {"DISP": (U, 3), "STRESS": (Sg, 6)}.get(ln.split()[1])
            elif ln.startswith(" -3"): cur = None
            elif ln.startswith(" -1") and cur:
                cur[0][int(ln[3:13]) - 1] = [float(ln[13 + 12*k:25 + 12*k]) for k in range(cur[1])]
    sx, sy, sz, xy, yz, zx = Sg.T
    vm = np.sqrt(.5 * ((sx-sy)**2 + (sy-sz)**2 + (sz-sx)**2) + 3 * (xy**2 + yz**2 + zx**2))
    return dict(xyz=X, tri=np.vstack([t for _, t in faces.values()])[:, :3], vm=vm, u=U, n_nodes=len(X))


def plot_fea(r, png, title, view=(25, -60), vmax=None, scale=0):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    P = r["xyz"] + scale * r["u"]; tri = r["tri"]; val = r["vm"][tri].mean(1); vmax = vmax or np.percentile(val, 99.8)
    fig = plt.figure(figsize=(9, 6)); ax = fig.add_subplot(projection="3d")
    col = Poly3DCollection(P[tri], facecolors=plt.cm.turbo(np.clip(val / vmax, 0, 1)), linewidth=0)
    ax.add_collection3d(col); lo, hi = P.min(0), P.max(0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(np.maximum(hi - lo, 1e-3)); ax.view_init(*view); ax.set_axis_off(); ax.set_title(title)
    fig.colorbar(plt.cm.ScalarMappable(plt.Normalize(0, vmax), "turbo"), ax=ax, shrink=.6, label="von Mises [MPa]")
    fig.savefig(png, dpi=130, bbox_inches="tight"); plt.close(fig)
