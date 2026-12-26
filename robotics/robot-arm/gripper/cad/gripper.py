"""Two-finger parallel gripper: parallelogram linkages, geared together, one MG996R servo. Printed in PETG."""
import math, os, sys
import cadquery as cq
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE + "/../../../shared/tools")
from cadlib import gear_wire, export, render, fea, plot_fea
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

L = 50.0                          # link length [mm]
AX = 12.0                         # half distance between driven pivots = gear pitch radius
OFF = (16.0, 8.0)                 # follower pivot relative to the driven pivot
TH_MAX = math.radians(35)
M, Z = 1.5, 16
TK = 6.0                          # link thickness
T_SERVO = 0.92 * 0.5              # N m: MG996R stall at 4.8 V, 50 % derating for holding
MU, SF = 0.5, 2.0                 # rubber pads, safety factor against slip
E_PETG, NU, YIELD = 2000.0, 0.38, 45.0
OUT = HERE + "/../results"
RED, BLUE, GREY, GREEN = (.82, .33, .25), (.20, .52, .78), (.55, .60, .66), (.30, .66, .45)


def bar(w):
    """Link along +Y with rounded ends and 3.2 mm holes"""
    b = cq.Workplane("XY").center(0, L / 2).slot2D(L + w, w, 90).extrude(TK)
    return b.cut(cq.Workplane("XY").pushPoints([(0, 0), (0, L)]).circle(1.6).extrude(TK))


def build():
    g = gear_wire(M, Z, thin=0.1).extrude(TK).rotate((0, 0, 0), (0, 0, 1), 0)
    keep = cq.Workplane("XY").circle(9.5).extrude(TK).union(cq.Workplane("XY").center(-10, 0).rect(20, 40).extrude(TK))
    seg = g.intersect(keep)       # teeth only on the side that meshes
    drive = seg.union(bar(9)).cut(cq.Workplane("XY").circle(1.6).extrude(TK))
    drive_servo = drive.cut(cq.Workplane("XY").circle(3.0).extrude(TK)).cut(   # M3 screws into the round servo horn
        cq.Workplane("XY").polarArray(6.5, 90, 360, 4).circle(0.8).extrude(TK))
    follower = bar(8)
    # finger: origin at the driven joint; the pad face is at x = -AX, so the jaws close at theta = 0
    pts = [(-5, -5), (5, -5), (OFF[0] + 5, OFF[1] - 5), (OFF[0] + 5, OFF[1] + 6), (6, 24), (-4, 62), (-AX + 2, 62), (-AX + 2, 24), (-5, 14)]
    finger = cq.Workplane("XY").polyline(pts).close().extrude(TK).edges("|Z").fillet(1.0)
    finger = finger.union(cq.Workplane("XY").center(-AX + 2, 45).rect(4, 34).extrude(16).translate((1, 0, -5)))
    finger = finger.cut(cq.Workplane("XY").pushPoints([(0, 0), OFF]).circle(1.6).extrude(TK))
    pad = cq.Workplane("XY").center(-AX + 0.5, 45).rect(1, 34).extrude(16).translate((0, 0, -5))
    base = cq.Workplane("XY").center(0, -4).rect(76, 40).extrude(5).edges("|Z").fillet(6)
    base = base.cut(cq.Workplane("XY").pushPoints([(AX, 0), (AX + OFF[0], OFF[1]), (-AX - OFF[0], OFF[1])]).circle(1.6).extrude(5))
    base = base.cut(cq.Workplane("XY").center(-AX, 0).circle(5).extrude(5))    # servo spline passes through
    base = base.cut(cq.Workplane("XY").pushPoints([(-30, -18), (30, -18), (0, -18)]).circle(2.2).extrude(5))
    return dict(drive_link=drive, drive_link_servo=drive_servo, follower_link=follower, finger=finger, pad=pad, base=base)


def place(P, th, e=0.0):
    """Right side as modelled, left side mirrored. Layers: base, links, fingers."""
    z1, z2 = 5.5 + e, 12.0 + 2 * e
    ux, uy = L * math.sin(th), L * math.cos(th)
    half_tooth = 180 / Z
    out = [("base", P["base"], GREY)]
    for side in (1, -1):
        rot = lambda p: p.rotate((0, 0, 0), (0, 0, 1), -math.degrees(th))
        drive = P["drive_link"] if side == 1 else P["drive_link_servo"]
        drive = rot(drive)
        parts = [("drive", drive.translate((AX, 0, z1)), RED), ("follower", rot(P["follower_link"]).translate((AX + OFF[0], OFF[1], z1)), GREEN),
                 ("finger", P["finger"].translate((AX + ux, uy, z2)), BLUE), ("pad", P["pad"].translate((AX + ux, uy, z2)), (.15, .15, .15))]
        for n, p, c in parts:
            out.append((f"{n}_{'R' if side == 1 else 'L'}", p if side == 1 else p.mirror("YZ"), c))
    return out


if __name__ == "__main__":
    P = build(); os.makedirs(OUT, exist_ok=True)
    # The two gears are mirror images, so one needs its teeth shifted by half a pitch to mesh
    half = 180 / Z
    seg_r = (gear_wire(M, Z, thin=0.1).extrude(TK).rotate((0, 0, 0), (0, 0, 1), half)
             .intersect(cq.Workplane("XY").circle(9.5).extrude(TK).union(cq.Workplane("XY").center(-10, 0).rect(20, 40).extrude(TK))))
    P["drive_link"] = seg_r.union(bar(9)).cut(cq.Workplane("XY").pushPoints([(0, 0), (0, L)]).circle(1.6).extrude(TK))
    for n, p in P.items():
        assert p.val().isValid() and p.solids().size() == 1, (n, p.solids().size())
    export(P, OUT + "/parts")
    asm = cq.Assembly(name="gripper")
    for n, s, c in place(P, math.radians(15)):
        asm.add(s, name=n, color=cq.Color(*c))
    asm.export(OUT + "/gripper_assembly.step")

    worst = (0, "")
    for th in np.radians([0, 5, 12, 20, 28, 35]):
        it = [(n, s) for n, s, _ in place(P, th)]
        for i in range(len(it)):
            for j in range(i + 1, len(it)):
                a, b = it[i][1].val().BoundingBox(), it[j][1].val().BoundingBox()
                if a.zmax <= b.zmin or b.zmax <= a.zmin or a.xmax <= b.xmin or b.xmax <= a.xmin: continue
                if "pad" in it[i][0] + it[j][0] and it[i][0][-1] == it[j][0][-1]: continue
                v = sum(x.Volume() for x in it[i][1].intersect(it[j][1]).solids().vals())
                if v > worst[0]: worst = (v, f"{it[i][0]}/{it[j][0]} at {math.degrees(th):.0f} deg")
    print(f"largest overlap between moving parts: {worst[0]:.3f} mm3 {worst[1]}")

    th = np.linspace(0, TH_MAX, 60)
    opening = 2 * L * np.sin(th)
    force = T_SERVO * 1e3 / (2 * L * np.cos(th))          # virtual work: T dth = 2 F dx, dx = L cos(th) dth
    m_max = 2 * MU * force / 9.81 / SF
    print(f"opening 0 to {opening[-1]:.0f} mm, grip force per finger {force[0]:.1f} to {force[-1]:.1f} N, "
          f"payload {1e3*m_max[0]:.0f} g (mu {MU}, safety {SF:.0f})")
    fig, ax = plt.subplots(figsize=(7, 4)); ax.plot(opening, force, lw=2); ax.set_xlabel("opening [mm]")
    ax.set_ylabel("grip force per finger [N]"); ax.set_ylim(0, 7); ax.grid(alpha=.3); ax.set_title("Grip force at 50 % of servo stall torque")
    fig.savefig(OUT + "/grip_force.png", dpi=130, bbox_inches="tight")

    F = 2 * T_SERVO * 1e3 / 2 / L                         # full stall torque shared by two links, normal to the link
    link = bar(9).cut(cq.Workplane("XY").circle(1.6).extrude(TK))
    r = fea(link, lambda x, y, z: abs(y) < 1.7 and abs(x) < 2.0 and 0.01 < z < TK - .01,
            [(lambda x, y, z: abs(y - L) < 1.0 and abs(x) < 2.0 and 0.01 < z < TK - .01, (F, 0, 0))], E_PETG, NU, 2.0)
    Y = r["xyz"][:, 1]
    mid = abs(Y - 25) < 1
    th_mid = F * 25 * 4.5 / (TK * 9**3 / 12)
    print(f"drive link at servo stall ({F:.1f} N): max {np.percentile(r['vm'],99.9):.1f} MPa at the pivot hole, "
          f"mid-span {r['vm'][mid].max():.2f} MPa (beam theory {th_mid:.2f}), tip deflection {r['u'][:,0].max():.2f} mm, "
          f"safety factor {YIELD/np.percentile(r['vm'],99.9):.1f}")
    plot_fea(r, OUT + "/drive_link_fea.png", f"Drive link at servo stall, {F:.1f} N", (70, -60))
    render([(s, c) for _, s, c in place(P, math.radians(22))], OUT + "/gripper_open.png", (.5, -.9, 1.3), zoom=1.0)
    render([(s, c) for _, s, c in place(P, math.radians(22), 18)], OUT + "/exploded.png", (1, -1.3, .8), zoom=1.0)
