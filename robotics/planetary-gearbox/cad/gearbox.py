"""5:1 planetary gearbox for a NEMA17 motor (0.4 N m), printed in PETG.

Fixed ring, sun input, carrier output. Change the parameters and run again: python gearbox.py
"""
import math, os, sys
import cadquery as cq
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE + "/../../shared/tools")
from cadlib import gear_wire, export, render, fea, plot_fea

M, ZS, ZP, ZR, NP = 1.0, 18, 27, 72, 3       # module [mm], teeth, number of planets
FACE, BACKLASH = 10.0, 0.16                  # face width, circumferential backlash per mesh [mm]
T_IN = 0.4                                   # motor holding torque [N m]
E_PETG, NU, YIELD = 2000.0, 0.38, 45.0       # MPa
RATIO = 1 + ZR / ZS
A = M * (ZS + ZP) / 2                        # centre distance
OUT = HERE + "/../results"

assert ZR == ZS + 2 * ZP, "gears do not fit"
assert (ZS + ZR) % NP == 0, "planets cannot be equally spaced"
assert 2 * A * math.sin(math.pi / NP) > M * (ZP + 2), "planets touch each other"


def build():
    sun = gear_wire(M, ZS, thin=BACKLASH / 2).extrude(FACE).faces("<Z").workplane().circle(6.8).extrude(6)
    bore = cq.Workplane("XY").workplane(offset=-10).circle(2.55).extrude(40)
    bore = bore.cut(cq.Workplane("XY").box(10, 10, 60).translate((2.05 + 5, 0, 0)))      # D-shaft flat
    setscrew = cq.Workplane("XZ").center(0, -3).circle(1.25).extrude(20, both=True)
    sun = sun.cut(bore).cut(setscrew.intersect(cq.Workplane("XY").box(20, 20, 60).translate((0, 10, 0))))
    # planet runs on two 623 bearings (3 x 10 x 4), pressed in from both sides
    planet = (gear_wire(M, ZP, thin=BACKLASH / 2).extrude(FACE)
              .faces(">Z").workplane(origin=(0, 0, FACE)).circle(5.0).cutBlind(-4)
              .faces("<Z").workplane(origin=(0, 0, 0)).circle(5.0).cutBlind(-4)
              .faces(">Z").workplane(origin=(0, 0, FACE)).circle(4.0).cutThruAll())
    ring = (cq.Workplane("XY").circle(44).extrude(FACE + 1)
            .cut(gear_wire(M, ZR, add=1.25, ded=1.0, thin=-BACKLASH / 2).extrude(FACE + 1)))
    ring = ring.faces(">Z").workplane(origin=(0, 0, 0)).polarArray(41, 30, 360, 6).hole(3.4)
    carrier = (cq.Workplane("XY").circle(A + 7).extrude(5).faces(">Z").workplane().circle(8).extrude(1)
               .faces(">Z").workplane().circle(6).extrude(24))
    carrier = carrier.cut(cq.Workplane("XY").workplane(offset=17).rect(20, 20).extrude(20)
                          .cut(cq.Workplane("XY").workplane(offset=17).rect(20, 10).extrude(20)))   # two flats
    pins = cq.Workplane("XY").polarArray(A, 0, 360, NP).circle(1.45).extrude(5)                    # M3 pins, tapped
    carrier = carrier.cut(pins)
    motor_plate = (cq.Workplane("XY").circle(44).extrude(6).faces(">Z").workplane().circle(11.2).cutThruAll()
                   .faces(">Z").workplane(origin=(0, 0, 0)).rect(31, 31, forConstruction=True).vertices().cboreHole(3.4, 6.5, 3)
                   .faces(">Z").workplane(origin=(0, 0, 0)).polarArray(41, 30, 360, 6).hole(2.6))
    cover = (cq.Workplane("XY").circle(44).extrude(14).faces("<Z").workplane().circle(34).cutBlind(-7)
             .faces(">Z").workplane(origin=(0, 0, 0)).circle(8.0).cutBlind(-7)
             .faces("<Z").workplane(origin=(0, 0, 0), offset=-7).circle(10.5).cutBlind(-5)   # seat for a 6801 bearing (12 x 21 x 5)
             .faces(">Z").workplane(origin=(0, 0, 0)).polarArray(41, 30, 360, 6).hole(3.4))
    return dict(sun=sun, planet=planet, ring=ring, carrier=carrier, motor_plate=motor_plate, cover=cover)


def pose(phi_sun):
    """Rolling constraints: carrier angle, and planet centre angle + spin that keep both meshes in phase."""
    c = phi_sun / RATIO
    planets = []
    for k in range(NP):
        al = c + 2 * math.pi * k / NP
        sun_phase = ZS * (al - phi_sun) / (2 * math.pi)
        psi = al + math.pi - 2 * math.pi / ZP * (0.5 - sun_phase)
        planets.append((al, psi))
    return c, planets


def place(p, al=0.0, psi=0.0, r=0.0, z=0.0):
    return p.rotate((0, 0, 0), (0, 0, 1), math.degrees(psi)).translate((r * math.cos(al), r * math.sin(al), z))


def assembled(P, phi=0.0, explode=0.0):
    c, pl = pose(phi)
    e = explode
    items = [("motor_plate", P["motor_plate"].translate((0, 0, -7 - 2.2 * e)), (.35, .38, .42)),
             ("ring", P["ring"].translate((0, 0, -1)), (.55, .60, .66)),
             ("sun", place(P["sun"], psi=phi, z=-1.2 * e), (.95, .62, .18))]
    items += [(f"planet{k+1}", place(P["planet"], a, s, A, 0.9 * e), (.20, .52, .78)) for k, (a, s) in enumerate(pl)]
    items += [("carrier", place(P["carrier"], psi=c, z=FACE + .5 + 2.0 * e), (.30, .66, .45)),
              ("cover", P["cover"].translate((0, 0, FACE + 3.4 * e)), (.75, .77, .80))]
    return items


if __name__ == "__main__":
    P = build(); os.makedirs(OUT, exist_ok=True)
    for n, p in P.items():
        assert p.val().isValid() and p.solids().size() == 1, n
    export(P, OUT + "/parts")
    asm = cq.Assembly(name="planetary_gearbox")
    for n, s, col in assembled(P):
        asm.add(s, name=n, color=cq.Color(*col))
    asm.export(OUT + "/gearbox_assembly.step")
    mm3 = {n: p.val().Volume() for n, p in P.items()}
    mass = 1.27e-3 * (sum(mm3.values()) + 2 * mm3["planet"])
    print(f"ratio {RATIO:.0f}:1, printed mass {mass:.0f} g at 100 % infill")

    # motion study: check every mesh for overlap over one full tooth pitch of the sun
    worst = 0
    for phi in np.linspace(0, 2 * math.pi / ZS, 7)[:-1]:
        _, pl = pose(phi); sun = place(P["sun"], psi=phi)
        a, s = pl[0]; pn = place(P["planet"], a, s, A)
        for other in (sun, P["ring"]):
            v = pn.intersect(other); worst = max(worst, sum(x.Volume() for x in v.solids().vals()))
    print(f"largest overlap volume while turning: {worst:.4f} mm3")
    it = [(n, s) for n, s, _ in assembled(P)]
    clash = [(a[0], b[0]) for i, a in enumerate(it) for b in it[i+1:]
             if sum(x.Volume() for x in a[1].intersect(b[1]).solids().vals()) > 0.01]
    print("static clashes in the assembly:", clash or "none")
    c1, p1 = pose(1.0); c0, p0 = pose(0.0)
    print(f"kinematics: 1 sun turn -> {c1-c0:.3f} carrier turn, planet spin {(p1[0][1]-p0[0][1]):.3f}")

    # tooth strength: load per tooth, Lewis equation, then FEA on a sun sector loaded at the tip
    ft = T_IN * 1e3 / (M * ZS / 2) / NP
    lewis = ft / (FACE * M * 0.309)                        # Y = 0.309 for 18 teeth, 20 deg full depth
    half = math.pi / ZS * 3
    sector = gear_wire(M, ZS).extrude(FACE).cut(cq.Workplane("XY").circle(4).extrude(FACE))
    wedge = cq.Workplane("XY").polyline([(0, 0), (20 * math.cos(half), -20 * math.sin(half)), (20 * math.cos(half), 20 * math.sin(half))]).close().extrude(FACE)
    sector = sector.intersect(wedge)
    rt = M * ZS / 2 + M
    res = fea(sector, lambda x, y, z: math.hypot(x, y) < 5.5 or abs(abs(math.atan2(y, x)) - half) < 1e-3,
              [(lambda x, y, z: abs(math.hypot(x, y) - rt) < 0.06 and abs(math.atan2(y, x)) < .05, (0, ft, 0))],
              E_PETG, NU, 1.2, ((8.4, 0, 5), 2.2, 0.35))
    X = res["xyz"]; root = (np.hypot(X[:, 0], X[:, 1]) < 8.6) & (np.hypot(X[:, 0], X[:, 1]) > 7.4) & (abs(X[:, 1]) < 1.6)
    s = np.percentile(res["vm"][root], 99)
    print(f"tangential load per mesh {ft:.1f} N | root stress: Lewis {lewis:.1f} MPa, FEA {s:.1f} MPa "
          f"({res['n_nodes']} nodes) | safety factor on yield {YIELD/s:.1f}")
    plot_fea(res, OUT + "/tooth_fea.png", f"Sun tooth, {ft:.1f} N at the tip", (30, -35), s * 1.1)
    render([(s_, c) for n, s_, c in assembled(P) if n not in ("cover", "motor_plate", "carrier")], OUT + "/gear_train.png", (0.5, -.8, 1.6))
    render([(s_, c) for n, s_, c in assembled(P, explode=16)], OUT + "/exploded.png", (1.4, -1.2, .7), (900, 1300), 1.0)
