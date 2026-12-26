"""Ball-on-plate mechanism: base, centre post with universal joint, two servo brackets, panel tray."""
import math, os, sys
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE + "/../../tools")
from cadlib import export, render
OUT = HERE + "/../results"
ARM, HORN, H = 70.0, 20.0, 80.0                # plate lever, servo horn, pivot height [mm]
PANEL = (206.0, 160.0, 1.4)                    # 8.4 inch 4-wire panel outline
A_MAX = 12.0

base = cq.Workplane("XY").box(230, 190, 6, centered=(True, True, False)).edges("|Z").fillet(10)
base = base.faces(">Z").workplane().rect(205, 165, forConstruction=True).vertices().hole(4.5)
base = base.cut(cq.Workplane("XY").rect(24, 24, forConstruction=True).vertices().circle(1.6).extrude(6))
post = (cq.Workplane("XY").rect(36, 36).extrude(5).faces(">Z").workplane().circle(9).extrude(H - 6 - 5 - 14)
        .faces(">Z").workplane().rect(18, 18).extrude(22))
post = post.cut(cq.Workplane("XY").rect(10, 30).extrude(18).translate((0, 0, H - 6 - 12)))         # fork
post = post.cut(cq.Workplane("YZ").center(0, H - 6).circle(1.6).extrude(40, both=True))            # pin along X
post = post.cut(cq.Workplane("XY").rect(24, 24, forConstruction=True).vertices().circle(1.6).extrude(5))
cross = (cq.Workplane("XY").box(9.4, 9.4, 9.4).cut(cq.Workplane("YZ").circle(1.5).extrude(20, both=True))
         .cut(cq.Workplane("XZ").center(0, 0).circle(1.25).extrude(1.0)))
tray = cq.Workplane("XY").box(PANEL[0] + 6, PANEL[1] + 6, 5, centered=(True, True, False)).edges("|Z").fillet(4)
tray = tray.faces(">Z").workplane().rect(PANEL[0] + .6, PANEL[1] + .6).cutBlind(-1.6)
tray = tray.cut(cq.Workplane("XY").rect(PANEL[0] - 30, PANEL[1] - 30).extrude(1.8)
                .cut(cq.Workplane("XY").rect(200, 26).extrude(1.8)).cut(cq.Workplane("XY").rect(26, 200).extrude(1.8)))
lug = lambda: cq.Workplane("XY").box(10, 6, 12, centered=(True, True, False)).cut(cq.Workplane("XZ").center(0, 4).circle(1.6).extrude(10, both=True))
fork = cq.Workplane("XY").box(16, 5, 16, centered=(True, True, False)).cut(cq.Workplane("XZ").center(0, 4).circle(1.6).extrude(10, both=True))
tray = tray.union(lug().translate((ARM, 0, -12))).union(lug().rotate((0, 0, 0), (0, 0, 1), 90).translate((0, ARM, -12)))
tray = tray.union(fork.translate((0, 12.5, -16))).union(fork.translate((0, -12.5, -16)))
bracket = cq.Workplane("XY").box(54, 24, 4, centered=(True, True, False)).union(cq.Workplane("XY").box(54, 4, 28, centered=(True, True, False)).translate((0, 10, 0)))
bracket = bracket.cut(cq.Workplane("XZ").center(0, 16).rect(40.6, 20.4).extrude(40, both=True).intersect(cq.Workplane("XY").box(60, 10, 60).translate((0, 10, 0))))
bracket = bracket.cut(cq.Workplane("XZ").pushPoints([(x, z) for x in (-24.6, 24.6) for z in (11, 21)]).circle(1.6).extrude(40, both=True))
bracket = bracket.cut(cq.Workplane("XY").pushPoints([(-18, -4), (18, -4)]).circle(1.6).extrude(4))
parts = dict(base=base, post=post, universal_cross=cross, tray=tray, servo_bracket=bracket)

if __name__ == "__main__":
    for n, p in parts.items(): assert p.val().isValid() and p.solids().size() == 1, (n, p.solids().size())
    export(parts, OUT + "/parts")
    servo_deg = math.degrees(math.asin(min(1, ARM * math.sin(math.radians(A_MAX)) / HORN)))
    print(f"plate {A_MAX:.0f} deg needs about {servo_deg:.0f} deg at the servo; tray {tray.val().Volume()*1.24e-3:.0f} g")
    corner = (PANEL[0] + 6) / 2 * math.sin(math.radians(A_MAX))
    print(f"lowest tray edge at {A_MAX:.0f} deg tilt: {H - corner:.0f} mm above the table, base top at 6 mm")
    zt = H + 12
    tilt = lambda s: s.rotate((0, 0, H), (1, 0, H), 5).rotate((0, 0, H), (0, 1, H), -6)
    ball = cq.Workplane("XY").sphere(12.7).translate((30, 20, zt + 5 + 12.0))
    panel = cq.Workplane("XY").box(*PANEL, centered=(True, True, False)).translate((0, 0, zt + 3.5))
    G, B, R = (.55, .6, .66), (.2, .52, .78), (.82, .33, .25)
    items = [("base", base, G), ("post", post.translate((0, 0, 6)), (.35, .38, .42)), ("cross", cross.translate((0, 0, H)), R),
             ("tray", tilt(tray.translate((0, 0, zt))), B), ("panel", tilt(panel), (.85, .9, .93)), ("ball", tilt(ball), (.95, .62, .18)),
             ("bracket_x", bracket.translate((ARM - 10, -30, 6)), R), ("bracket_y", bracket.rotate((0, 0, 0), (0, 0, 1), 90).translate((-30, ARM - 10, 6)), R)]
    asm = cq.Assembly(name="ball_on_plate")
    for n, s, c in items: asm.add(s, name=n, color=cq.Color(*c))
    asm.export(OUT + "/ball_on_plate_assembly.step")
    render([(s, c) for _, s, c in items], OUT + "/cad.png", (1, -1.5, .75), zoom=1.05)
