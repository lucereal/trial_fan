"""ROUGH MODEL for review: one body that screws to camera mounts.

Replaces the shoe's plug and the docks. The pod and its tilt joint are kept.
The body holds the fan PCB (64 x 56), display, two buttons and SHT31, and has
two 1/4"-20 threads: underneath (tripod, clamp, magic arm) and on the -X side
(strap-on pole saddle). Not on the back: the first version had it there, and the
bellmouth hit the pole at 5 deg of tilt, because the head swings back 80 mm. Shape, size, balance and swing only: no lid, no screw
posts, no sensor fit. NOT FOR PRINTING.

Frame: model's, +Y up, fan blows +Z. Run build_wacky.py first.

    .venv/Scripts/python.exe wacky/body_mockup.py
"""
import json
import math

import numpy as np
import trimesh
from build123d import *

from wcommon import *        # noqa: F403
from common import BTN_HOLE_D, PANEL_T
from display_mount import add_display, keepouts, post_x, POST_D

MOCK = OUT / "mockup"
MOCK.mkdir(exist_ok=True)
P = json.loads((OUT / "pod_interface.json").read_text())
AZ = P["piv_z"]

# ---------------------------------------------------------------- PARAMETERS
W, H, D, R_EDGE = BODY_W, BODY_H, BODY_D, BODY_R        # wcommon.py
T = PANEL_T
STEM = 40.0                  # tilt axis down to the body's top, as the shoe
DISP_Y, BTN_Y, BTN_X = 64.0, 34.0, 20.0      # heights above the body's bottom
SLOT_YS, SLOT_W, SLOT_H = (7.0, 11.5, 16.0), 34.0, 2.2
PCB = (64.0, 56.0, 1.6)
PCB_Y0 = 24.5                # its bottom edge
PCB_FRONT = 24.0             # front wall to its solder side: display, wiring
PARTS_T = 25.0               # tallest part on the PCB
BLOCK = (30.0, 22.0, 36.0)   # solid mount block, W x H x D, at the back bottom
NUT_AF, NUT_T, NUT_FLOOR, STUD = 11.4, MOUNT_NUT_T, MOUNT_FLOOR, 6.8
SIDE_Y = 12.0                # side thread's height
# pole saddle
SAD_W, SAD_H, POLE_D = 46.0, 60.0, 40.0
APEX_X = -72.0               # V floor: puts the pole beside the 132 mm bellmouth
# ASSUMED masses, g
EXTRA = [("PCB with parts", 45.0), ("display", 20.0), ("buttons, sensor, nuts, wire", 35.0)]
# ---------------------------------------------------------------------------
TOP = P["piv_y"] - STEM
BOT = TOP - H
ZB, ZF = AZ - D / 2, AZ + D / 2


def ybox(w, h, d, x=0.0, y0=0.0, z0=0.0):
    """Box by width, height from y0 above the bottom, depth from model z0."""
    return Pos(x, BOT + y0 + h / 2, z0 + d / 2) * Box(w, h, d)


outer = Pos(0, BOT + H / 2, AZ) * Box(W, H, D)
outer = fillet(outer.edges().filter_by(Axis.Y), R_EDGE)
outer = chamfer(outer.edges().group_by(Axis.Y)[-1] + outer.edges().group_by(Axis.Y)[0], BODY_CH)
inner = Pos(0, BOT + H / 2, AZ) * Box(W - 2 * T, H - 2 * T, D - 2 * T)
inner = fillet(inner.edges().filter_by(Axis.Y), R_EDGE - T)
body = outer - inner
SIDE_Z = ZB + BLOCK[2] / 2
body += ybox(W / 2 + BLOCK[0] / 2, BLOCK[1], BLOCK[2], x=-(W / 2 - BLOCK[0] / 2) / 2, y0=0, z0=ZB) & outer

# front face: plate-local z = 0 is the face, +z goes inward; header side down
FACE = Pos(0, BOT + DISP_Y, ZF) * Rot(Y=180)
body = add_display(body, FACE)
for s in (-1, 1):
    body -= Pos(s * BTN_X, BOT + BTN_Y, ZF) * Cylinder(BTN_HOLE_D / 2, 2 * T + 2)
    body -= Pos(s * BTN_X, BOT + BTN_Y, ZF - 0.4) * Cone(BTN_HOLE_D / 2, BTN_HOLE_D / 2 + 0.8, 0.8)
for y in SLOT_YS:
    body -= ybox(SLOT_W, SLOT_H, 2 * T, y0=y - SLOT_H / 2, z0=ZF - T - 1)
# baffle: shelf over the sensor, from the front wall to the mount block
body += ybox(W - 1, 1.6, D - BLOCK[2] + 1, y0=21.0, z0=ZB + BLOCK[2] - 1) & outer
# back vents beside and above the board
for x in range(-24, 25, 8):
    body -= ybox(3, 30, 2 * T, x=x, y0=48, z0=ZB - 1)
# PCB, parts facing back; its own barrel jack comes out of the -X/+X side
PZ = ZF - PCB_FRONT - PCB[2]
pcb = ybox(*PCB, y0=PCB_Y0, z0=PZ)
parts = ybox(PCB[0] - 2, PCB[1] - 2, PARTS_T, y0=PCB_Y0 + 1, z0=PZ - PARTS_T)
JACK_Y = PCB_Y0 + (116 - 106.5)         # J3's body sits about here on the board
# Seen from behind (parts side) the jack is on the left edge: model +X
body -= ybox(6 * T, 10, 12, x=W / 2, y0=JACK_Y - 5, z0=PZ - 13)

# nuts: trapped behind a 5 mm floor, so a tightening screw pulls them onto it
hexn = extrude(RegularPolygon(NUT_AF / 2 / math.cos(math.pi / 6), 6), amount=NUT_T)
DOWN = Pos(0, BOT, AZ) * Rot(X=-90)                 # local +z up
SIDE = Pos(-W / 2, BOT + SIDE_Y, SIDE_Z) * Rot(Y=90)  # local +z is +X
for frame, room in ((DOWN, MOUNT_ROOM), (SIDE, MOUNT_ROOM)):
    body -= frame * Pos(0, 0, room / 2 - 0.5) * Cylinder(STUD / 2, room + 1)
    body -= frame * Pos(0, 0, NUT_FLOOR) * hexn

# tilt fork, the shoe's, standing on the body
import shoe as SH            # noqa: E402  (rebuilds the shoe; same files out)
fork = (SH.arm(SH.A_X0, SH.A_X1) + SH.arm(SH.B_X0, SH.B_X1)
        + Pos((SH.B_X0 + SH.A_X1) / 2, (TOP + SH.BRIDGE_Y) / 2 - 1, AZ)
        * Box(SH.A_X1 - SH.B_X0, SH.BRIDGE_Y - TOP + 2, 2 * STEM_HALF))
fork -= SH.cyl_x(BOLT_CLEAR_D, SH.B_X0 - 1, SH.A_X1 + 1)
body += fork

# pole saddle: spacer with a 120 deg V, two strap slots, a through bolt
sy = BOT + SIDE_Y + 8
tan60 = math.tan(math.radians(60))
xv = APEX_X - SAD_W / 2 / tan60                    # tips of the V
prof = make_face(Polyline((-W / 2, SIDE_Z - 18), (-W / 2, SIDE_Z + 18), (xv + 4, SIDE_Z + SAD_W / 2),
                          (xv, SIDE_Z + SAD_W / 2), (APEX_X, SIDE_Z), (xv, SIDE_Z - SAD_W / 2),
                          (xv + 4, SIDE_Z - SAD_W / 2), close=True))
# sketch (x, z): Rot(X=90) sends sketch y to +Z and the extrusion to -Y
saddle = Pos(0, sy + SAD_H / 2, 0) * Rot(X=90) * extrude(prof, amount=SAD_H)
for dy in (-21, 21):
    saddle -= Pos(APEX_X + 6, sy + dy, SIDE_Z) * Box(3.5, 10, SAD_W + 10)
bolt_axis = Pos(0, BOT + SIDE_Y, SIDE_Z)
saddle -= bolt_axis * Pos(APEX_X / 2 - W / 4, 0, 0) * Rot(Y=90) * Cylinder(STUD / 2, 80)
saddle -= bolt_axis * Pos(-W / 2 - 8 - 30, 0, 0) * Rot(Y=90) * Cylinder(7.5, 60)   # bolt head well
POLE_X = APEX_X - POLE_D / 2 / math.sin(math.radians(60))
pole = Pos(POLE_X, sy, SIDE_Z) * Rot(X=90) * Cylinder(POLE_D / 2, 460)

body_s = body.solids()
fails = []
print("\nROUGH BODY")
bb = outer.bounding_box().size
print(f"  {bb.X:.0f} wide x {bb.Y:.0f} tall x {bb.Z:.0f} deep; solids: {len(body_s)}")
if len(body_s) != 1:
    fails.append(f"{len(body_s)} body solids")

# ------------------------------------------------- do the real parts fit in it
items = {"PCB": pcb, "PCB parts": parts}
items.update({f"display {k}": FACE * s for k, s in keepouts().items()})
for s in (-1, 1):
    items[f"button board {s:+d}"] = ybox(30, 18, 1.6 + 6, x=s * BTN_X, y0=BTN_Y - 9, z0=ZF - T - 6 - 7.6)
items["sensor (20 x 14 guess)"] = ybox(20, 14, 5, y0=5, z0=ZF - T - 8)
names = list(items)
for n in names:
    v, t = clash(body, items[n])
    ok = not (v > 1 and t > 0.01)
    print(f"  {n:<26} vs body {v:7.1f} mm^3 -> {'fits' if ok else 'HITS'}")
    if not ok:
        fails.append(f"{n} hits the body")
    for m in names[names.index(n) + 1:]:
        v, t = clash(items[n], items[m])
        if v > 1 and t > 0.01:
            print(f"  {n} vs {m}: {v:.1f} mm^3 HITS")
            fails.append(f"{n} hits {m}")

# --------------------------------------------------------------- swing and balance
def bare(s):
    sl = s.solids()
    return sl[0] if len(sl) == 1 else Compound(children=list(sl))


head = {"pod": bare(import_step(str(OUT / "pod.step"))),
        "fan": Pos(0, 0, P["fan_mid"]) * Box(120, 120, P["fan_t"])}
for a, f in (("vanes", "vanes_screw"), ("intake", "intake")):
    head[a] = bare(import_step(str(OUT / f"{f}.step")))
knob = bare(import_step(str(OUT / "knob_placed.step")))


def mesh(s, n):
    f = MOCK / f"_{n}.stl"
    export_stl(s, str(f), tolerance=0.05)
    return trimesh.load_mesh(str(f))


MH = {k: mesh(s, k) for k, s in head.items()}
MF = {"body": mesh(body, "body"), "saddle": mesh(saddle, "saddle"),
      "pole": mesh(pole, "pole"), "knob": mesh(knob, "knob")}


def tm(up):
    return trimesh.transformations.rotation_matrix(math.radians(-up), [1, 0, 0], [0, P["piv_y"], AZ])


def hits(up, fixed):
    out = []
    for k, m0 in MH.items():
        m = m0.copy(); m.apply_transform(tm(up))
        for f in fixed:
            b = MF[f]
            if np.all(m.bounds[0] < b.bounds[1]) and np.all(b.bounds[0] < m.bounds[1]):
                r = trimesh.boolean.intersection([m, b], engine="manifold")
                if not r.is_empty and abs(r.volume) > 1:
                    out.append(f"{k} on {f}")
    return out


RANGE = {}
for label, fixed in (("on a tripod or clamp", ["body"]), ("on a pole", ["body", "saddle", "pole"])):
    rng = []
    for sgn in (-1, 1):
        a = 0
        while abs(a) < 90 and not hits(a + 5 * sgn, fixed):
            a += 5 * sgn
        rng.append(a)
        if abs(a) < 90:
            print(f"  {label}: stops at {a + 5 * sgn:+d}: {', '.join(hits(a + 5 * sgn, fixed))}")
    if hits(0, fixed):
        fails.append(f"{label}: collides at rest")
    RANGE[label] = rng
    print(f"  tilt {label}: {-rng[0]} down to {rng[1]} up")

body_g = vol(body) * RHO * 0.75                     # thin walls print nearly solid
bc = body.center(CenterOf.MASS)
fixed_m = [(body_g, np.array([bc.X, bc.Y, bc.Z]))]
fixed_m += [(g, np.array([0, BOT + H / 2, AZ])) for _, g in EXTRA]
tot = body_g + sum(g for _, g in EXTRA) + P["mass_all"]
print(f"  mass: body {body_g:.0f} + electronics {sum(g for _, g in EXTRA):.0f} (assumed)"
      f" + head with all accessories {P['mass_all']:.0f} = {tot:.0f} g")
lo, hi = RANGE["on a tripod or clamp"]
(MOCK / "balance.json").write_text(json.dumps(dict(
    bot=BOT, az=AZ, tilt=[lo, hi], fixed=[[g, list(map(float, p))] for g, p in fixed_m])))
worst = 0, 0, 0
tip = 99, 0
for up in range(lo, hi + 1, 5):
    c = (tm(up) @ np.array([*P["com_all"], 1]))[:3]
    cc = (P["mass_all"] * c + sum(g * p for g, p in fixed_m)) / tot
    off = cc[2] - AZ
    if abs(off) > abs(worst[1]):
        worst = up, off, cc[1] - BOT
    lever = D / 2 - abs(off)
    a = math.degrees(math.atan2(lever, cc[1] - BOT))
    if a < tip[0]:
        tip = a, up
    if up == 0:
        print(f"  level: mass centre {off:+.1f} mm from the thread, {cc[1] - BOT:.0f} mm up")
print(f"  worst at {worst[0]:+d} deg: {worst[1]:+.1f} mm from the thread ->"
      f" {tot / 1000 * 9.81 * abs(worst[1]) / 1000:.2f} N*m on the mount")
print(f"  just standing on its own base: tips past {tip[0]:.1f} deg (at {tip[1]:+d})")

export_step(body_s[0], str(MOCK / "mockup_body.step"))
v, t_ = clash(body, saddle)
if v > 1 and t_ > 0.01 or len(saddle.solids()) != 1:
    fails.append("saddle overlaps the body or is in pieces")
kids = dict(head, knob=knob, body=body, pole_saddle=saddle, pole=pole, pcb=pcb)
for k, s in kids.items():
    s.label = k
export_step(Compound(children=list(kids.values())), str(MOCK / "MOCKUP_body_pole.step"))
mesh(pcb, "pcb"); mesh(Compound(children=[FACE * keepouts()["digit block"]]), "disp")
print(f"  MOCKUP_body_pole.step in {MOCK.relative_to(ROOT)}")
print("\nFAILED: " + "; ".join(fails) if fails else "\nrough model checks passed")
