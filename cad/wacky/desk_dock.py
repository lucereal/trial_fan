"""Desk dock: a low rounded foot the camera-mount body screws onto.

One 1/4"-20 x 3/4" socket-head cap screw comes up from underneath into the
body's own tripod nut, so the dock is just another camera mount. The body
drops 3 mm into a seat with its outline, which stops it twisting on the single
screw. The thread sits forward of the dock's middle, because the fan leans
back furthest (pointing straight up).

Drawn with the desk at z = 0, +Z up, the fan blowing toward +Y.
Prints as drawn, flat side down. Run body.py first.

    .venv/Scripts/python.exe wacky/desk_dock.py
"""
import json
import math

import numpy as np
import trimesh
from build123d import *

from wcommon import *        # noqa: F403

MOCK = OUT / "mockup"
P = json.loads((OUT / "pod_interface.json").read_text())
B = json.loads((MOCK / "balance.json").read_text())

# ---------------------------------------------------------------- PARAMETERS
W, D = 126.0, 150.0          # footprint, across and front to back
R = 34.0                     # its corners
BACK = 6.0                   # dock's middle sits this far behind the thread
EDGE_H = 5.0                 # height of the rim at the desk
SEAT = 3.0                   # how deep the body sits in
SEAT_CLEAR = 0.3             # a side
SEAT_WALL = 4.0              # shoulder around the seat
WEB = 6.5                    # plastic the screw head clamps
HEAD_D, HEAD_H = 11.0, 7.0   # pocket for the 9.5 x 6.35 socket head
SCREW_D, SCREW_L = 6.8, 19.05
PAD_D, PAD_DEPTH = 12.4, 1.0  # stick-on rubber feet, 12 mm
MIN_TIP = 12.0               # degrees, every direction, every tilt
# ---------------------------------------------------------------------------
# Dock frame: thread axis at x = y = 0, FRONT is +Y (model +Z), up is +Z.
TOP = HEAD_H + WEB + SEAT
SEAT_Z = TOP - SEAT

foot = Pos(0, -BACK) * RectangleRounded(W, D, R)
top = RectangleRounded(BODY_W + 2 * (SEAT_CLEAR + SEAT_WALL), BODY_D + 2 * (SEAT_CLEAR + SEAT_WALL),
                       8.0)
dock = extrude(foot, amount=EDGE_H)
dock += loft([Pos(0, 0, EDGE_H) * foot.face(), Pos(0, 0, TOP) * top.face()])
dock = chamfer(dock.edges().group_by(Axis.Z)[0], 0.6)
dock -= Pos(0, 0, SEAT_Z) * extrude(RectangleRounded(
    BODY_W + 2 * SEAT_CLEAR, BODY_D + 2 * SEAT_CLEAR, 0.6), amount=SEAT + 1)
dock -= Pos(0, 0, -1) * Cylinder(HEAD_D / 2, HEAD_H + 1, align=(Align.CENTER, Align.CENTER, Align.MIN))
dock -= Cylinder(SCREW_D / 2, 100)
pads = [(sx * (W / 2 - 18), -BACK + sy * (D / 2 - 18)) for sx in (-1, 1) for sy in (-1, 1)]
for x, y in pads:
    dock -= Pos(x, y, 0) * Cylinder(PAD_D / 2, 2 * PAD_DEPTH)

fails = []
sol = dock.solids()
if len(sol) != 1:
    fails.append(f"{len(sol)} solids")
dock = sol[0]
export_step(dock, str(OUT / "desk_dock.step"))
export_print(dock, OUT / "desk_dock_PRINT.stl")
back = import_step(str(OUT / "desk_dock.step")).solids()
if len(back) != 1 or abs(back[0].volume - dock.volume) > 1:
    fails.append("STEP round trip")
g = dock.volume * RHO * PRINT_FILL
bb = dock.bounding_box().size
print(f"desk dock {bb.X:.0f} x {bb.Y:.0f} x {bb.Z:.1f}, about {g:.0f} g printed")

# ---- screw stack
tip = SCREW_L - WEB
print(f"  screw tip {tip:.1f} mm into the body: nut spans {MOUNT_FLOOR:.0f}..{MOUNT_FLOOR + 5.56:.1f},"
      f" hole ends at {MOUNT_ROOM:.0f}")
if not MOUNT_FLOOR + 5.56 <= tip <= MOUNT_ROOM - 1:
    fails.append("screw length wrong")

# ---- seat, against the real mockup body. model (x, y, z) -> dock (-x, z, y)
TO_DOCK = Pos(0, 0, SEAT_Z) * Rot(X=90) * Rot(Y=180) * Pos(0, -B["bot"], -B["az"])
body = Compound(children=list(import_step(str(OUT / "body_set.step")).solids()))
placed = TO_DOCK * body
pieces = [TO_DOCK * s for s in body.solids()]         # booleans on a Compound were unreliable
pb = placed.bounding_box()
print(f"  body placed: bottom at {pb.min.Z:.2f} (seat {SEAT_Z:.2f}), front at y {pb.max.Y:+.1f}")
v, t = max(clash(dock, s) for s in pieces)
print(f"  body in the seat: {v:.2f} mm^3 overlap")
if v > 1 and t > 0.01 or abs(pb.min.Z - SEAT_Z) > 1e-3:
    fails.append("body does not sit in the seat")
tv, tt = max(clash(dock, Rot(Z=3) * s) for s in pieces)
if tv < 0.5:
    fails.append("seat does not stop a 3 deg twist")

# ---- which way is the display? it must face the dock's front
v_front = sum(vol(s.intersect(Pos(0, 27, SEAT_Z + 66) * Box(20, 1, 10))) for s in pieces)
v_back = sum(vol(s.intersect(Pos(0, -27, SEAT_Z + 15) * Box(20, 1, 10))) for s in pieces)
assert v_front < 1 < v_back, "display is not at the front"

# ---- tipping, both ways and sideways, every tilt, bare and fully dressed
dc = dock.center(CenterOf.MASS)
fixed = [(m, np.array([-c[0], c[2] - B["az"], c[1] - B["bot"] + SEAT_Z])) for m, c in B["fixed"]]
fixed.append((g, np.array([dc.X, dc.Y, dc.Z])))
# tipping is about the rubber feet, which are well inside the rim
fy = max(y for _, y in pads) + PAD_D / 2
ry = min(y for _, y in pads) - PAD_D / 2
fx = max(x for x, _ in pads) + PAD_D / 2
for label, m, com in (("bare", P["mass_bare"], P["com_bare"]), ("all accessories", P["mass_all"], P["com_all"])):
    worst = (99, 0, "")
    for up in range(B["tilt"][0], B["tilt"][1] + 1, 5):
        T = trimesh.transformations.rotation_matrix(math.radians(-up), [1, 0, 0], [0, P["piv_y"], B["az"]])
        c = (T @ np.array([*com, 1]))[:3]
        parts = fixed + [(m, np.array([-c[0], c[2] - B["az"], c[1] - B["bot"] + SEAT_Z]))]
        M = sum(a for a, _ in parts)
        cc = sum(a * p for a, p in parts) / M
        for way, lever in (("forward", fy - cc[1]), ("backward", cc[1] - ry), ("sideways", fx - abs(cc[0]))):
            a = math.degrees(math.atan2(lever, cc[2]))
            if a < worst[0]:
                worst = (a, up, way)
    print(f"  {label}: {M:.0f} g, tips past {worst[0]:.1f} deg at worst ({worst[2]}, tilt {worst[1]:+d})")
    if worst[0] < MIN_TIP:
        fails.append(f"{label}: only {worst[0]:.1f} deg of tip margin")

lines, pf = print_check(OUT / "desk_dock_PRINT.stl",
                        allow=[("screw head pocket roof", HEAD_H - 0.1, HEAD_H + 0.1, HEAD_D + 0.5),
                               ("rubber foot recess", PAD_DEPTH - 0.1, PAD_DEPTH + 0.1, PAD_D + 0.5)])
for ln in lines:
    print(f"  {ln}")
fails += pf

# model-frame copy for the assembly and the preview
export_stl(TO_DOCK.inverse() * dock, str(MOCK / "_dock.stl"), tolerance=0.05)
kids = []
for s, n in ((TO_DOCK.inverse() * dock, "desk_dock"), (body, "body"),
             (import_step(str(OUT / "pod.step")), "pod"), (import_step(str(OUT / "knob_placed.step")), "knob"),
             (Pos(0, 0, P["fan_mid"]) * Box(120, 120, P["fan_t"]), "fan"),
             *[(import_step(str(OUT / f"{f}.step")), f) for f in ("vanes_screw", "intake")]):
    sl = s.solids()
    s = sl[0] if len(sl) == 1 else Compound(children=list(sl))
    s.label = n
    kids.append(s)
export_step(Compound(children=kids), str(OUT / "ASSEMBLY_desk.step"))
finish(fails)
