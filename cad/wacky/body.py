"""The wacky body: electronics housing that screws onto camera mounts.

Three printed parts:
  BODY   front, sides, top and bottom in one, open at the back. Holds display,
         buttons, sensor, fan PCB and two trapped 1/4"-20 nuts. Prints front
         face down, so the display mount prints as its coupon did.
  BACK   flat vented panel, four M3 x 6 into inserts (x 8 would bottom out). Off = PCB and USB reachable.
  NECK   the tilt fork on a flange, four M3 x 8 down into inserts in the top.
         Separate because on the face-down body it would hang in the air; on its
         own it prints upright, exactly as tilt_coupon.py did.

LOCAL frame for body and back, which is also the print frame: the outside of
the front is z = 0, z is depth toward the back, y is height above the bottom,
and x runs left to right AS SEEN FROM BEHIND (so local x = -model x).

    .venv/Scripts/python.exe wacky/body.py      (after pod.py)
"""
import json
import math

import numpy as np
import trimesh
from build123d import *

from wcommon import *        # noqa: F403
from common import BTN_HOLE_D, BTN_POST_D, BTN_POST_SPAN, BTN_STANDOFF, PANEL_T
import display_mount as DM

P = json.loads((OUT / "pod_interface.json").read_text())
AZ, PIV_Y = P["piv_z"], P["piv_y"]
MOCK = OUT / "mockup"
MOCK.mkdir(exist_ok=True)
LOW = (Align.CENTER, Align.CENTER, Align.MIN)

# ---------------------------------------------------------------- PARAMETERS
W, H, D = BODY_W, BODY_H, BODY_D
T = PANEL_T                                  # 2.4 walls
R_TOP, R_BOT = 14.0, 5.0                     # corners, seen from the front
R_FRONT = 14.0                               # front edge: an arc from 45 deg to straight
BACK_T = 2.4
DISP_Y, BTN_Y, BTN_X = 66.0, 40.5, 19.0
BTN_BEVEL = 0.8
# sensor: SHT31 board, 13 x 10.5, over the slots
SEN_W, SEN_H, SEN_CLEAR, SEN_Y = 13.0, 10.5, 0.25, 11.5
SEN_STAND, SEN_WALL_H = 2.5, 5.5
SLOT_YS, SLOT_W, SLOT_H, SLOT_BEVEL = (7.0, 11.5, 16.0), 34.0, 2.2, 0.8
SHELF_Y, SHELF_T = 21.0, 1.6                 # heat baffle over sensor and wiring board
# main PCB, solder side to the front. KiCad (kx, ky) -> local
PCB_W, PCB_H, PCB_T, PARTS_T = 64.0, 56.0, 1.6, 25.0
PCB_CX, PCB_Y0, PCB_Z = -2.0, 23.6, 24.0
JACK = (14.0, 14.0)                          # opening: lets a plug's moulding in
JACK_AXIS = 6.5                              # barrel axis above the PCB (ASSUMED; jack is 9 wide, 11 tall)
COL = 3.6                                    # half size of the PCB columns
# mounts
BLOCK_X0 = -9.0                              # solid block from here to the +x wall
NUT_AF, STUD = 11.4, 6.8
SIDE_Y, SIDE_Z = 10.5, D - 18.0
# back panel screws, local (x, y)
BACK_SCREWS = [(-33.3, 20.4), (33.3, 20.4), (-26.0, 84.0), (26.0, 84.0)]
# neck
FLANGE = (44.0, 40.0, 5.0)
NECK_SCREWS = [(sx * 17.0, sz * 15.0) for sx in (-1, 1) for sz in (-1, 1)]
PAD_Y = H - 6.9                              # underside of the thick patch under the neck
CABLE_X, CABLE_W = 10.0, 5.0                 # fan lead slot, top edge of the back panel
# ---------------------------------------------------------------------------
BOT = PIV_Y - STEM_L - H                     # model y of the body's underside
ZF = AZ + D / 2
TO_MODEL = Pos(0, BOT, ZF) * Rot(Y=180)
ZR = D - BACK_T                              # the body's rear rim
kx = lambda x: x - 132.0 + PCB_CX
ky = lambda y: PCB_Y0 + 116.0 - y
HOLES = [(kx(a), ky(b)) for a in (103.5, 160.5) for b in (63.5, 112.5)]


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def outline(i):
    """The body's silhouette, shrunk by i on every side."""
    r = Pos(0, H / 2) * Rectangle(W - 2 * i, H - 2 * i)
    top, bot = r.vertices().group_by(Axis.Y)[-1], r.vertices().group_by(Axis.Y)[0]
    r = fillet(top, R_TOP - i)
    return fillet(r.vertices().group_by(Axis.Y)[0], max(R_BOT - i, 0.4))


ARC_H = R_FRONT * math.sin(math.pi / 4)
inset = lambda z: 0.0 if z >= ARC_H else R_FRONT - math.sqrt(R_FRONT ** 2 - (ARC_H - z) ** 2)


def pillow(z0, z1, grow):
    """Solid from z0 to z1 whose front edge follows the arc; grow = extra inset."""
    zs = [z0 + (ARC_H) * k / 10 for k in range(11)]
    s = None
    for a, b in zip(zs, zs[1:]):
        seg = loft([Pos(0, 0, a) * outline(inset(a - z0) + grow).face(),
                    Pos(0, 0, b) * outline(inset(b - z0) + grow).face()], ruled=True)
        s = seg if s is None else s + seg
    return s + Pos(0, 0, zs[-1]) * extrude(outline(grow), amount=z1 - zs[-1])


def wedge(x0, x1, y0, y1, z0, z1, gx=0, gy=0):
    """Box z0..z1 with a 45 deg start: the low-z end shrinks toward the wall it
    grows from. gx = +1 keeps the x1 side, -1 the x0 side; gy likewise."""
    k = min([x1 - x0] * bool(gx) + [y1 - y0] * bool(gy)) - 0.3
    f = lambda a, b, g, c: (a + c, b) if g > 0 else ((a, b - c) if g < 0 else (a, b))
    (a0, a1), (b0, b1) = f(x0, x1, gx, k), f(y0, y1, gy, k)
    rect = lambda p, q, r, s, z: Pos((p + q) / 2, (r + s) / 2, z) * Rectangle(q - p, s - r).face()
    return (box(x0, x1, y0, y1, z0, z1)
            + loft([rect(a0, a1, b0, b1, z0 - k), rect(x0, x1, y0, y1, z0)], ruled=True))


fails = []
outer = pillow(0, ZR, 0.0)
body = outer - pillow(T, ZR + 1, T)

# ================================================ solid features, then cuts
add = []
# shelf between the cool room below and the electronics above
add.append(box(-W / 2 + 1, W / 2 - 1, SHELF_Y, SHELF_Y + SHELF_T, 0.5, ZR))
# mount block; its front is a 45 deg valley so nothing hangs
zb = D - 36.0
half = (SHELF_Y - T) / 2
blk = box(BLOCK_X0, W / 2 - 1, 1, SHELF_Y + SHELF_T, zb - half, ZR)
valley = make_face(Polyline((zb - half - 1, T), (zb - half, T), (zb, T + half), (zb - half, SHELF_Y),
                            (zb - half - 1, SHELF_Y), close=True))        # (z, y)
v3 = extrude(Plane(origin=(BLOCK_X0 - 1, 0, 0), x_dir=(0, 0, 1), z_dir=(1, 0, 0)) * Pos(0, 0) *
             make_face(Polyline(*[(z, -y) for z, y in ((zb - half - 1, T), (zb - half, T), (zb, T + half),
                                                      (zb - half, SHELF_Y), (zb - half - 1, SHELF_Y))], close=True)),
             amount=W)
if v3.bounding_box().max.Y < 0:              # plane's y axis can point either way
    v3 = v3.mirror(Plane.XZ)
add.append(blk - v3)
# PCB columns: lower pair stand on the shelf, upper pair grow from the corners
for hx, hy in HOLES:
    s = 1 if hx > 0 else -1
    xs = (hx - COL, W / 2 - 1) if s > 0 else (-W / 2 + 1, hx + COL)
    if hy < 50:
        add.append(box(*xs, SHELF_Y + 0.5, hy + COL, 0.5, PCB_Z))
    else:
        add.append(wedge(*xs, hy - COL, H - 1, PCB_Z - 6.5, PCB_Z, gx=s, gy=1))
# back panel bosses
for bx, by in BACK_SCREWS:
    s = 1 if bx > 0 else -1
    if by > 50:
        add.append(wedge(bx - 3.7, bx + 3.7, by - 3.7, H - 1, ZR - 6.5, ZR, gy=1))
    else:                                    # centred on the shelf, to keep the wiring bay tall
        xs = (-W / 2 + 1, bx + 3.7) if s < 0 else (bx - 3.7, W / 2 - 1)
        add.append(wedge(*xs, by - 3.7, by + 3.7, ZR - 6.5, ZR, gx=s, gy=1))
# thick patch in the top for the neck's inserts
add.append(wedge(-22, 22, PAD_Y, H - 1, D / 2 - 20, D / 2 + 20, gy=1))
for a in add:
    body += a & outer

# front-wall features, each proven on a coupon
body = DM.add_display(body, Pos(0, DISP_Y, 0))
for s in (-1, 1):
    for q in (-1, 1):
        at = Pos(s * BTN_X + q * BTN_POST_SPAN / 2, BTN_Y, PANEL_T)
        body += at * Cylinder(BTN_POST_D / 2, BTN_STANDOFF, align=LOW)
for s in (-1, 1):
    for q in (-1, 1):
        body -= Pos(s * BTN_X + q * BTN_POST_SPAN / 2, BTN_Y, PANEL_T + BTN_STANDOFF - INSERT3_HOLE_DEPTH
                    ) * Cylinder(INSERT3_HOLE_D / 2, INSERT3_HOLE_DEPTH + 1, align=LOW)
    body -= Pos(s * BTN_X, BTN_Y, -1) * Cylinder(BTN_HOLE_D / 2, PANEL_T + 2, align=LOW)
    body -= Pos(s * BTN_X, BTN_Y, BTN_BEVEL / 2) * Cone(BTN_HOLE_D / 2 + BTN_BEVEL, BTN_HOLE_D / 2, BTN_BEVEL)
# sensor slots and holder: side rails with a step that stands the board off
for y in SLOT_YS:
    body -= Pos(0, y, -1) * extrude(RectangleRounded(SLOT_W, SLOT_H, SLOT_H / 2 - 0.05), amount=T + 1.5)
    body -= Pos(0, y, 0) * DM.taper(SLOT_W, SLOT_H, SLOT_H / 2 - 0.05, SLOT_BEVEL)
rx = SEN_W / 2 + SEN_CLEAR
for s in (-1, 1):
    a, b = sorted((s * rx, s * (rx + 1.6)))
    c, e = sorted((s * (rx - 1.2), s * (rx + 0.5)))
    body += box(a, b, SEN_Y - 5, SEN_Y + 5, T - 0.5, T + SEN_WALL_H)
    body += box(c, e, SEN_Y - 5, SEN_Y + 5, T - 0.5, T + SEN_STAND)

# PCB, panel and neck inserts
for hx, hy in HOLES:
    body -= Pos(hx, hy, PCB_Z - INSERT3_HOLE_DEPTH) * Cylinder(INSERT3_HOLE_D / 2, 20, align=LOW)
for bx, by in BACK_SCREWS:
    body -= Pos(bx, by, ZR - INSERT3_HOLE_DEPTH) * Cylinder(INSERT3_HOLE_D / 2, 20, align=LOW)
for nx, nz in NECK_SCREWS:
    body -= Pos(nx, H + 1 - (INSERT3_HOLE_DEPTH + 1) / 2, D / 2 + nz) * Rot(X=90) * Cylinder(
        INSERT3_HOLE_D / 2, INSERT3_HOLE_DEPTH + 1)
# DC jack: an opening in the -x wall (the fan's right side from the front)
JY, JZ = ky(102.0), PCB_Z + PCB_T + JACK_AXIS
body -= (Pos(-W / 2, JY, JZ) * Rot(Y=90) * extrude(RectangleRounded(JACK[1], JACK[0], 4.0), amount=8, both=True)
         ) & box(-W, -W / 2 + T + 0.01, 0, H, 0, D)
# bottom nut: slides in from the wiring bay, then sits on a 5 mm floor
zc = D / 2
hexa = lambda rot: RegularPolygon(NUT_AF / 2 / math.cos(math.pi / 6), 6, rotation=rot)
n0, n1 = MOUNT_FLOOR, MOUNT_FLOOR + MOUNT_NUT_T
body -= Pos(0, -1, zc) * Rot(X=-90) * Cylinder(STUD / 2, MOUNT_ROOM + 1, align=LOW)
body -= Pos(0, n0, zc) * Rot(X=-90) * extrude(hexa(0), amount=MOUNT_NUT_T)
body -= box(BLOCK_X0 - 1, 0, n0, n1, zc - NUT_AF / 2, zc + NUT_AF / 2)
# side nut: slides in from the back
body -= Pos(W / 2 + 1, SIDE_Y, SIDE_Z) * Rot(Y=-90) * Cylinder(STUD / 2, MOUNT_ROOM + 1, align=LOW)
body -= Pos(W / 2 - n0, SIDE_Y, SIDE_Z) * Rot(Y=-90) * extrude(hexa(0), amount=MOUNT_NUT_T)
body -= box(W / 2 - n1, W / 2 - n0, SIDE_Y - NUT_AF / 2, SIDE_Y + NUT_AF / 2, SIDE_Z, ZR + 1)
# wires from the bay up to the electronics: notch in the shelf's rear edge
body -= box(-26, -16, SHELF_Y - 1, SHELF_Y + SHELF_T + 1, ZR - 12, ZR + 1)
# and one in front of the PCB for the display's wires: the PCB's lower edge is
# only 1 mm above the shelf, so nothing can pass under it
body -= box(-26, -14, SHELF_Y - 1, SHELF_Y + SHELF_T + 1, 10, 22)

# =================================================================== back
back = Pos(0, 0, ZR) * extrude(outline(0), amount=BACK_T)
back = chamfer(back.edges().group_by(Axis.Z)[-1], 1.0)
for bx, by in BACK_SCREWS:
    back -= Pos(bx, by, ZR - 1) * Cylinder(LUG_SCREW_D / 2, 10, align=LOW)
for x in range(-24, 25, 8):
    back -= Pos(x, 52, ZR - 1) * extrude(SlotOverall(38, 3.2, rotation=90), amount=10)
back -= box(CABLE_X - CABLE_W / 2, CABLE_X + CABLE_W / 2, 82.5, H + 1, ZR - 1, D + 1)
back -= Pos(CABLE_X, 82.5, ZR - 1) * Cylinder(CABLE_W / 2, 10, align=LOW)
# the lead also has to cross the body's top wall behind the neck patch
body -= box(CABLE_X - CABLE_W / 2, CABLE_X + CABLE_W / 2, H - T - 1, H + 1, ZR - 4, ZR + 1)

# =================================================================== neck
# own frame: tilt bolt along x at z = 0, z up, y = -model z
a0 = KEEL_W / 2 + FORK_GAP
a1, b0 = a0 + ARM_A_T, -(a0 + ARM_B_T)
bridge = -(KEEL_R + BRIDGE_CLEAR)


def arm(x0, x1):
    s = make_face(Polyline((-STEM_HALF, bridge - 1), (-STEM_HALF, 2), (0, 12), (STEM_HALF, 2),
                           (STEM_HALF, bridge - 1), close=True))
    return Pos(x0, 0, 0) * extrude(Plane.YZ * s, amount=x1 - x0)


def cx(d, x0, x1):
    return Pos((x0 + x1) / 2, 0, 0) * Rot(Y=90) * Cylinder(d / 2, abs(x1 - x0))


mid, wid = (b0 + a1) / 2, a1 - b0
neck = arm(a0, a1) + arm(b0, -a0)
neck += Pos(mid, 0, (bridge - STEM_L) / 2) * Box(wid, 2 * STEM_HALF, bridge + STEM_L)
neck = neck & (Pos(mid, 0, -STEM_L) * extrude(RectangleRounded(wid, 2 * STEM_HALF, 4.0), amount=80))
fl = Pos(0, 0, -STEM_L) * extrude(RectangleRounded(FLANGE[0], FLANGE[1], 9.0), amount=FLANGE[2])
neck += chamfer(fl.edges().group_by(Axis.Z)[-1], 2.0)
neck += loft([Pos(mid, 0, -STEM_L + FLANGE[2]) * RectangleRounded(wid + 3, 2 * STEM_HALF + 3, 5.5).face(),
              Pos(mid, 0, -STEM_L + FLANGE[2] + 1.5) * RectangleRounded(wid, 2 * STEM_HALF, 4.0).face()])
neck -= cx(BOLT_CLEAR_D, -a0 - ARM_B_NECK - 0.5, a1 + 1)
neck -= cx(INSERT_HOLE_D, b0 - 1, -a0 - ARM_B_NECK)
neck -= Pos(a0 - RELIEF_W / 2, 0, (bridge + 1 - RELIEF_L) / 2) * Box(RELIEF_W, 60, RELIEF_L + bridge + 1)
for nx, nz in NECK_SCREWS:
    neck -= Pos(nx, nz, -STEM_L - 1) * Cylinder(LUG_SCREW_D / 2, 20, align=LOW)
    neck -= Pos(nx, nz, -STEM_L + 3.5) * Cylinder(LUG_HEAD_D / 2, 8, align=LOW)
NECK_TO_MODEL = Pos(0, PIV_Y, AZ) * Rot(X=-90)

# ================================================================= exports
parts = {}
for n, s, allow in (
        ("body", body, [("DC jack opening", 0, 60, 14.5), ("nut slots and stud holes", 0, 60, 6.9),
                        ("cable slot", 0, 60, 5.5)]),
        ("back", back, []),
        ("neck", neck, [("bolt and insert roofs", 0, 60, 6.0)])):
    sl = s.solids()
    if len(sl) != 1:
        fails.append(f"{n}: {len(sl)} solids, volumes {[round(x.volume) for x in sl]}")
    s = max(sl, key=lambda x: x.volume)
    export_step(s, str(OUT / f"{n}.step"))
    r = import_step(str(OUT / f"{n}.step")).solids()
    if len(r) != 1 or abs(r[0].volume - s.volume) > 1:
        fails.append(f"{n}: STEP round trip")
    parts[n] = r[0]
    export_print(s, OUT / f"{n}_PRINT.stl", (180, 0, 0) if n == "back" else (0, 0, 0))
    print(f"{n}: {s.volume * RHO:.0f} g solid")
    lines, pf = print_check(OUT / f"{n}_PRINT.stl", allow=allow)
    for ln in lines:
        print("  " + ln)
    fails += pf
body, back, neck = parts["body"], parts["back"], parts["neck"]

# ================================================================== checks
bb = (body + back).bounding_box()
print(f"\noverall {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}")
pcb = box(PCB_CX - 32, PCB_CX + 32, PCB_Y0, PCB_Y0 + 56, PCB_Z, PCB_Z + PCB_T)
keep = {"PCB": pcb,
        "PCB parts": box(PCB_CX - 31, PCB_CX + 31, PCB_Y0 + 1, PCB_Y0 + 55, PCB_Z + PCB_T, PCB_Z + PCB_T + PARTS_T),
        # solder joints and wires, clear of the four corner pads
        "PCB solder side": box(PCB_CX - 24, PCB_CX + 24, PCB_Y0 + 2, PCB_Y0 + 54, PCB_Z - 2.0, PCB_Z),
        "sensor board": box(-SEN_W / 2, SEN_W / 2, SEN_Y - SEN_H / 2, SEN_Y + SEN_H / 2, T + SEN_STAND, T + SEN_STAND + 1.6),
        "wiring board, at the back corner": box(-32.3, -12.3, T + 0.5, T + 14.2, 16, ZR - 0.5),
        "wiring board, elsewhere": box(-27.5, -12.3, T + 0.5, T + 18.5, 16, ZR - 0.5),
        "bottom nut path": box(BLOCK_X0, 0, n0 + .1, n1 - .1, zc - 5.6, zc + 5.6),
        "side nut path": box(W / 2 - n1 + .1, W / 2 - n0 - .1, SIDE_Y - 5.6, SIDE_Y + 5.6, SIDE_Z, ZR),
        # the wired board is 11-15 tall, not exact. 17 allowed, in place and
        # on the way in: slid along the mount block, past the corner post, then left
        "tall terminals, in place": box(-32.3, -12.3, T + 0.5, T + 17, 16, 42),
        "tall terminals, sliding in": box(-29.3, -9.3, T + 0.5, T + 17, 16, ZR),
        # screw terminals face the sides: their wires bend in these strips
        "terminal wires, left": box(-35.4, -32.4, T + 3, T + 13, 14, 40),
        "terminal wires, right": box(-12.2, -9.2, T + 3, T + 13, 14, 52),
        "display wires, bay to front": box(-25, -15, T + 15, 31, 17, 21),
        "sensor wires, bay to slots": box(-14, 5, 10, 14, 8.2, 10.4),
        "J4 cable, bay to back": box(-25, -17, T + 15, 31, 51, ZR - 0.2),
        "12 mm plug moulding": Pos(-W / 2 - 10, JY, JZ) * Rot(Y=90) * Cylinder(6, 32)}
for k, s in DM.keepouts().items():
    keep[f"display {k}"] = Pos(0, DISP_Y, 0) * s
for i, s in enumerate(DM.clip_keepouts()):
    keep[f"display clip {i}"] = Pos(0, DISP_Y, 0) * s
for s in (-1, 1):
    keep[f"button board {s:+d}"] = box(s * BTN_X - 15, s * BTN_X + 15, BTN_Y - 9, BTN_Y + 9,
                                      T + BTN_STANDOFF, T + BTN_STANDOFF + 7.6)
names = list(keep)
OK_PAIRS = {("terminal wires, right", "bottom nut path"), ("wiring board, at the back corner", "J4 cable, bay to back"), ("wiring board, elsewhere", "J4 cable, bay to back"),
            ("wiring board, elsewhere", "display wires, bay to front"), ("bottom nut path", "terminal wires, right"), ("wiring board, at the back corner", "wiring board, elsewhere"), ("PCB parts", "12 mm plug moulding")}
for i, n in enumerate(names):
    for w, s in (("body", body), ("back", back)):
        v, t = clash(s, keep[n])
        if v > 0.5 and t > 0.01:
            fails.append(f"{n} hits the {w} ({v:.1f} mm^3)")
    for m in names[i + 1:]:
        v, t = clash(keep[n], keep[m])
        if n.startswith("tall") or m.startswith("tall"):      # same board, other positions
            continue
        if v > 0.5 and t > 0.01 and (n, m) not in OK_PAIRS and not (n.startswith("display") and m.startswith("display")):
            fails.append(f"{n} hits {m} ({v:.1f} mm^3)")
print(f"  {len(names)} real parts and paths tried in the body")


def frac(part, probe):
    return vol(part.intersect(probe)) / vol(probe)


# every insert hole: open, with plastic round it and under it
def insert_ok(label, part, at, depth=INSERT3_HOLE_DEPTH, d=INSERT3_HOLE_D, wall=1.2):
    """at: location with the hole's mouth at its origin, +z pointing out."""
    hole = at * Pos(0, 0, -depth + 0.05) * Cylinder(d / 2 - 0.1, depth - 0.1, align=LOW)
    ring = at * Pos(0, 0, -depth) * (Cylinder(d / 2 + wall, depth - 0.1, align=LOW) - Cylinder(d / 2 + 0.02, depth, align=LOW))
    o, r = frac(part, hole), frac(part, ring)
    if o > 0.01 or r < 0.97:
        fails.append(f"insert {label}: hole {o:.0%} blocked, wall {r:.0%}")


for i, (a, b) in enumerate(HOLES):
    insert_ok(f"PCB {i}", body, Pos(a, b, PCB_Z))
for i, (a, b) in enumerate(BACK_SCREWS):
    insert_ok(f"back {i}", body, Pos(a, b, ZR), wall=1.0)
for i, (a, b) in enumerate(NECK_SCREWS):
    insert_ok(f"neck {i}", body, Pos(a, H, D / 2 + b) * Rot(X=-90))
    if frac(neck, Pos(a, b, -STEM_L + 3.6) * Cylinder(LUG_HEAD_D / 2 - .1, 60, align=LOW)) > 0.001:
        fails.append("neck screw has no straight path for the key")
insert_ok("tilt", neck, Pos(b0, 0, 0) * Rot(Y=-90), INSERT_HOLE_DEPTH, INSERT_HOLE_D, 2.0)
# nut floors: solid ring between the nut and the outside
for lab, at in (("bottom", Pos(0, 0, zc) * Rot(X=-90)), ("side", Pos(W / 2, SIDE_Y, SIDE_Z) * Rot(Y=-90))):
    ring = at * Pos(0, 0, 0.3) * (Cylinder(5.6, n0 - 0.4, align=LOW) - Cylinder(STUD / 2 + 0.05, n0, align=LOW))
    fr = frac(body, ring)
    print(f"  {lab} nut floor {fr:.0%} solid")
    if fr < 0.97:
        fails.append(f"{lab} nut floor only {fr:.0%}")
    if frac(body, at * Cylinder(3.2, MOUNT_ROOM - 0.1, align=LOW)) > 0.001:
        fails.append(f"{lab} stud hole blocked")
# the sensor sees the room: straight holes through the wall under the board
op = 1 - frac(body, box(-5, 5, SLOT_YS[1] - 0.9, SLOT_YS[1] + 0.9, 0.01, T + SEN_STAND))
if op < 0.99:
    fails.append("slots do not reach the sensor")
JX = kx(114.5 - 13.7)
print(f"  DC jack's mouth is {W / 2 + JX:.1f} mm inside the outer face")

# ---- whole fan: tilt sweep and balance data for the dock
body_m, back_m, neck_m = TO_MODEL * body, TO_MODEL * back, NECK_TO_MODEL * neck
for a, b, la in ((body_m, neck_m, "neck and body"), (body_m, back_m, "back and body"), (back_m, neck_m, "back and neck")):
    v, t = clash(a, b)
    if v > 0.5 and t > 0.01:
        fails.append(f"{la} overlap {v:.1f} mm^3")


def bare(s):
    sl = s.solids()
    return sl[0] if len(sl) == 1 else Compound(children=list(sl))


head = {"pod": bare(import_step(str(OUT / "pod.step"))),
        "fan": Pos(0, 0, P["fan_mid"]) * Box(120, 120, P["fan_t"]),
        "vanes": bare(import_step(str(OUT / "vanes_screw.step"))),
        "intake": bare(import_step(str(OUT / "intake.step")))}
fixed = {"body": body_m, "back": back_m, "neck": neck_m, "knob": bare(import_step(str(OUT / "knob_placed.step")))}


def mesh(s, n):
    f = MOCK / f"_{n}.stl"
    export_stl(s, str(f), tolerance=0.05)
    return trimesh.load_mesh(str(f))


MH, MF = {k: mesh(s, k) for k, s in head.items()}, {k: mesh(s, k) for k, s in fixed.items()}
mesh(TO_MODEL * Pos(0, DISP_Y, 0) * DM.keepouts()["digit block"], "disp")


def hits(up):
    M, out = trimesh.transformations.rotation_matrix(math.radians(-up), [1, 0, 0], [0, PIV_Y, AZ]), []
    for k, m0 in MH.items():
        m = m0.copy(); m.apply_transform(M)
        for f, b in MF.items():
            if np.all(m.bounds[0] < b.bounds[1]) and np.all(b.bounds[0] < m.bounds[1]):
                r = trimesh.boolean.intersection([m, b], engine="manifold")
                if not r.is_empty and abs(r.volume) > 1:
                    out.append(f"{k} on {f}")
    return out


if hits(0):
    fails.append(f"collides when level: {hits(0)}")
lim = []
for s in (-1, 1):
    a = 0
    while abs(a) < 90 and not hits(a + 5 * s):
        a += 5 * s
    lim.append(a)
print(f"  tilts {-lim[0]} down to {lim[1]} up")
if lim[0] > -30 or lim[1] < 90:
    fails.append("tilt range too small")
FILL = 0.7                                   # thin walls print nearly solid
fm = [(s.volume * RHO * FILL, s.center(CenterOf.MASS)) for s in (body_m, back_m, neck_m)]
fm = [(g, [c.X, c.Y, c.Z]) for g, c in fm] + [(100.0, [0, BOT + H / 2, AZ])]   # electronics, ASSUMED
(MOCK / "balance.json").write_text(json.dumps(dict(bot=BOT, az=AZ, tilt=lim, fixed=fm)))
print(f"  printed about {sum(g for g, _ in fm) - 100:.0f} g, whole fan about {sum(g for g, _ in fm) + P['mass_all']:.0f} g")

export_step(Compound(children=[body_m, back_m, neck_m]), str(OUT / "body_set.step"))
kids = dict(head, **fixed, pcb=TO_MODEL * pcb)
for k, s in kids.items():
    s.label = k
export_step(Compound(children=list(kids.values())), str(OUT / "ASSEMBLY_wacky.step"))
finish(fails)
