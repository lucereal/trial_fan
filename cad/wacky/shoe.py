"""Wacky branch: the shoe -- the tilt fork and the quick-release plug -- and its knob.

The shoe is the only part that never changes. The pod sits in its fork, the
fork sits on an octagonal plug, and the plug goes into whichever dock is
nearest. Eight flats, so the pod can face eight ways in any dock.

  THE FORK   Two arms straddle the pod's keel. An M4 x 30 hex bolt, epoxied
             into the knob, passes through the +X arm and the keel into a heat-set
             insert in the -X arm. Tightening squeezes the arms onto the keel's
             faces: friction tilt, set by thumb. The bolt does not turn when the
             pod tilts, so tilting can never wind it in or out.

             The insert is pressed in from the outside face of the -X arm and
             the bolt pulls it INTO the arm, toward the neck, never out.

  THE PLUG   20 mm across flats, 25 long, a ring groove 3 to 8 mm below the
             shoulder. joints.py owns its shape; the docks cut their sockets
             from the same numbers.

  PRINTING   Every face that matters is a plane normal to Z, so the shoe lies
             flat on its -Z face and prints in one piece with no supports. The
             arm tops are 45 deg gables, not round, for that reason.

    .venv/Scripts/python.exe wacky/shoe.py
"""
import json
import math

from build123d import *

from wcommon import *        # noqa: F403
import joints                # noqa: E402

PI = json.loads((OUT / "pod_interface.json").read_text())
PIV_Z = PI["piv_z"]

# ---------------------------------------------------------------- PARAMETERS
GABLE_FLAT = 2.0             # arm sides run this far above the axis
GABLE_PEAK = 12.0            # then 45 deg to a ridge this far above it
CABLE_SLOT_W = 3.5           # fan lead clip, cut into the +X face of the stem
CABLE_SLOT_D = 6.0
CABLE_SLOT_Y = -104.0
# knob, after parts/tilt_knob.py
KNOB_D = 36.0                # the fan's edge swings 20.0 from the axis
SCALLOPS = 6
SCALLOP_D = 14.0
SCALLOP_R = 22.0             # scallop centres: bites 3 mm
EDGE_CHAMFER = 1.0
FLOOR = 4.0 - WASHER_T       # under the bolt head; with the washer, 4.0 as before
HEX_AF, HEX_H, HEX_CLEAR = 7.0, 2.8, 0.15
KNOB_H = 18.0                # tall enough for fingertips
MIN_THREAD = 5.0
# ---------------------------------------------------------------------------

KEEL_X = KEEL_W / 2
A_X0, A_X1 = KEEL_X + FORK_GAP, KEEL_X + FORK_GAP + ARM_A_T
B_X1, B_X0 = -(KEEL_X + FORK_GAP), -(KEEL_X + FORK_GAP + ARM_B_T)
BRIDGE_Y = PIV_Y - KEEL_R - BRIDGE_CLEAR
SHOULDER_Y = PIV_Y - STEM_L
Z0, Z1 = PIV_Z - STEM_HALF, PIV_Z + STEM_HALF
INSERT_X1 = B_X0 + INSERT_L               # insert inner end, pressed flush
assert abs(2 * STEM_HALF - PLUG_AF) < 1e-9, "shoe will not lie flat on the bed"
assert BRIDGE_Y > SHOULDER_Y + 5, "no stem left between bridge and shoulder"
assert ARM_B_T >= ARM_B_NECK + INSERT_HOLE_DEPTH, "insert arm too thin"

# The plug, moved from the dock frame (axis +Z, shoulder at 0) into the model:
# dock z -> model +Y, dock y -> model -Z. Then down to the shoulder.
TO_MODEL = Pos(0, SHOULDER_Y, PIV_Z) * Rot(X=-90)


def cyl_x(d, x0, x1, y=PIV_Y, z=PIV_Z):
    return Pos((x0 + x1) / 2, y, z) * Rot(Y=90) * Cylinder(d / 2, abs(x1 - x0))


def arm(x0, x1):
    pts = [(BRIDGE_Y, Z0), (PIV_Y + GABLE_FLAT, Z0),
           (PIV_Y + GABLE_PEAK, PIV_Z), (PIV_Y + GABLE_FLAT, Z1),
           (BRIDGE_Y, Z1)]
    a = extrude(Plane.YZ * make_face(Polyline(*pts, close=True)),
                amount=x1 - x0)
    return Pos(x0, 0, 0) * a


def build():
    shoe = (Pos((B_X0 + A_X1) / 2, (SHOULDER_Y + BRIDGE_Y) / 2, PIV_Z)
            * Box(A_X1 - B_X0, BRIDGE_Y - SHOULDER_Y, 2 * STEM_HALF))
    shoe += arm(A_X0, A_X1) + arm(B_X0, B_X1)
    shoe += TO_MODEL * joints.make_plug()
    shoe -= cyl_x(BOLT_CLEAR_D, A_X0 - 1, A_X1 + 1)           # knob arm
    shoe -= cyl_x(BOLT_CLEAR_D, B_X1 - ARM_B_NECK - 0.5, B_X1 + 1)  # neck
    shoe -= cyl_x(INSERT_HOLE_D, B_X0 - 1, B_X1 - ARM_B_NECK)  # insert
    shoe -= (Pos(A_X1 - CABLE_SLOT_D / 2 + 0.5, CABLE_SLOT_Y, PIV_Z)
             * Box(CABLE_SLOT_D + 1, CABLE_SLOT_W, 2 * STEM_HALF + 2))
    return shoe


def build_knob():
    """parts/tilt_knob.py's knob, floor and height set for this bolt stack.
    Built along +Z with the bearing face at z = 0, pocket opening up."""
    k = Cylinder(KNOB_D / 2, KNOB_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for i in range(SCALLOPS):
        a = 2 * math.pi * i / SCALLOPS
        k -= (Pos(SCALLOP_R * math.cos(a), SCALLOP_R * math.sin(a), KNOB_H / 2)
              * Cylinder(SCALLOP_D / 2, KNOB_H + 2))
    k = chamfer(k.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[-1],
                length=EDGE_CHAMFER)
    hexagon = RegularPolygon(radius=(HEX_AF / 2 + HEX_CLEAR) / math.cos(math.pi / 6),
                             side_count=6, major_radius=True)
    k -= Pos(0, 0, FLOOR) * extrude(hexagon, amount=KNOB_H)
    k -= Pos(0, 0, KNOB_H / 2) * Cylinder(BOLT_CLEAR_D / 2, KNOB_H + 2)
    return k.solids()[0]


shoe = build()
solids = shoe.solids()
shoe = solids[0] if len(solids) == 1 else shoe
knob = build_knob()
knob_placed = Pos(A_X1 + WASHER_T, PIV_Y, PIV_Z) * Rot(Y=90) * knob

export_step(shoe, str(OUT / "shoe.step"))
export_stl(shoe, str(OUT / "shoe.stl"))
export_print(shoe, OUT / "shoe_PRINT.stl")            # -Z face down, as modelled
export_step(knob, str(OUT / "knob.step"))
export_stl(knob, str(OUT / "knob_PRINT.stl"))         # grip down, pocket up
export_step(knob_placed, str(OUT / "knob_placed.step"))

vs, vk = vol(shoe), vol(knob)
bb = shoe.bounding_box()
print("shoe")
print(f"  {vs:,.0f} mm^3, about {vs * RHO * PRINT_FILL:.0f} g printed;"
      f" knob {vk * RHO * 0.6:.0f} g")
print(f"  bbox {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}"
      f"   y {bb.min.Y:.1f}..{bb.max.Y:.1f}")
print(f"  fork arms x {B_X0:.2f}..{B_X1:.2f} (insert) and {A_X0:.2f}..{A_X1:.2f}"
      f" (knob), {FORK_GAP:.2f} mm a side on the {KEEL_W:.0f} mm keel")
print(f"  shoulder at y = {SHOULDER_Y:.1f}, {STEM_L:.0f} mm under the tilt axis")

print("\nchecks")
fails = []
print(f"  one connected solid: {len(solids)} -> "
      f"{'ok' if len(solids) == 1 else 'DISCONNECTED'}")
if len(solids) != 1:
    fails.append(f"{len(solids)} disconnected solids")

# the keel sits in the fork with room on every side
pod = import_step(str(OUT / "pod.step"))
v, t = clash(pod, shoe)
print(f"  vs the pod at 0 deg: {v:.2f} mm^3 -> "
      f"{'clear' if not (v > 1 and t > 0.01) else 'COLLIDES'}")
if v > 1 and t > 0.01:
    fails.append("shoe collides with the pod")
v, t = clash(pod, knob_placed)
if v > 1 and t > 0.01:
    fails.append("knob collides with the pod")

# the bolt path is open end to end, and the insert hole is a blind 5.2
for label, d, x0, x1 in (("knob arm", BOLT_CLEAR_D - 0.2, A_X0, A_X1),
                         ("neck", BOLT_CLEAR_D - 0.2, B_X1 - ARM_B_NECK, B_X1),
                         ("insert", INSERT_HOLE_D - 0.2, B_X0, B_X1 - ARM_B_NECK)):
    if vol(cyl_x(d, x0 + 0.05, x1 - 0.05).intersect(shoe)) > 0.01:
        fails.append(f"bolt path blocked in the {label}")
# the neck is narrower than the insert, so the insert has a shoulder to bear on
ledge = cyl_x(INSERT_HOLE_D + 0.0, B_X1 - ARM_B_NECK, B_X1 - ARM_B_NECK + 0.5)
ledge_v = vol(ledge.intersect(shoe))
print(f"  insert: {INSERT_HOLE_D} hole, {INSERT_HOLE_DEPTH:.0f} deep from the -X"
      f" face, ending on a {ARM_B_NECK:.0f} mm M4 neck ({ledge_v:.1f} mm^3 of"
      f" shoulder) -> {'ok' if ledge_v > 0.5 else 'NO SHOULDER'}")
if ledge_v <= 0.5:
    fails.append("insert hole has no shoulder at its inner end")

# bolt stack, for common bolt lengths
face = A_X1 + WASHER_T + FLOOR
print(f"\n  bolt: hex head M4, knob floor {FLOOR:.0f} mm; thread in the insert"
      f" (loose / clamped)")
pick = None
for L in (20, 30):
    tip = face - L
    eng = INSERT_X1 - tip
    eng_c = eng + 2 * FORK_GAP
    ok = eng >= MIN_THREAD and tip - 2 * FORK_GAP >= B_X0
    print(f"    M4 x {L}: {max(eng, 0):4.1f} / {max(eng_c, 0):4.1f} mm  "
          f"{'ok' if ok else ('too short' if eng < MIN_THREAD else 'pokes out')}")
    if ok and pick is None:
        pick = L
if pick != 30:
    fails.append("the M4 x 30 does not fit this bolt stack")

# printability
print()
lines, pf = print_check(OUT / "shoe_PRINT.stl")
for ln in lines:
    print(f"  {ln}")
fails += pf
lines, pf = print_check(OUT / "knob_PRINT.stl")
fails += pf

(OUT / "shoe_interface.json").write_text(json.dumps(dict(
    shoulder_y=SHOULDER_Y, piv_z=PIV_Z, shoe_g=vs * RHO * PRINT_FILL,
    shoe_com=list(shoe.center(CenterOf.MASS)), knob_g=vk * RHO * 0.6,
    knob_x0=A_X1 + WASHER_T, knob_x1=A_X1 + WASHER_T + KNOB_H, knob_d=KNOB_D), indent=2))

finish(fails, "  shoe_PRINT.stl lies on its side as exported; knob_PRINT.stl"
              " grip down.\n  Heat-set the insert from the flat -X face."
              " Epoxy an M4 x 30 hex bolt into the knob.")
