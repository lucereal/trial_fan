"""Wacky branch: the docks -- the cheap part you print once per place.

Both share joints.py's receiver: an octagonal socket with a latch beam in its
front wall. Drawn in the dock frame: socket axis +Z, top face at z = 0, front
(the latch) at +Y.

  SADDLE   Pole, wall, shelf edge, or any camera clamp.
           - A 120 deg V down the back seats poles from 20 to ~85 mm.
           - A strap tunnel runs side to side behind the socket: a 25 mm
             velcro strap or two zip ties go round the pole through it.
           - Two counterbored holes for wood screws through to the V faces.
           - A 1/4"-20 hex nut slides in from the +X side under the socket.
             The stud comes up from the bottom face, so the load pulls the nut
             DOWN onto a 3 mm floor, never out of its slot.

  FOOT     The desk. The same receiver on a ring foot wide enough that the
           pod can point straight up without tipping. The stability check is in
           build_wacky.py, where the whole assembly's mass is known.

    .venv/Scripts/python.exe wacky/dock.py
    DOCK_OVERRIDES='{"FOOT_R":100}'  to sweep without editing
"""
import json
import math
import os

from build123d import *

from wcommon import *        # noqa: F403
import joints                # noqa: E402

# ---------------------------------------------------------------- PARAMETERS
SADDLE_HALF_W = 22.0         # along X
V_ANGLE = 120.0              # included angle of the pole V
V_BACK_WALL = 2.0            # socket back to the strap tunnel
TUNNEL_D = 3.5               # strap tunnel, along Y
TUNNEL_H = 26.0              # along Z: a 25 mm strap
TUNNEL_TO_V = 2.0            # tunnel to the V's apex
BELOW_SOCKET = 2.0           # socket floor to the stud clearance
STUD_ROOM = 7.0              # stud above the nut
NUT_AF = 11.11               # 1/4"-20 hex nut, 7/16" across flats
NUT_T = 5.56
NUT_CLEAR = 0.15             # per side, flats
NUT_T_CLEAR = 0.45
NUT_FLOOR = 3.0              # under the nut: what the stud pulls it onto
STUD_D = 6.8                 # 1/4" clearance
SCREW_D = 4.5                # wood screw through
SCREW_CB_D = 9.0             # head counterbore, from the front face
SCREW_LEFT = 5.0             # wall left under the head
SCREWS = [(16.0, -6.0), (-16.0, -37.0)]    # (x, z)
# foot
FOOT_R = 95.0                # ring's outer corner radius (octagon)
FOOT_RING_W = 8.0
FOOT_T = 4.0
FOOT_SPOKES = 8
FOOT_SPOKE_W = 8.0
FOOT_HUB_R = 22.0
FOOT_FLOOR = 2.0             # socket floor to the foot plate
# ---------------------------------------------------------------------------
globals().update(json.loads(os.environ.get("DOCK_OVERRIDES", "{}")))

SH = joints.socket_half()
FRONT = joints.front_y()
DEPTH = joints.socket_depth()
TUNNEL_Y1 = -SH - V_BACK_WALL
TUNNEL_Y0 = TUNNEL_Y1 - TUNNEL_D
APEX_Y = TUNNEL_Y0 - TUNNEL_TO_V
HALF_V = math.radians(V_ANGLE / 2)
BACK_Y = APEX_Y - SADDLE_HALF_W / math.tan(HALF_V)
NUT_H = NUT_T + NUT_T_CLEAR
H = DEPTH + BELOW_SOCKET + STUD_ROOM + NUT_H + NUT_FLOOR
NUT_Z0 = -H + NUT_FLOOR
TUNNEL_ZC = -(DEPTH) / 2 - 4.0


def receiver_block(half_w, y0, z0):
    """A box from (x -half_w..half_w, y y0..FRONT, z z0..0) with the socket in."""
    b = Pos(0, (y0 + FRONT) / 2, z0 / 2) * Box(2 * half_w, FRONT - y0, -z0)
    b -= joints.receiver_cuts()
    b += joints.receiver_adds()
    return b


def build_saddle():
    d = receiver_block(SADDLE_HALF_W, BACK_Y, -H)
    # the V, a prism down the back, the full height
    far = SADDLE_HALF_W + 5
    drop = far / math.tan(HALF_V)
    v = make_face(Polyline((0, APEX_Y), (far, APEX_Y - drop), (far, BACK_Y - 5),
                           (-far, BACK_Y - 5), (-far, APEX_Y - drop), close=True))
    d -= Pos(0, 0, -H - 1) * extrude(v, amount=H + 2)
    # strap tunnel, side to side
    d -= (Pos(0, (TUNNEL_Y0 + TUNNEL_Y1) / 2, TUNNEL_ZC)
          * Box(2 * SADDLE_HALF_W + 2, TUNNEL_D, TUNNEL_H))
    # nut: a slot from +X, flats on +-Y so it cannot turn
    nut_w = NUT_AF + 2 * NUT_CLEAR
    d -= (Pos(SADDLE_HALF_W / 2 + 1, 0, NUT_Z0 + NUT_H / 2)
          * Box(SADDLE_HALF_W + 2, nut_w, NUT_H))
    hexagon = RegularPolygon(radius=(nut_w / 2) / math.cos(math.pi / 6),
                             side_count=6, major_radius=True)
    d -= Pos(0, 0, NUT_Z0) * extrude(hexagon, amount=NUT_H)
    # stud: up through the floor, through the nut, into the room above it
    d -= (Pos(0, 0, -H + (NUT_FLOOR + NUT_H + STUD_ROOM) / 2 - 0.5)
          * Cylinder(STUD_D / 2, NUT_FLOOR + NUT_H + STUD_ROOM + 1))
    # wood screws, from the front face back to the V
    for x, z in SCREWS:
        yv = APEX_Y - abs(x) / math.tan(HALF_V)       # the V face behind it
        y_cb = yv + SCREW_LEFT
        d -= (Pos(x, (y_cb + FRONT + 1) / 2, z) * Rot(X=90)
              * Cylinder(SCREW_CB_D / 2, FRONT + 1 - y_cb))
        d -= (Pos(x, (yv - 1 + y_cb + 0.1) / 2, z) * Rot(X=90)
              * Cylinder(SCREW_D / 2, y_cb + 0.1 - yv + 1))
    return d


def build_foot():
    half = FRONT
    top_z = -(DEPTH + FOOT_FLOOR)
    f = receiver_block(half, -half, top_z)
    plate_z = top_z - FOOT_T / 2
    f += Pos(0, 0, plate_z) * Cylinder(FOOT_HUB_R, FOOT_T)
    ring_o = octagon_face(2 * FOOT_R * math.cos(math.pi / 8))
    ring_i = octagon_face(2 * (FOOT_R * math.cos(math.pi / 8) - FOOT_RING_W))
    f += Pos(0, 0, plate_z - FOOT_T / 2) * extrude(ring_o - ring_i, amount=FOOT_T)
    inner = FOOT_R * math.cos(math.pi / 8) - FOOT_RING_W / 2
    for i in range(FOOT_SPOKES):
        a = 360.0 / FOOT_SPOKES * i
        f += (Rot(Z=a) * Pos((FOOT_HUB_R + inner) / 2 - 2, 0, plate_z)
              * Box(inner - FOOT_HUB_R + 6, FOOT_SPOKE_W, FOOT_T))
    return f


def report(name, part, allow=()):
    s = part.solids()
    part = s[0] if len(s) == 1 else part
    export_step(part, str(OUT / f"{name}.step"))
    export_print(part, OUT / f"{name}_PRINT.stl")        # bottom down, as drawn
    v = vol(part)
    bb = part.bounding_box()
    print(f"{name}")
    print(f"  {v:,.0f} mm^3, about {v * RHO * PRINT_FILL:.0f} g printed;"
          f" {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}")
    fails = []
    if len(s) != 1:
        fails.append(f"{name}: {len(s)} disconnected solids")
    probe = joints.socket_probe()
    left = (vol(probe.intersect(part))
            - vol(probe.intersect(joints.receiver_adds())))
    print(f"  socket clear for the plug, tooth aside: {left:.2f} mm^3 in the way"
          f" -> {'ok' if left < 0.05 else 'OBSTRUCTED'}")
    if left >= 0.05:
        fails.append(f"{name}: socket obstructed")
    lines, pf = print_check(OUT / f"{name}_PRINT.stl", allow=allow)
    for ln in lines:
        print(f"  {ln}")
    return part, v * RHO * PRINT_FILL, fails + pf


fails = []
print("receiver")
dfl, strain, lever, proj = joints.latch_numbers()
print(f"  socket {joints.PLUG_AF + 2 * SOCKET_CLEAR:.2f} AF x {DEPTH:.1f} deep,"
      f" {SOCKET_CLEAR:.2f} a side")
print(f"  latch: tooth stands {proj:.2f} into the socket, overlaps the plug"
      f" flat {joints.TOOTH_ENGAGE:.2f}; beam {joints.WALL:.0f} x"
      f" {joints.BEAM_W:.0f}, tooth {lever:.1f} mm from its root")
print(f"  bending to let the plug past: {dfl:.2f} mm -> {strain * 100:.2f}%"
      f" strain at the root  -> {'ok' if strain < 0.02 else 'WILL CRACK'}")
if strain >= 0.02:
    fails.append(f"latch strain {strain * 100:.1f}% (PLA yields near 2-3%)")

# the tooth's hold must land inside the groove and seat before the shoulder
plug = joints.make_plug()
tooth_v = vol(joints.receiver_adds().intersect(plug))
print(f"  plug seated: tooth inside the plug {tooth_v:.2f} mm^3 ->"
      f" {'in the groove' if tooth_v < 0.01 else 'CLASHES'}")
if tooth_v >= 0.01:
    fails.append("latch tooth clashes with a seated plug")
print()

saddle, saddle_g, f1 = report("dock_saddle", build_saddle(), allow=[
    ("nut slot roof", NUT_FLOOR + NUT_H, NUT_FLOOR + NUT_H, NUT_AF + 2 * NUT_CLEAR),
    ("screw counterbore roof", 0, H, SCREW_CB_D)])
fails += f1
# the nut has solid plastic under it, all round the stud
ann = (Pos(0, 0, NUT_Z0 - NUT_FLOOR / 2)
       * (Cylinder(NUT_AF / 2, NUT_FLOOR) - Cylinder(STUD_D / 2 + 0.1, NUT_FLOOR)))
fill = vol(ann.intersect(saddle)) / vol(ann)
print(f"  under the nut: {NUT_FLOOR:.0f} mm floor, {fill * 100:.0f}% solid -> "
      f"{'ok' if fill > 0.99 else 'NUT PULLS THROUGH'}")
if fill <= 0.99:
    fails.append("nut has no floor under it")
# and the nut cannot come out of the bottom or turn: its pocket is the slot
gap_to_socket = -DEPTH - (NUT_Z0 + NUT_H)
print(f"  nut to socket floor: {gap_to_socket:.1f} mm ({STUD_ROOM:.0f} of stud"
      f" room + {BELOW_SOCKET:.0f} of wall)")
# A pole of radius R touches each V face R / tan(half angle) from the apex.
# The face is half_w / sin(half angle) long, so the biggest pole that still
# lands on both faces has diameter 2 * half_w / cos(half angle).
d_max = 2 * SADDLE_HALF_W / math.cos(HALF_V)
print(f"  pole V: {V_ANGLE:.0f} deg, {APEX_Y - BACK_Y:.1f} deep;"
      f" any pole up to {d_max:.0f} mm diameter sits on both faces")
if d_max < 60:
    fails.append(f"V only takes poles up to {d_max:.0f} mm")
print()

foot, foot_g, f2 = report("dock_foot", build_foot())
fails += f2
fb = foot.bounding_box()

(OUT / "dock_interface.json").write_text(json.dumps(dict(
    saddle_g=saddle_g, saddle_com=list(saddle.center(CenterOf.MASS)),
    foot_g=foot_g, foot_com=list(foot.center(CenterOf.MASS)),
    foot_bottom_z=fb.min.Z, foot_r=FOOT_R,
    foot_inradius=FOOT_R * math.cos(math.pi / 8), saddle_h=H), indent=2))

finish(fails, "  both print as exported, bottom down, socket up. No supports.\n"
              "  Slide a 1/4\"-20 nut into the saddle's side slot before use.")
