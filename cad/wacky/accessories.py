"""Wacky accessories without magnets.

  INTAKE  the creative guard and a bellmouth in one part, held by the fan's own
          four M4 screws. The bell's lip flares at 45 deg on the outside, so it
          prints guard face down with no supports.
  VANES   the creative vane cassette, its magnet pockets filled and an M3
          screw through each lug into a heat-set insert in the pod's rim.

Starts from the STEPs in out/creative/ (read-only). Run before pod.py.

    .venv/Scripts/python.exe wacky/accessories.py
"""
import json
import math

from build123d import *

from wcommon import *        # noqa: F403

I = json.loads((CREATIVE / "head_v5_interface.json").read_text())
G = json.loads((CREATIVE / "acc_guard_interface.json").read_text())
RIM_Z, LUG_R, ANGLES = I["rim_z"], I["mag_r"], I["mag_angles"]
Z1, R_AP = G["z1"], G["aperture_r"]          # guard's upstream face; throat

# ---------------------------------------------------------------- PARAMETERS
LIP_A, LIP_B, LAND = 8.0, 12.0, 1.0          # inlet curve: wide, tall, flat lip
WALL = 1.6
M4_HEAD_R = 4.0                              # room round each fan screw's head
# ---------------------------------------------------------------------------
fails = []


def spots():
    for a in ANGLES:
        yield LUG_R * math.cos(math.radians(a)), LUG_R * math.sin(math.radians(a))


# ------------------------------------------------------------------ intake
guard = import_step(str(CREATIVE / "acc_guard.step")).solids()[0]
guard -= Pos(0, 0, Z1 - 10) * Box(200, 200, 20)      # magnet bosses off
# profile in (r, u), u = distance upstream of the guard face
curve = [(R_AP + LIP_A - LIP_A * math.cos(t), LIP_B * math.sin(t))
         for t in (math.pi / 2 * i / 24 for i in range(25))]
r_lip, r_wall = R_AP + LIP_A + LAND, R_AP + WALL
prof = [(R_AP, -G["lead_in"] - 0.2)] + curve + [
    (r_lip, LIP_B), (r_lip, LIP_B - 0.8), (r_wall, LIP_B - 0.8 - (r_lip - r_wall)),
    (r_wall, 0), (R_AP + G["lead_in"] + 0.6, 0), (R_AP + G["lead_in"] + 0.6, -G["lead_in"] - 0.2)]
bell = revolve(Plane.XZ * make_face(Polyline(*prof, close=True)), Axis.Z)
bell = Pos(0, 0, Z1) * Rot(X=180) * bell             # u -> -Z
intake = (guard + bell).solids()
if len(intake) != 1:
    fails.append(f"intake is {len(intake)} solids")
intake = intake[0]
export_step(intake, str(OUT / "intake.step"))
export_print(intake, OUT / "intake_PRINT.stl", (180, 0, 0))
half = I["fan_screw_pitch"] / 2
for sx in (-1, 1):
    for sy in (-1, 1):
        head = Pos(sx * half, sy * half, Z1 - 10) * Cylinder(M4_HEAD_R, 19.9)
        if vol(head.intersect(intake)) > 0.01:
            fails.append("a fan screw's head hits the bell")
        shank = Pos(sx * half, sy * half, Z1 + 2) * Cylinder(2.1, 5)
        if vol(shank.intersect(intake)) > 0.01:
            fails.append("a fan screw hole is blocked")
air = Pos(0, 0, Z1 - LIP_B / 2) * Cylinder(R_AP - 0.05, LIP_B - 0.1)
if vol(air.intersect(intake)) > 0.01:
    fails.append("something stands in the inlet")

# ------------------------------------------------------------------- vanes
vanes = import_step(str(CREATIVE / "acc_vanes.step")).solids()[0]
for x, y in spots():
    vanes += Pos(x, y, RIM_Z + 2.0) * Cylinder(I["pocket_d"] / 2 + 0.2, 4.0)
for x, y in spots():
    vanes -= Pos(x, y, RIM_Z) * Cylinder(LUG_SCREW_D / 2, 40)
    vanes -= Pos(x, y, RIM_Z + LUG_SEAT + 20) * Cylinder(LUG_HEAD_D / 2, 40)
vs = vanes.solids()
if len(vs) != 1:
    fails.append(f"vanes are {len(vs)} solids")
vanes = vs[0]
export_step(vanes, str(OUT / "vanes_screw.step"))
export_print(vanes, OUT / "vanes_screw_PRINT.stl", (180, 0, 0))
for x, y in spots():
    seat = Pos(x, y, RIM_Z + LUG_SEAT / 2) * (Cylinder(LUG_HEAD_D / 2, LUG_SEAT - 0.1)
                                             - Cylinder(LUG_SCREW_D / 2 + 0.01, LUG_SEAT))
    if vol(seat.intersect(vanes)) < 0.98 * vol(seat):
        fails.append("screw seat is not solid")
    path = Pos(x, y, RIM_Z + LUG_SEAT + 15) * Cylinder(LUG_HEAD_D / 2 - 0.1, 29.8)
    if vol(path.intersect(vanes)) > 0.01:
        fails.append("no straight path for the screw and key")
# the collar wall must survive the screw-head clearance
thin = I["duct_od"] / 2 - (LUG_R - LUG_HEAD_D / 2)
print(f"  screw head clearance cuts {max(thin, 0):.2f} mm into the 2 mm collar")
if thin > 0.5:
    fails.append("screw head cuts the collar")

for n, s, allow in (
        ("intake", intake, []),
        ("vanes_screw", vanes, [("hub ceiling, as printed before", 24.9, 25.1, 26.0),
                                ("screw seat", 0, 40, LUG_HEAD_D + 0.5)])):
    back = import_step(str(OUT / f"{n}.step")).solids()
    if len(back) != 1 or abs(back[0].volume - s.volume) > 1:
        fails.append(f"{n}: STEP round trip")
    print(f"{n}: about {s.volume * RHO * PRINT_FILL:.0f} g at half fill,"
          f" {s.volume * RHO:.0f} g solid")
    lines, pf = print_check(OUT / f"{n}_PRINT.stl", allow=allow)
    for ln in lines:
        print("  " + ln)
    fails += pf
finish(fails)
