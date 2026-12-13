"""Tilt joint coupon: the new body's fork and a stand-in for the pod's keel.

Proves the M4 insert, the fork fit and whether the thumb knob holds the head.
Both print in the real parts' orientation (fork upright, keel with its bore
horizontal and its friction faces vertical). Use with knob_PRINT.stl and one
M4 x 30 hex bolt. The arm has a hole LOAD_R from the axis to hang a weight.

    .venv/Scripts/python.exe wacky/tilt_coupon.py
"""
from build123d import *

from wcommon import *        # noqa: F403

# ---------------------------------------------------------------- PARAMETERS
GABLE_FLAT, GABLE_PEAK = 2.0, 12.0           # as shoe.py
BELOW = 36.0                                 # axis to the base plate's top
BASE = (60.0, 70.0, 4.0)
LOAD_R = 60.0
# ---------------------------------------------------------------------------
# Frame: bolt along X, up = +Z, axis at z = 0.
ax0 = KEEL_W / 2 + FORK_GAP
ax1, bx0 = ax0 + ARM_A_T, -(ax0 + ARM_B_T)
bridge = -(KEEL_R + BRIDGE_CLEAR)


def cx(d, x0, x1, y=0.0):
    return Pos((x0 + x1) / 2, y, 0) * Rot(Y=90) * Cylinder(d / 2, abs(x1 - x0))


def arm(x0, x1):
    s = make_face(Polyline((-STEM_HALF, bridge - 1), (-STEM_HALF, GABLE_FLAT), (0, GABLE_PEAK),
                           (STEM_HALF, GABLE_FLAT), (STEM_HALF, bridge - 1), close=True))
    return Pos(x0, 0, 0) * extrude(Plane.YZ * s, amount=x1 - x0)


fork = arm(ax0, ax1) + arm(bx0, -ax0)
fork += Pos((bx0 + ax1) / 2, 0, (bridge - BELOW) / 2) * Box(ax1 - bx0, 2 * STEM_HALF, bridge + BELOW)
fork += Pos(0, 0, -BELOW - BASE[2] / 2) * Box(*BASE)
fork -= cx(BOLT_CLEAR_D, -ax0 - ARM_B_NECK - 0.5, ax1 + 1)
fork -= cx(INSERT_HOLE_D, bx0 - 1, -ax0 - ARM_B_NECK)
fork -= Pos(ax0 - RELIEF_W / 2, 0, (bridge + 1 - RELIEF_L) / 2) * Box(RELIEF_W, 60, RELIEF_L + bridge + 1)

# keel stand-in: lies along Y, boss an octagon so it needs no supports
boss = RegularPolygon(KEEL_R / math.cos(math.pi / 8), 8, rotation=22.5)
prof = boss + Pos(LOAD_R / 2 + 4, 0) * Rectangle(LOAD_R + 8, 2 * KEEL_R)
keel = extrude(Plane.YZ * prof, amount=KEEL_W / 2, both=True)
keel -= cx(BOLT_CLEAR_D, -KEEL_W, KEEL_W) + cx(6.0, -KEEL_W, KEEL_W, y=LOAD_R)

fails = []
for n, s in (("tilt_coupon_fork_v2", fork), ("tilt_coupon_keel", keel)):
    if len(s.solids()) != 1:
        fails.append(f"{n}: {len(s.solids())} solids")
    s = s.solids()[0]
    export_step(s, str(OUT / f"{n}.step"))
    export_print(s, OUT / f"{n}_PRINT.stl")
    lines, pf = print_check(OUT / f"{n}_PRINT.stl",
                            allow=[("bolt, insert and weight hole roofs", 0, 40, 6.5)])
    print(n, f"about {s.volume * RHO * PRINT_FILL:.0f} g")
    for ln in lines:
        print("  " + ln)
    fails += pf
swing = []
for a in range(0, 181, 5):                   # 0 = arm level forward, 90 = up
    v, t = clash(fork, keel.rotate(Axis.X, a))
    if v > 1 and t > 0.01:
        swing.append(a)
print("  arm hits the fork at:", swing or "nowhere, level to level")
if any(15 <= a <= 165 for a in swing):
    fails.append("keel cannot swing")
hole = vol(cx(INSERT_HOLE_D - 0.2, bx0 + 0.05, bx0 + INSERT_HOLE_DEPTH - 0.1).intersect(fork))
if hole > 0.01:
    fails.append("insert hole blocked")
tip = ax1 + 4.0 - 30.0                       # knob floor 4, M4 x 30
print(f"  thread in the insert {bx0 + INSERT_L - tip:.1f} mm")
fails += [] if bx0 + INSERT_L - tip >= 5 and tip > bx0 else ["bolt length"]
# knob arm as a cantilever, closing both gaps on its own (worst case)
E_PLA, gap = 3000.0, 2 * FORK_GAP
for label, L in (("before", -bridge), ("now", RELIEF_L)):
    f = 3 * E_PLA * (2 * STEM_HALF * ARM_A_T ** 3 / 12) * gap / L ** 3
    e = 150 * ARM_A_T * gap / L ** 2
    print(f"  closing the fork, {label}: {f:.0f} N lost, {e:.2f}% strain at the arm's root")
fails += [] if f < 60 and e < 0.5 else ["knob arm still too stiff"]
finish(fails)
