"""Wacky branch: the quick-release fit coupon. Print this before anything else.

One plug stub, printed lying on a flat exactly as the shoe prints, and three
small receivers at 0.15 / 0.25 / 0.35 mm a side, printed socket up exactly as
the docks print. Each receiver has its real latch.

The receivers are marked on the top face with 1, 2 or 3 dimples: 1 is the
tightest. Report which one goes in cleanly, clicks, does not rock, and lets go
when the tab is pulled; that number goes into SOCKET_CLEAR in wcommon.py.

    .venv/Scripts/python.exe wacky/dock_coupon.py
"""
from build123d import *

from wcommon import *        # noqa: F403
import joints                # noqa: E402

CLEARS = (0.15, 0.25, 0.35)
SIDE_WALL = 3.0
FLOOR = 2.0
DIMPLE_D = 2.0

fails = []
print("coupon: quick release")
for i, c in enumerate(CLEARS, 1):
    sh = joints.socket_half(c)
    fy = joints.front_y(c)
    y0 = -(sh + SIDE_WALL)
    z0 = -(joints.socket_depth() + FLOOR)
    hw = sh + SIDE_WALL
    r = Pos(0, (y0 + fy) / 2, z0 / 2) * Box(2 * hw, fy - y0, -z0)
    r -= joints.receiver_cuts(c)
    r += joints.receiver_adds(c)
    for k in range(i):                       # 1, 2 or 3 dimples, back corner
        r -= Pos(-hw + 2.5 + 3.0 * k, y0 + 1.6, -0.5) * Cylinder(DIMPLE_D / 2, 1.2)
    s = r.solids()
    if len(s) != 1:
        fails.append(f"receiver {i} in {len(s)} pieces")
    name = f"coupon_receiver_{i}_{c:.2f}".replace(".", "p")
    export_print(s[0], OUT / f"{name}_PRINT.stl")
    lines, pf = print_check(OUT / f"{name}_PRINT.stl")
    fails += pf
    d, strain, _l, proj = joints.latch_numbers(c)
    print(f"  {i} dimple(s): {c:.2f} a side, socket {joints.PLUG_AF + 2 * c:.2f} AF,"
          f" tooth {proj:.2f} proud, {strain * 100:.2f}% strain -> {name}_PRINT.stl")

# the plug stub: the shoe's plug and a slab of shoulder, lying on a flat
stub = joints.make_plug()
stub += Pos(0, 0, 4) * Box(28, PLUG_AF, 8)
s = stub.solids()
if len(s) != 1:
    fails.append("plug stub in pieces")
export_print(s[0], OUT / "coupon_plug_PRINT.stl", rot=(90, 0, 0))
lines, pf = print_check(OUT / "coupon_plug_PRINT.stl")
fails += pf
print(f"  plug stub: {PLUG_AF:.0f} AF x {PLUG_L:.0f}, groove {GROOVE_Y0:.0f}..{GROOVE_Y1:.0f}"
      f" below the shoulder, printed on a flat like the shoe -> coupon_plug_PRINT.stl")
for ln in lines:
    print(f"  {ln}")

finish(fails, "  print all four as exported, no supports. About 15 g in total.")
