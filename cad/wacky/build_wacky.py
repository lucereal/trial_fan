"""Build the wacky branch, assemble it three ways, and check it as a whole.

    .venv/Scripts/python.exe wacky/build_wacky.py

Runs pod, shoe, dock and coupon, then:
  - sweeps the tilt with the fan and all three printed accessories fitted,
    against the shoe, knob and both docks, and reports the clear range;
  - checks the friction joint holds the worst-case gravity torque, 3x over;
  - checks the foot dock cannot tip at any tilt in any of the 8 pan positions;
  - exports ASSEMBLY_pole / _foot / _inverted.step to out/wacky/.

Reads out/creative/ read-only. Writes only out/wacky/.
"""
import json
import math
import subprocess
import sys

import numpy as np
import trimesh
from build123d import *

from wcommon import *        # noqa: F403

HERE = Path(__file__).resolve().parent
for script in ("accessories.py", "pod.py", "shoe.py", "dock.py", "dock_coupon.py"):
    print(f"=== wacky/{script} " + "=" * (50 - len(script)))
    r = subprocess.run([PY, str(HERE / script)], cwd=str(HERE),
                       capture_output=True, text=True)
    print(r.stdout.rstrip())
    if r.returncode != 0:
        print(r.stderr[-2000:])
        sys.exit(f"{script} failed")

P = json.loads((OUT / "pod_interface.json").read_text())
S = json.loads((OUT / "shoe_interface.json").read_text())
D = json.loads((OUT / "dock_interface.json").read_text())
PIV_Z, SH_Y = P["piv_z"], S["shoulder_y"]
fails = []


def bare(shape):
    sl = shape.solids()
    return sl[0] if len(sl) == 1 else Compound(children=list(sl))


# dock frame -> model: dock +Z up = model +Y, latch (+Y) downstream (+Z),
# the pole V behind the fan, socket axis under the plug.
def dock_place(shape):
    return Pos(0, SH_Y, PIV_Z) * Rot(X=-90) * Rot(Z=180) * shape


B = {
    "pod": bare(import_step(str(OUT / "pod.step"))),
    "fan": Pos(0, 0, P["fan_mid"]) * Box(120, 120, P["fan_t"]),
    "acc_vanes": bare(import_step(str(OUT / "vanes_screw.step"))),
    "acc_intake": bare(import_step(str(OUT / "intake.step"))),
    "shoe": bare(import_step(str(OUT / "shoe.step"))),
    "knob": bare(import_step(str(OUT / "knob_placed.step"))),
    "dock_saddle": bare(dock_place(import_step(str(OUT / "dock_saddle.step")))),
    "dock_foot": bare(dock_place(import_step(str(OUT / "dock_foot.step")))),
}
TILTING = ["pod", "fan", "acc_vanes", "acc_intake"]
FIXED = ["shoe", "knob", "dock_saddle", "dock_foot"]

# meshes for the sweep: build123d -> STL -> trimesh, once
M = {}
tmp = OUT / "_mesh"
tmp.mkdir(exist_ok=True)
for k, s in B.items():
    p = tmp / f"{k}.stl"
    export_stl(s, str(p), tolerance=0.05)
    M[k] = trimesh.load_mesh(str(p))


def tilt_matrix(up_deg):
    """Point the fan up_deg above level: +Z swings toward +Y about the axis."""
    return trimesh.transformations.rotation_matrix(
        math.radians(-up_deg), [1, 0, 0], [0, P["piv_y"], PIV_Z])


def overlap(a, b):
    if not (np.all(a.bounds[0] < b.bounds[1]) and np.all(b.bounds[0] < a.bounds[1])):
        return 0.0
    hit = trimesh.boolean.intersection([a, b], engine="manifold")
    return 0.0 if hit is None or hit.is_empty else abs(hit.volume)


# --------------------------------------------------------------- at rest
print("\n=== at rest, pointing level " + "=" * 34)
names = list(B)
clean = True
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        a, b = names[i], names[j]
        if {a, b} == {"dock_saddle", "dock_foot"}:
            continue                         # never fitted together
        v = overlap(M[a], M[b])
        if v > 1.0:
            clean = False
            print(f"  {a:<14} vs {b:<14} {v:8.1f} mm^3 -> COLLIDE")
            fails.append(f"{a} collides with {b} at rest")
if clean:
    print("  nothing collides")

# ------------------------------------------------------------------ sweep
print("\n=== tilt sweep, fan + all three accessories " + "=" * 18)
hits = {}
for up in range(-90, 91, 5):
    T = tilt_matrix(up)
    for a in TILTING:
        m = M[a].copy()
        m.apply_transform(T)
        for b in FIXED:
            v = overlap(m, M[b])
            if v > 1.0:
                hits.setdefault(up, []).append(f"{a} vs {b} {v:.0f} mm^3")
lo = hi = 0
while lo - 5 >= -90 and (lo - 5) not in hits:
    lo -= 5
while hi + 5 <= 90 and (hi + 5) not in hits:
    hi += 5
print(f"  clear from {lo:+d} to {hi:+d} deg (positive = pointing up)")
for up in (lo - 5, hi + 5):
    if up in hits:
        print(f"    first contact at {up:+d}: {'; '.join(hits[up])}")
if lo > -30 or hi < 90:
    fails.append(f"tilt range {lo:+d}..{hi:+d}, wanted -30..+90")

# ---------------------------------------------------------------- holding
print("\n=== does the friction joint hold it " + "=" * 26)
r_out, r_in = KEEL_R, BOLT_CLEAR_D / 2
r_eff = 2 / 3 * (r_out ** 3 - r_in ** 3) / (r_out ** 2 - r_in ** 2)
t_hold = 2 * MU * CLAMP_N * r_eff / 1000
worst = 0.0
for label, m_g, com in (("bare", P["mass_bare"], P["com_bare"]),
                        ("all accessories", P["mass_all"], P["com_all"])):
    lever = math.hypot(com[1] - P["piv_y"], com[2] - PIV_Z)
    t = m_g / 1000 * 9.81 * lever / 1000
    worst = max(worst, t)
    print(f"  {label:<16} {m_g:4.0f} g, {lever:5.1f} mm lever -> worst"
          f" {t:.3f} N*m (at the tilt where it is level with the axis)")
print(f"  clamp {CLAMP_N:.0f} N, mu {MU}, two faces at r_eff {r_eff:.1f} mm ->"
      f" {t_hold:.3f} N*m, {t_hold / worst:.1f}x the worst case ->"
      f" {'ok' if t_hold >= 3 * worst else 'WILL DROOP'}")
if t_hold < 3 * worst:
    fails.append(f"tilt hold only {t_hold / worst:.1f}x")

# -------------------------------------------------------------- foot dock
print("\n=== on the desk, foot dock " + "=" * 35)
desk_y = SH_Y + D["foot_bottom_z"]
inr = D["foot_inradius"]
fx, fy, fz = D["foot_com"]                   # dock frame -> model, as dock_place
foot_com = np.array([-fx, SH_Y + fz, PIV_Z + fy])
for label, m_g, com in (("bare", P["mass_bare"], P["com_bare"]),
                        ("all accessories", P["mass_all"], P["com_all"])):
    worst_off, worst_up, worst_ang = 0.0, 0, 90.0
    for up in range(lo, hi + 1, 5):
        c = (tilt_matrix(up) @ np.array([*com, 1.0]))[:3]
        parts = [(m_g, c), (S["shoe_g"], np.array(S["shoe_com"])),
                 (S["knob_g"], np.array([S["knob_x0"] + 4, P["piv_y"], PIV_Z])),
                 (D["foot_g"], foot_com)]
        mt = sum(g for g, _ in parts)
        cc = sum(g * p for g, p in parts) / mt
        # every pan position turns this offset about the plug axis, so the
        # radius is what matters, measured against the octagon's inradius
        off = math.hypot(cc[0], cc[2] - PIV_Z)
        h = cc[1] - desk_y
        ang = math.degrees(math.atan2(inr - off, h))
        if ang < worst_ang:
            worst_off, worst_up, worst_ang = off, up, ang
    print(f"  {label:<16} worst at {worst_up:+d} deg: mass centre {worst_off:.1f}"
          f" mm out, foot holds {inr:.1f} -> tips past {worst_ang:.1f} deg"
          f" -> {'ok' if worst_ang > 0 else 'FALLS OVER'}")
    if worst_ang <= 0:
        fails.append(f"foot dock tips over ({label}, {worst_up:+d} deg)")

# --------------------------------------------------------------- exports
def assemble(name, dock, loc=None):
    kids = []
    for k in TILTING + ["shoe", "knob", dock]:
        s = B[k].moved(loc) if loc else B[k]
        s.label = k
        kids.append(s)
    export_step(Compound(children=kids), str(OUT / f"{name}.step"))


assemble("ASSEMBLY_pole", "dock_saddle")
assemble("ASSEMBLY_foot", "dock_foot")
assemble("ASSEMBLY_inverted", "dock_saddle", Location((0, 0, 0), (0, 0, 180)))
print("\n  ASSEMBLY_pole / _foot / _inverted.step in out/wacky (model frame:"
      " +Y up, fan blows +Z)")

finish(fails)
