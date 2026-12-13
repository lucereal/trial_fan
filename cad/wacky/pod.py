"""Wacky branch: the pod -- the fan's whole enclosure, with a keel to tilt on.

The head_v5 chassis with its ears cut off and nothing to hang from but a keel.
Same squircle-lofted duct, same 2 mm rim, same four rim lugs, same four fan
screws, in the same coordinates -- so the guard, vane cassette and bellmouth
already printed for head_v5 fit this without a single dimension retyped. The
lug and screw numbers are READ from out/creative/head_v5_interface.json.

Two things are new.

  THE KEEL      A 12 mm tab under the plate with a cross bore for one M4 bolt.
                The shoe's fork squeezes it: that is the tilt joint. It reaches
                back under the fan so the bolt sits near the mass centre, and
                its downstream face is a 45 degree ramp off the flare, which is
                what lets it print rim down with nothing under it.

  THE PLATE     head_v5's plate was a square slab under a round-ish flare, and
                its four corners printed as ledges.
                Here the plate's edge leans 45 degrees from the flare's outline
                out to the square, so there is no ledge to support.

    .venv/Scripts/python.exe wacky/pod.py
"""
import json
import math

from build123d import *

from wcommon import *        # noqa: F403

IFACE = CREATIVE / "head_v5_interface.json"
if not IFACE.exists():
    raise SystemExit("run creative/head_v5.py first -- no interface file")
I = json.loads(IFACE.read_text())

# ---------------------------------------------------------------- PARAMETERS
FAN = 120.0
FAN_MASS = 183.0
PLATE_T = 6.0
FLARE_N0 = 5.0               # as head_v5: the squarest base that prints
FLARE_EASE = 1.0
FLARE_SECTIONS = 12
FLARE_POINTS = 72
PLATE_LEAN = 45.0            # the plate edge, from the flare out to the square
KEEL_ROOT_IN = 1.5           # the keel's root stops this far outside the bore
KEEL_FAN_GAP = 2.0           # keel to the fan's underside
KEEL_RAMP_BELOW_RIM = 2.85   # the 45 deg ramp starts this far short of the rim
# Printed accessories, for the balance report: (name, printed g, STEP file)
# No magnets: from accessories.py, run before this.
ACCESSORIES = [("vane cassette", 36.0, "vanes_screw.step"),
               ("guard and bellmouth", 42.0, "intake.step")]
# ---------------------------------------------------------------------------

# Everything the accessories touch comes from the head_v5 contract.
FAN_T = I["fan_t"]
FAN_Z0 = I["fan_z0"]                     # the fan's intake face
PLATE = I["plate"]
PLATE_CORNER = I["plate_corner"]
RIM_Z = I["rim_z"]
RIM_R = I["duct_od"] / 2
BORE_R = I["bore_r"]
MAG_R, MAG_ANGLES = I["mag_r"], I["mag_angles"]
POCKET_D, POCKET_DEPTH = INSERT3_HOLE_D, INSERT3_HOLE_DEPTH    # M3 inserts
LUG_D, LUG_H = I["lug_d"], I["lug_h"]
SCREW_PITCH = I["fan_screw_pitch"]
SCREW_PILOT_D, SCREW_DEPTH = I["screw_pilot_d"], I["screw_depth"]

FAN_MID = FAN_Z0 + FAN_T / 2
PLATE_Z0 = FAN_Z0 + FAN_T
PLATE_Z1 = PLATE_Z0 + PLATE_T
DUCT_LEN = RIM_Z - PLATE_Z1
FLARE_BASE_R = PLATE / 2
assert abs(DUCT_LEN - 18.0) < 1e-6, (
    f"duct is {DUCT_LEN:.3f} long; head_v5 was built with 18.0 and a 6.0 plate")


# ---- the loft, as creative/head_v5.py builds it. Copied, not imported:
# importing that script runs its solver and rewrites its exports.
def superellipse_pts(r, n, pts=FLARE_POINTS):
    out = []
    for i in range(pts):
        t = 2.0 * math.pi * i / pts
        c, s = math.cos(t), math.sin(t)
        out.append((r * math.copysign(abs(c) ** (2.0 / n), c),
                    r * math.copysign(abs(s) ** (2.0 / n), s)))
    return out


def superellipse_face(r, n):
    return make_face(Polyline(*superellipse_pts(r, n), close=True))


def diagonal_reach(r, n):
    return r * 2.0 ** (0.5 - 1.0 / n)


def exponent_for_reach(r, reach):
    ratio = min(reach / r, 2.0 ** 0.5 - 1e-9)
    return 1.0 / max(0.5 - math.log2(ratio), 1e-9)


def section_params(t):
    """(radius, exponent) at t: 0 at the plate, 1 at the rim."""
    r = FLARE_BASE_R + (RIM_R - FLARE_BASE_R) * t
    d0 = diagonal_reach(FLARE_BASE_R, FLARE_N0)
    reach = RIM_R + (d0 - RIM_R) * (1.0 - t) ** FLARE_EASE
    return r, exponent_for_reach(r, reach)


def make_hood():
    """Lofted duct and rim lugs, base at z = 0. Airway cut later."""
    sections = []
    for i in range(FLARE_SECTIONS + 1):
        t = i / FLARE_SECTIONS
        r, n = section_params(t)
        sections.append(Pos(0, 0, DUCT_LEN * t) * superellipse_face(r, n))
    hood = loft(sections, ruled=True)
    for a in MAG_ANGLES:
        x = MAG_R * math.cos(math.radians(a))
        y = MAG_R * math.sin(math.radians(a))
        hood += Pos(x, y, DUCT_LEN - LUG_H / 2) * Cylinder(LUG_D / 2, LUG_H)
    return hood


def make_plate():
    """The plate, fan face at z = 0, flare face at z = PLATE_T.

    The square slab, cut back by a cone that starts on the flare's own outline
    and leans out PLATE_LEAN degrees toward the fan. On the flats that removes
    nothing. On the diagonals it turns head_v5's four ledges into ramps.
    """
    slab = Pos(0, 0, PLATE_T / 2) * Box(PLATE, PLATE, PLATE_T)
    slab = fillet(slab.edges().filter_by(Axis.Z), radius=PLATE_CORNER)
    d0 = diagonal_reach(FLARE_BASE_R, FLARE_N0)
    grow = PLATE_T * math.tan(math.radians(PLATE_LEAN))
    n_fan = exponent_for_reach(FLARE_BASE_R, d0 + grow)
    cone = loft([superellipse_face(FLARE_BASE_R, n_fan),
                 Pos(0, 0, PLATE_T) * superellipse_face(FLARE_BASE_R, FLARE_N0)],
                ruled=True)
    return slab & cone


# ---- the keel, drawn in the YZ plane and extruded along X.
ROOT_Y = -(BORE_R + KEEL_ROOT_IN)            # inside the flare wall, outside the bore
KEEL_TOP_Y = -(FAN / 2 + KEEL_FAN_GAP)       # under the fan
RAMP_Z = RIM_Z - KEEL_RAMP_BELOW_RIM         # where the ramp leaves the flare
# The ramp runs 45 deg from (ROOT_Y, RAMP_Z) and must be tangent to the boss,
# so the boss is never undercut. That fixes where the bolt sits along Z.
PIV_Z = RAMP_Z + PIV_Y - ROOT_Y - KEEL_R * math.sqrt(2.0)
TAN_Y = PIV_Y - KEEL_R / math.sqrt(2.0)
TAN_Z = PIV_Z + KEEL_R / math.sqrt(2.0)


def make_keel():
    pts = [(ROOT_Y, RAMP_Z), (ROOT_Y, PLATE_Z0), (KEEL_TOP_Y, PLATE_Z0),
           (KEEL_TOP_Y, PIV_Z - KEEL_R), (PIV_Y, PIV_Z - KEEL_R),
           (PIV_Y, PIV_Z), (TAN_Y, TAN_Z)]
    prof = make_face(Polyline(*pts, close=True))
    prof += Pos(PIV_Y, PIV_Z) * Circle(KEEL_R)
    keel = extrude(Plane.YZ * prof, amount=KEEL_W / 2, both=True)
    b = keel.bounding_box()
    assert abs(b.min.X + KEEL_W / 2) < 1e-6 and abs(b.max.X - KEEL_W / 2) < 1e-6
    assert abs(b.min.Y - (PIV_Y - KEEL_R)) < 1e-3, "keel drawn on the wrong side"
    assert abs(b.max.Z - RAMP_Z) < 1e-3 and abs(b.min.Z - (PIV_Z - KEEL_R)) < 1e-3
    return keel


def cyl_x(y, z, d, x0, x1):
    return (Pos((x0 + x1) / 2, y, z) * Rot(Y=90)
            * Cylinder(d / 2, abs(x1 - x0)))


def build():
    body = Pos(0, 0, PLATE_Z0) * make_plate()
    body += Pos(0, 0, PLATE_Z1) * make_hood()
    body += make_keel()
    # the airway, through plate and duct
    body -= Pos(0, 0, (PLATE_Z0 + RIM_Z) / 2) * Cylinder(
        BORE_R, RIM_Z - PLATE_Z0 + 4)
    # insert holes, opening on the rim face
    for a in MAG_ANGLES:
        x = MAG_R * math.cos(math.radians(a))
        y = MAG_R * math.sin(math.radians(a))
        body -= (Pos(x, y, RIM_Z - POCKET_DEPTH / 2)
                 * Cylinder(POCKET_D / 2, POCKET_DEPTH))
    # blind self-tapper pilots, driven from the intake face through the fan
    half = SCREW_PITCH / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            body -= (Pos(sx * half, sy * half, PLATE_Z0 + SCREW_DEPTH / 2)
                     * Cylinder(SCREW_PILOT_D / 2, SCREW_DEPTH))
    # the tilt bolt
    body -= cyl_x(PIV_Y, PIV_Z, BOLT_CLEAR_D, -KEEL_W, KEEL_W)
    return body


body = build()
solids = body.solids()
body = solids[0] if len(solids) == 1 else body
fan_block = Pos(0, 0, FAN_MID) * Box(FAN, FAN, FAN_T)

export_step(body, str(OUT / "pod.step"))
export_stl(body, str(OUT / "pod.stl"))
# Rim down: the flare widens as it rises, the plate edge and the keel ramp
# both lean 45 deg, the insert holes open on the bed, the pilots open upward.
printed = export_print(body, OUT / "pod_PRINT.stl", rot=(180, 0, 0))

# ------------------------------------------------------------- what you get
v = vol(body)
pod_g = v * RHO * PRINT_FILL
pod_com = body.center(CenterOf.MASS)
bb = body.bounding_box()
print("pod")
print(f"  volume {v:,.0f} mm^3   {v * RHO:.1f} g solid,"
      f" about {pod_g:.0f} g printed")
print(f"  bbox {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}"
      f"   y {bb.min.Y:.1f}..{bb.max.Y:.1f}   z {bb.min.Z:.2f}..{bb.max.Z:.2f}")
print(f"  tilt axis at y = {PIV_Y:.1f}, z = {PIV_Z:.2f}"
      f"   ({-PIV_Y - PLATE / 2:.1f} mm under the plate edge)")

print("\nchecks")
fails = []

# 1. one piece
print(f"  one connected solid: {len(solids)} -> "
      f"{'ok' if len(solids) == 1 else 'DISCONNECTED'}")
if len(solids) != 1:
    fails.append(f"{len(solids)} disconnected solids")

# 2. the accessory faces are head_v5's, measured not assumed
hb = import_step(str(CREATIVE / "head_v5_body.step"))
worst_pocket = 0.0
for a in MAG_ANGLES:
    x = MAG_R * math.cos(math.radians(a))
    y = MAG_R * math.sin(math.radians(a))
    probe = (Pos(x, y, RIM_Z - POCKET_DEPTH / 2)
             * Cylinder(POCKET_D / 2 - 0.1, POCKET_DEPTH))
    worst_pocket = max(worst_pocket, vol(probe.intersect(body)))
    # and it must be a pocket: solid right behind behind the insert
    back = (Pos(x, y, RIM_Z - POCKET_DEPTH - 0.6)
            * Cylinder(POCKET_D / 2, 1.0))
    if vol(back.intersect(body)) < 0.95 * vol(back):
        fails.append(f"insert hole at {a:.0f} deg has no floor")
print(f"  4 insert holes open at the rim, floored:"
      f" {worst_pocket:.2f} mm^3 in the way -> "
      f"{'ok' if worst_pocket < 0.01 else 'OBSTRUCTED'}")
if worst_pocket >= 0.01:
    fails.append("insert hole obstructed")
rim_diff = abs(bb.max.Z - hb.bounding_box().max.Z)
print(f"  rim face at z = {bb.max.Z:.3f}, head_v5's at"
      f" {hb.bounding_box().max.Z:.3f} -> {'same' if rim_diff < 1e-3 else 'MOVED'}")
if rim_diff >= 1e-3:
    fails.append("rim is not where head_v5's is")
# the rim ring itself: same outside, same bore
ring = (Pos(0, 0, RIM_Z - 0.5) * (Cylinder(RIM_R, 1.0) - Cylinder(BORE_R, 1.0)))
ring_fill = vol(ring.intersect(body)) / vol(ring)
print(f"  rim ring R{BORE_R:.1f}..R{RIM_R:.1f} is {ring_fill * 100:.1f}% solid"
      f" -> {'ok' if ring_fill > 0.99 else 'NOT A RIM'}")
if ring_fill <= 0.99:
    fails.append("rim ring is not solid")

# 3. the fan screws have something to bite
half = SCREW_PITCH / 2
least = 1.0
for sx in (-1, 1):
    for sy in (-1, 1):
        sleeve = (Pos(sx * half, sy * half, PLATE_Z0 + SCREW_DEPTH / 2)
                  * (Cylinder(SCREW_PILOT_D / 2 + 1.2, SCREW_DEPTH)
                     - Cylinder(SCREW_PILOT_D / 2, SCREW_DEPTH)))
        least = min(least, vol(sleeve.intersect(body)) / vol(sleeve))
print(f"  screw pilots {SCREW_PILOT_D:.1f} x {SCREW_DEPTH:.1f}: a 1.2 mm sleeve"
      f" around each is at least {least * 100:.0f}% solid -> "
      f"{'ok' if least > 0.97 else 'THIN'}")
if least <= 0.97:
    fails.append("fan screw pilot breaks out of the plate")

# 4. nothing touches the fan, and the printed accessories go on
v_fan, t_fan = clash(body, fan_block)
print(f"  vs the fan: {v_fan:.1f} mm^3 -> "
      f"{'clear' if not (v_fan > 1 and t_fan > 0.01) else 'COLLIDES'}")
if v_fan > 1 and t_fan > 0.01:
    fails.append("pod collides with the fan")
acc = []
for name, grams, fname in ACCESSORIES:
    s = import_step(str(OUT / fname))
    vc, tc = clash(body, s)
    real = vc > 1.0 and tc > 0.01
    print(f"  vs the printed {name}: {vc:.1f} mm^3, thinnest {tc:.3f}"
          f" -> {'COLLIDES' if real else 'fits'}")
    if real:
        fails.append(f"pod collides with the {name}")
    acc.append((name, grams, s.center(CenterOf.MASS)))

# 5. the keel: clear of the fan, bolt wall, ramp tangent
gap = -FAN / 2 - KEEL_TOP_Y
wall = KEEL_R - BOLT_CLEAR_D / 2
print(f"  keel: {gap:.1f} mm under the fan, {wall:.2f} mm of wall round the"
      f" bolt, ramp leaves the flare {KEEL_RAMP_BELOW_RIM:.2f} mm short of the rim")
bolt_probe = cyl_x(PIV_Y, PIV_Z, BOLT_CLEAR_D - 0.2, -KEEL_W, KEEL_W)
if vol(bolt_probe.intersect(body)) > 0.01:
    fails.append("tilt bolt hole is obstructed")

# 6. printability, measured on the STL as it sits on the bed
lines, pf = print_check(
    OUT / "pod_PRINT.stl",
    allow=[("insert hole roof", POCKET_DEPTH, POCKET_DEPTH, POCKET_D)])
for ln in lines:
    print(f"  {ln}")
fails += pf

# ------------------------------------------------------------------ balance
def com_of(items):
    m = sum(g for g, _ in items)
    return m, tuple(sum(g * c[k] for g, c in items) / m for k in range(3))


base = [(pod_g, (pod_com.X, pod_com.Y, pod_com.Z)), (FAN_MASS, (0, 0, FAN_MID))]
everything = base + [(g, (c.X, c.Y, c.Z)) for _n, g, c in acc]
m_bare, c_bare = com_of(base)
m_all, c_all = com_of(everything)
print("\nbalance about the tilt axis")
for label, m, c in (("pod + fan", m_bare, c_bare),
                    ("with both accessories", m_all, c_all)):
    lever = math.hypot(c[1] - PIV_Y, c[2] - PIV_Z)
    print(f"  {label:<27} {m:5.0f} g, mass centre {c[1] - PIV_Y:5.1f} above"
          f" and {c[2] - PIV_Z:+5.1f} mm along the flow -> lever {lever:.1f} mm")

iface = dict(I)
iface.update(
    piv_y=PIV_Y, piv_z=PIV_Z, keel_w=KEEL_W, keel_r=KEEL_R,
    plate_z0=PLATE_Z0, plate_z1=PLATE_Z1, fan_mid=FAN_MID,
    pod_g=pod_g, fan_g=FAN_MASS,
    mass_bare=m_bare, com_bare=list(c_bare),
    mass_all=m_all, com_all=list(c_all),
)
(OUT / "pod_interface.json").write_text(json.dumps(iface, indent=2))

finish(fails, "  print pod_PRINT.stl as exported: rim on the bed, keel up."
              " No supports.")
