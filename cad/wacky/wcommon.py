"""Shared by every wacky script: paths, the joint dimensions more than one part
depends on, and the print checks.

Same rule as parts/common.py: a number two parts must agree on lives here and
nowhere else. The pod's keel and the shoe's fork share the tilt joint; the
shoe's plug and the dock's socket share the quick release.

Nothing here writes outside out/wacky/.
"""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "parts"))
from common import (INSERT3_HOLE_D, INSERT3_HOLE_DEPTH, INSERT_HOLE_D, INSERT_HOLE_DEPTH, INSERT_L,  # noqa: E402,F401
                    INSERT_MIN_WALL, export_print)

OUT = ROOT / "out" / "wacky"
OUT.mkdir(parents=True, exist_ok=True)
CREATIVE = ROOT / "out" / "creative"      # read-only: interface + accessories
PY = str(ROOT / ".venv" / "Scripts" / "python.exe")

RHO = 1.24 / 1000.0          # PLA g/mm^3 at 100% infill
PRINT_FILL = 0.5             # printed mass over solid mass, walls + sparse infill
BED = 220.0                  # Creality K1C
BED_MARGIN = 10.0            # keep this much of the bed free, each axis

# ---- the tilt joint: a keel on the pod, squeezed in the shoe's fork.
# Model frame is the creative one: fan blows +Z, real up is +Y. The tilt axis
# runs along X at (PIV_Y, piv_z); piv_z is solved in pod.py and read from
# out/wacky/pod_interface.json.
PIV_Y = -80.0                # 17 mm under the plate edge: room for a 25 mm knob
KEEL_W = 12.0                # along X; the fork squeezes these two faces
KEEL_R = 8.5                 # boss radius around the bolt
FORK_GAP = 0.15              # keel to fork arm, per side, before tightening
BOLT_CLEAR_D = 4.5           # M4 clearance
ARM_A_T = 5.0                # knob-side fork arm (+X), clearance hole
ARM_B_T = 11.0               # insert-side fork arm (-X)
ARM_B_NECK = 2.0             # M4 clearance neck the insert is pulled against
BRIDGE_CLEAR = 1.5           # keel boss to the floor of the fork
# Coupon result: fit good, but the arm slid when hand-tight. The
# knob arm was a 10 mm stub that took the clamp force itself. A slit behind it
# makes it a 25 mm spring, and an M4 washer cuts the knob's own rubbing.
RELIEF_W = 1.5
RELIEF_L = 25.0              # tilt axis down to the bottom of the slit
WASHER_T = 0.8               # M4 flat washer between knob and arm
STEM_HALF = 10.0             # fork and stem half-depth along Z: equals the
                             # plug's flat, so the shoe lies flat on the bed
STEM_L = 40.0                # tilt axis down to the shoulder that lands on a
                             # dock. Longer than the bellmouth's swing (36 mm).

# ---- the quick release: an octagonal plug on the shoe, a socket in each dock.
PLUG_AF = 20.0               # across flats. Eight ways in: 45 deg pan steps
PLUG_L = 25.0
PLUG_TIP_CHAMFER = 1.5       # cams the latch open on the way in
GROOVE_Y0 = 3.0              # below the shoulder: top wall of the ring groove
GROOVE_Y1 = 8.0              # bottom wall: the face the latch holds against
GROOVE_DEPTH = 2.0           # at the flats; the neck left is round
SOCKET_CLEAR = 0.25          # per side on the flats. The coupon decides this.
SOCKET_EXTRA_DEPTH = 0.5     # so the shoulder seats, not the plug tip

# ---- tilt hold, deliberately pessimistic
CLAMP_N = 300.0              # thumb-knob clamp force; 0.5 N*m on M4 gives ~600
MU = 0.25                    # PLA on PLA


def vol(shape):
    """Volume of whatever a boolean returned: a solid, a list, or nothing."""
    if shape is None:
        return 0.0
    try:
        return sum(s.volume for s in shape.solids())
    except Exception:
        return getattr(shape, "volume", 0.0) or 0.0


def clash(a, b):
    """(volume, thinnest extent) of the overlap between two shapes.

    A coincident sheet has zero thickness: that is seated contact, not a
    collision. Callers treat volume > 1 mm^3 and thickness > 0.01 as real.
    """
    from build123d import Compound
    hit = a.intersect(b)
    if hit is None:
        return 0.0, 0.0
    solids = [s for s in hit.solids() if s.volume > 1e-9]
    if not solids:
        return 0.0, 0.0
    bb = Compound(children=solids).bounding_box()
    return sum(s.volume for s in solids), min(bb.size.X, bb.size.Y, bb.size.Z)


def is_clash(a, b):
    v, t = clash(a, b)
    return v > 1.0 and t > 0.01


def print_check(stl_path, allow=(), max_lean=47.0, auto_span=5.0):
    """Measure the STL as it sits on the bed. Returns (lines, fails).

    Flags every downward-facing patch that leans more than max_lean from
    vertical and is off the bed, then groups touching triangles into patches.
    A patch narrower than auto_span is a small hole roof and passes. Anything
    wider must be named in `allow` as (label, z_lo, z_hi, max_span): a bridge
    the part is known to print with, at that height and no wider than that.
    Everything else is a ledge that needs supports, and fails.

    Also checks the part fits the bed.
    """
    import numpy as np
    import trimesh
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    m = trimesh.load_mesh(str(stl_path))
    lines, fails = [], []
    ext = m.bounds[1] - m.bounds[0]
    room = BED - BED_MARGIN
    fits = ext[0] <= room and ext[1] <= room
    lines.append(f"on the bed: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} tall"
                 f"   vs {room:.0f} usable -> {'fits' if fits else 'TOO BIG'}")
    if not fits:
        fails.append(f"{Path(stl_path).name} does not fit the bed")
    if not m.is_watertight:
        fails.append(f"{Path(stl_path).name} is not watertight")

    nz = m.face_normals[:, 2]
    tri_z = m.triangles[:, :, 2]
    bad = (nz < -math.sin(math.radians(max_lean))) & (tri_z.max(axis=1) > 0.05)
    idx = np.flatnonzero(bad)
    if len(idx) == 0:
        lines.append(f"overhangs past {max_lean:.0f} deg: none")
        return lines, fails
    remap = -np.ones(len(m.faces), dtype=int)
    remap[idx] = np.arange(len(idx))
    adj = m.face_adjacency
    keep = bad[adj[:, 0]] & bad[adj[:, 1]]
    a, b = remap[adj[keep, 0]], remap[adj[keep, 1]]
    graph = coo_matrix((np.ones(len(a)), (a, b)), shape=(len(idx), len(idx)))
    n, lab = connected_components(graph, directed=False)

    small = named = 0
    for k in range(n):
        faces = idx[lab == k]
        area = m.area_faces[faces].sum()
        if area < 1.0:
            continue
        pts = m.triangles[faces].reshape(-1, 3)
        dx, dy = np.ptp(pts[:, 0]), np.ptp(pts[:, 1])
        z = pts[:, 2].min()
        span = min(dx, dy)
        if span <= auto_span:
            small += 1
            continue
        hit = [lbl for lbl, z0, z1, smax in allow
               if z0 - 0.05 <= z <= z1 + 0.05 and span <= smax + 0.05]
        if hit:
            named += 1
            continue
        fails.append(f"{Path(stl_path).name}: unsupported patch at print z"
                     f" {z:.1f}, {area:.0f} mm^2, {dx:.1f} x {dy:.1f}")
    lines.append(f"overhangs past {max_lean:.0f} deg: {small} small hole roofs,"
                 f" {named} named bridges, "
                 f"{sum(1 for f in fails if 'unsupported' in f)} unsupported")
    return lines, fails


def octagon_face(af):
    """Regular octagon, flats on the +-X and +-Y axes of its own plane."""
    from build123d import Polyline, make_face
    r = af / 2 / math.cos(math.pi / 8)
    pts = [(r * math.cos(math.pi / 8 + i * math.pi / 4),
            r * math.sin(math.pi / 8 + i * math.pi / 4)) for i in range(8)]
    return make_face(Polyline(*pts, close=True))


def finish(fails, ok_note=""):
    """Common ending: list the failures and exit 1, or say it passed."""
    print()
    if fails:
        print("FAILED:")
        for f in fails:
            print(f"  - {f}")
        raise SystemExit(1)
    print("all checks passed")
    if ok_note:
        print(ok_note)

# ---- the camera-mount body's base. body_mockup.py and
# desk_dock.py must agree on it: the dock's seat is this outline.
BODY_W, BODY_H, BODY_D = 76.0, 90.0, 56.0
BODY_R = 8.0                 # vertical corners
BODY_CH = 1.5                # bottom (and top) edge chamfer
MOUNT_FLOOR = 5.0            # plastic under the trapped 1/4"-20 nut
MOUNT_NUT_T = 6.0            # nut pocket depth
MOUNT_ROOM = 15.0            # how far up a screw may reach into the body

# ---- vanes to pod: M3 x 8 through each vane lug into an M3 x 5 heat-set
# insert in the pod's rim (replacing the magnets).
LUG_SCREW_D = 3.4
LUG_HEAD_D = 6.4             # button head 5.7, plus room
LUG_SEAT = 4.0               # plastic under the head; leaves 4 mm of thread
