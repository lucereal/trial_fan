"""Display coupon v3: the pocket grips the digit block, two clips hold the board.

Replaces the display plate of panel_coupon.py, from measured sizes.
The block drops into a ribbed frame face down; a clip at each end, on an M3 x 5
insert, presses on the board's back. The module's own corner holes are not used:
they are about 2 mm (from the photo) with the block about 1.5 mm from their
centres, so a post there would be very thin.

v3: the window has
rounded corners and a 45 deg bevel sloping in to the digits. Pocket as v2.

Panel prints FRONT FACE DOWN, clips flat. No supports.

    .venv/Scripts/python.exe parts/display_coupon.py
"""
from pathlib import Path

from build123d import *

from common import *   # noqa: F403
from display_mount import *   # noqa: F403  the mount itself

OUT = Path(__file__).resolve().parent.parent / "out" / "console"
OUT.mkdir(parents=True, exist_ok=True)
RHO = 1.24 / 1000.0
# ---------------------------------------------------------------- PARAMETERS
PLATE_R, PLATE_C = 6.0, 0.6  # rounded outline and softened front edge
# ---------------------------------------------------------------------------

PW, PH = 2 * post_x + POST_D + 4, 42.0
p = Pos(0, 0, PLATE_C) * extrude(RectangleRounded(PW, PH, PLATE_R), amount=PANEL_T - PLATE_C)
p += loft([RectangleRounded(PW - 2 * PLATE_C, PH - 2 * PLATE_C, PLATE_R - PLATE_C).face(),
           Pos(0, 0, PLATE_C) * RectangleRounded(PW, PH, PLATE_R).face()])
p = add_display(p)
p -= Pos(0, 17, PANEL_T - 0.6) * extrude(
    Text("TOP", font_size=4.5, font_style=FontStyle.BOLD,
         align=(Align.CENTER, Align.CENTER)), amount=1)

clip = make_clip()

E_STEP = OUT / "display_coupon_v3.step"
export_step(p, str(E_STEP))
q = import_step(str(E_STEP))
assert abs(q.volume - p.volume) < 0.5 and len(q.solids()) == 1


def vol(a, b):
    h = a.intersect(b)
    return sum(x.volume for x in (h if isinstance(h, ShapeList) else [h] if h else []))


block = Pos(0, 0, PANEL_T) * Box(DISPM_BLOCK_W, DISPM_BLOCK_H, DISPM_FACE, align=LOW)
board = Pos(0, 0, PANEL_T + DISPM_FACE) * Box(DISPM_PCB_W, DISPM_PCB_H, DISPM_PCB_T, align=LOW)
pins = Pos(0, -12.3, PANEL_T) * Box(13, 1.5, DISPM_FACE, align=LOW)
for n, b in (("block", block), ("board", board), ("header pins", pins)):
    v = vol(q, b)
    print(f"  {n} clashes with the frame: {v:.3f} mm^3")
    assert v < 0.01, n
def solid_at(x, y, z):
    return vol(q, Pos(x, y, z) * Box(0.1, 0.1, 0.1)) > 5e-4


wx, wy = DISPM_WIN_W / 2, DISPM_WIN_H / 2
for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
    at = lambda out, z: solid_at(dx * (wx + out), dy * (wy + out), z)
    assert not at(BEVEL - 0.3, 0.1), "bevel is not open at the front"
    assert at(0.2, PANEL_T - 0.2) and not at(-0.2, PANEL_T - 0.2), "lip is wrong"
for ax in "XY":      # a push past the fit must hit a rib on every side
    for s in (-1, 1):
        d = s * (DISPM_FIT + 0.1)
        assert vol(q, Pos(d if ax == "X" else 0, d if ax == "Y" else 0, 0) * block) > 0.01
assert vol(q, Pos(0, 0, -0.1) * block) > 1, "block has no lip to rest on"
for n, s in (("panel", q), ("clip", clip)):
    hang = [f for f in s.faces() if f.center().Z > 0.05 and f.normal_at(f.center()).Z < -0.71]
    assert not hang, f"{n} has overhangs"

for name, s in (("display_coupon_v3_PRINT.stl", q.solids()[0]),
                ("display_clip_PRINT.stl", clip.solids()[0])):
    b = export_print(s, OUT / name).bounding_box().size
    print(f"  {name}  {b.X:.1f} x {b.Y:.1f} x {b.Z:.1f}, {s.volume * RHO:.1f} g")
print(f"  posts at x +-{post_x:.1f}, outer edge {post_x + POST_D / 2:.1f}"
      f" (console button boards start at 36.0)")
