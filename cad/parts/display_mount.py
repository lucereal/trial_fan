"""The display mount, shared by display_coupon.py and base_console.py.

Fit confirmed on the printed coupon v3.
Plate front face at z = 0, back at PANEL_T, features on +z. Centred on the
display; the module's header is on the -y side. See display_coupon.py.
"""
from build123d import *

from common import *   # noqa: F403

LOW = (Align.CENTER, Align.CENTER, Align.MIN)

FRAME_H = 6.0                # stays below the board, which sits DISPM_FACE back
WALL = 1.6
RIB_R = 0.5
NOTCH_W = 16.0               # header pins may stick out of the board's front here
POST_D = BTN_POST_D
POST_GAP = 0.4               # board end to post
CLAMP = 0.4                  # post stops this far below the board's back, so the clip bites
CLIP_T, CLIP_W, CLIP_REACH = 3.0, 9.0, 3.0
SCREW_D = 3.4
WIN_R = 3.0                  # window corner radius, at the digits
BEVEL = 1.6                  # 45 deg, the steepest that prints face down; leaves a 0.8 lip

pw = DISPM_BLOCK_W + 2 * (DISPM_FIT + RIB_R)
ph = DISPM_BLOCK_H + 2 * (DISPM_FIT + RIB_R)
post_x = DISPM_PCB_W / 2 + POST_GAP + POST_D / 2
post_h = DISPM_FACE + DISPM_PCB_T - CLAMP


def taper(w, h, r, d):
    """Rounded rectangle w x h at z = d, growing at 45 deg to z = 0."""
    return loft([RectangleRounded(w + 2 * d, h + 2 * d, r + d).face(),
                 Pos(0, 0, d) * RectangleRounded(w, h, r).face()])


def add_display(p, at=Pos(0, 0, 0)):
    """Return plate p with the frame, posts and window added at a location."""
    p += at * Pos(0, 0, PANEL_T) * (Box(pw + 2 * WALL, ph + 2 * WALL, FRAME_H, align=LOW)
                                    - Box(pw, ph, FRAME_H, align=LOW))
    for s in (-1, 1):
        for x in (-15, 15):
            p += at * Pos(x, s * ph / 2, PANEL_T) * Cylinder(RIB_R, FRAME_H, align=LOW)
        p += at * Pos(s * pw / 2, 0, PANEL_T) * Cylinder(RIB_R, FRAME_H, align=LOW)
        p += at * Pos(s * post_x, 0, PANEL_T) * Cylinder(POST_D / 2, post_h, align=LOW)
    for s in (-1, 1):
        p -= at * Pos(s * post_x, 0, PANEL_T + post_h - INSERT3_HOLE_DEPTH) * Cylinder(
            INSERT3_HOLE_D / 2, INSERT3_HOLE_DEPTH + 1, align=LOW)
    p -= at * Pos(0, -(ph / 2 + WALL / 2), PANEL_T) * Box(NOTCH_W, WALL + 0.6, FRAME_H + 1, align=LOW)
    p -= at * Pos(0, 0, -1) * extrude(RectangleRounded(DISPM_WIN_W, DISPM_WIN_H, WIN_R), amount=PANEL_T + 2)
    p -= at * taper(DISPM_WIN_W, DISPM_WIN_H, WIN_R, BEVEL)
    return p


def make_clip():
    """Centred on its screw, reaching inward (+x) over the board's end."""
    reach = POST_D / 2 + POST_GAP + CLIP_REACH
    return (Pos((reach - POST_D / 2) / 2, 0, 0) * Box(reach + POST_D / 2, CLIP_W, CLIP_T, align=LOW)
            - Pos(0, 0, -1) * Cylinder(SCREW_D / 2, CLIP_T + 2, align=LOW))


def keepouts():
    """The real module: name -> solid, same coordinates as add_display."""
    back = PANEL_T + DISPM_FACE + DISPM_PCB_T
    return {
        "digit block": Pos(0, 0, PANEL_T) * Box(DISPM_BLOCK_W, DISPM_BLOCK_H, DISPM_FACE, align=LOW),
        "board": Pos(0, 0, PANEL_T + DISPM_FACE) * Box(DISPM_PCB_W, DISPM_PCB_H, DISPM_PCB_T, align=LOW),
        "header pins": Pos(0, -12.3, PANEL_T) * Box(13, 1.5, DISPM_FACE, align=LOW),
        # chip, header and plug behind the board: allowance, not measured
        "wiring behind": Pos(0, 0, back) * Box(DISPM_PCB_W - 2 * CLIP_REACH - 1, DISPM_PCB_H, 10, align=LOW),
    }


def clip_keepouts():
    """Clips on their posts, with room for an M3 button head."""
    z = PANEL_T + DISPM_FACE + DISPM_PCB_T
    c = make_clip()
    return [Pos(s * post_x, 0, z) * (c if s < 0 else Rot(Z=180) * c)
            + Pos(s * post_x, 0, z + CLIP_T) * Cylinder(2.9, 2.0, align=LOW) for s in (-1, 1)]
