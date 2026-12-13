"""The quick release, in one place: the shoe's plug and every dock's socket.

Both are drawn in the DOCK frame: socket axis +Z, the dock's top face (where
the shoe's shoulder lands) at z = 0, the plug hanging down into -Z. The shoe
and the assembly move them into the model frame; nothing here knows about it.

The latch is a cantilever cut out of the socket's front wall (+Y). Its tooth
sits in the plug's ring groove. The plug's tip chamfer cams it open on the way
in; pulling out is stopped by a flat face, so it only lets go when you pull the
tab at the top of the beam outward.

Imported by shoe.py, dock.py and dock_coupon.py. Builds nothing on import.
"""
import math

from build123d import *

from wcommon import (GROOVE_DEPTH, GROOVE_Y0, GROOVE_Y1, PLUG_AF, PLUG_L,
                     PLUG_TIP_CHAMFER, SOCKET_CLEAR, SOCKET_EXTRA_DEPTH,
                     octagon_face)

# ---------------------------------------------------------------- PARAMETERS
WALL = 2.0                   # socket front wall; the latch beam is this thick
BEAM_W = 8.0                 # along X
SLOT_W = 1.0                 # the two cuts that free the beam
BEAM_ROOT = 24.0             # depth of the beam's fixed end below the top
TOOTH_W = 7.6                # a little narrower than the beam
TOOTH_ENGAGE = 1.25          # how far the tooth overlaps the plug's flat
TOOTH_PLAY = 0.2             # tooth's holding face sits this far above the
                             # groove's lower wall, so the shoulder seats first
TOOTH_FLAT = 1.5             # height of the tooth's vertical tip
TAB_H = 4.0                  # finger tab above the top face
TAB_OUT = 2.75               # how far the tab sticks out past the front face
TAB_INSET = 0.75             # tab's inner face, back from the socket wall
# ---------------------------------------------------------------------------

NECK_R = PLUG_AF / 2 - GROOVE_DEPTH


def prism(af, z0, z1):
    """Octagonal prism, flats on +-X and +-Y, from z0 up to z1."""
    return Pos(0, 0, z0) * extrude(octagon_face(af), amount=z1 - z0)


def make_plug():
    """The plug alone, shoulder plane at z = 0, tip at z = -PLUG_L."""
    plug = prism(PLUG_AF, -PLUG_L, 0.0)
    tip = plug.edges().filter_by(Axis.Z, reverse=True).group_by(Axis.Z)[0]
    plug = chamfer(tip, length=PLUG_TIP_CHAMFER)
    # ring groove: everything between the octagon and a round neck
    h = GROOVE_Y1 - GROOVE_Y0
    ring = (prism(PLUG_AF + 4, -GROOVE_Y1, -GROOVE_Y0)
            - Pos(0, 0, -(GROOVE_Y0 + GROOVE_Y1) / 2) * Cylinder(NECK_R, h))
    plug -= ring
    return plug


def socket_half(clear=SOCKET_CLEAR):
    return PLUG_AF / 2 + clear


def front_y(clear=SOCKET_CLEAR):
    """The receiver's front face, the outside of the latch beam."""
    return socket_half(clear) + WALL


def socket_depth():
    return PLUG_L + SOCKET_EXTRA_DEPTH


def receiver_cuts(clear=SOCKET_CLEAR):
    """Everything a receiver cuts away: the socket and the two beam slots."""
    sh = socket_half(clear)
    cut = prism(PLUG_AF + 2 * clear, -socket_depth(), 1.0)
    for sx in (-1, 1):
        x = sx * (BEAM_W / 2 + SLOT_W / 2)
        cut += (Pos(x, (sh + front_y(clear) + 1) / 2, (1 - BEAM_ROOT) / 2)
                * Box(SLOT_W, front_y(clear) + 1 - sh + 0.02, BEAM_ROOT + 1))
    return cut


def receiver_adds(clear=SOCKET_CLEAR):
    """Everything a receiver adds back: the tooth and the finger tab."""
    sh = socket_half(clear)
    tip_y = PLUG_AF / 2 - TOOTH_ENGAGE
    z_hold = -GROOVE_Y1 + TOOTH_PLAY
    z_flat = z_hold + TOOTH_FLAT
    z_ramp = z_flat + (sh - tip_y)           # 45 deg back to the wall
    assert z_ramp <= -GROOVE_Y0, "tooth ramp runs out of the groove"
    prof = make_face(Polyline((sh + 0.01, z_hold), (tip_y, z_hold),
                              (tip_y, z_flat), (sh + 0.01, z_ramp), close=True))
    tooth = extrude(Plane.YZ * prof, amount=TOOTH_W / 2, both=True)
    fy = front_y(clear)
    tab = (Pos(0, (sh + TAB_INSET + fy + TAB_OUT) / 2, TAB_H / 2)
           * Box(BEAM_W, fy + TAB_OUT - sh - TAB_INSET, TAB_H))
    return tooth + tab


def latch_numbers(clear=SOCKET_CLEAR):
    """(deflection to pass the plug, root strain, lever to the tooth)."""
    sh = socket_half(clear)
    tip_y = PLUG_AF / 2 - TOOTH_ENGAGE
    deflect = PLUG_AF / 2 - tip_y            # the tip must reach the flat
    z_mid = -GROOVE_Y1 + TOOTH_PLAY + TOOTH_FLAT / 2
    lever = BEAM_ROOT + z_mid
    strain = 3 * WALL * deflect / (2 * lever ** 2)
    return deflect, strain, lever, sh - tip_y


def socket_probe(clear=SOCKET_CLEAR):
    """Where the plug must be free to go, for a clearance check."""
    return prism(PLUG_AF + 2 * clear - 0.1, -socket_depth() + 0.05, -0.05)
