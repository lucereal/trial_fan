"""Dimensions more than one part depends on. Change them here, nowhere else.

Before this file existed, ARM_SPAN was typed separately into the stand, the
production head, the creative head and the fit coupon. Every bug on this
project so far has been geometry quietly disagreeing with itself, and four
hand-copied numbers is how that starts.

Import from parts/*.py with `from common import ...`. Scripts outside parts/
add it to sys.path first (see creative/head_v5.py).
"""

# ---- the yoke. Widened 10 mm from 133.6. The old span left the
# head 0.4 mm a side, which capped the creative duct, forced its magnets off
# the flats, halved the bellmouth, and left the ears only 5.9 mm thick -- too
# thin to take a heat-set insert.
ARM_SPAN = 143.6             # clear distance between the arm inner faces
ARM_T = 13.0
ARM_INNER = ARM_SPAN / 2     # 71.8
ARM_OUTER = ARM_INNER + ARM_T

# ---- the pivot joint, shared by both heads and the coupon
BORE_D = 28.0
EAR_GAP_FAN = 0.5            # fan body to ear
EAR_GAP_ARM = 0.4            # ear to arm inner face

# ---- the pivot puck. Change PUCK_D here only.
# Coupon result: of 27.2 / 27.4 / 27.6, 27.6 fit best, the largest printed,
# in the horizontal-bore arm. Nothing larger was tried.
PUCK_D = 27.6                # journal, 0.2 radial in the 28.0 bore
PUCK_FLANGE_D = 34.0
PUCK_FLANGE_T = 2.0
PUCK_SCREW_D = 4.5           # clearance for M4
PUCK_CBORE_D = 8.0
PUCK_CBORE_H = 4.0
# The journal is SHORTER than the arm. That is the whole friction mechanism:
# the flange sits on the arm's outer face, the journal stops short of the ear,
# and tightening the screw squeezes the arm between flange and ear. In an
# earlier version the journal was 0.8 mm LONGER than the arm, so the flange never
# touched it, tightening the screw clamped nothing, and the "friction hinge"
# had no friction at all -- hidden only because the bare head balances itself.
JOURNAL_SHORT = 0.5
PUCK_X0 = ARM_OUTER - (ARM_T - JOURNAL_SHORT)   # journal's inboard end
PUCK_X1 = ARM_OUTER                             # flange's inner face

# ---- brass heat-set insert in each ear, for the puck screw.
# Sized for a generic M4 x 8 insert: knurl OD 5.5, pilot end 5.0, 8 long.
# Check yours: an earlier version assumed the CNC Kitchen / Ruthex insert (6.3 OD, 5.6 hole): this insert
# would have dropped into that hole without gripping.
# The seller gives no hole size. 5.2 clears the 5.0 pilot so the insert starts
# straight and sits 0.3 under the knurls so they bite.
# Coupon result: 5.2 confirmed on the insert bar
# (5.0 / 5.2 / 5.4). The holes printed horizontal and came out slightly oval,
# narrower one way; 5.2 was good with that included.
INSERT_KNURL_D = 5.5
INSERT_PILOT_D = 5.0
INSERT_L = 8.0
INSERT_HOLE_D = 5.2
INSERT_HOLE_DEPTH = INSERT_L + 1.0   # room for melt to flow ahead of it
INSERT_MIN_WALL = 1.5                # material left behind the hole
PUCK_SCREW = "M4 x 18 machine screw, socket head"   # checked in fan_head.py

# ---- the pan joint: yoke post in a 6807 bearing in Stand2's top.
# 6807 deep-groove bearing: 35 bore x 47 OD x 7 wide. The pan coupon decides
# SEAT_D and POST_D; change them here only.
BRG_ID, BRG_OD, BRG_W = 35.0, 47.0, 7.0
# Coupon result, with a real 6807: seat "0" (47.2) was
# best of 47.0 / 47.2 / 47.4. The bearing went onto all three posts
# (34.8 / 34.9 / 35.0); 35.0 needed a slight jiggle, so "0" was chosen
# (34.9). Both values below are therefore unchanged. The stubs were printed
# standing; a post printed lying down will come out oval and may fit tighter.
SEAT_D = BRG_OD + 0.2        # light press for the outer race
SEAT_RECESS = 0.3            # bearing sits below the top so the yoke rides on PLA
POST_D = BRG_ID - 0.1        # yoke post: slip fit in the inner race
# Stops, hidden in the old socket: a fixed key on the socket wall, and a groove
# cut into the bottom of the post spanning 2 x PAN_TRAVEL + the key's width.
# They could not go on Stand2's top face: it is only 59.2 mm deep, and a slot
# ring outside the bearing breaks through its front and back edges.
PAN_TRAVEL = 90.0            # each way from straight ahead
PAN_KEY_DEG = 20.0
PAN_KEY_DIR = 270.0          # deg in the XZ plane, from +X toward +Z: -Z, behind
PAN_GROOVE_DEPTH = 2.0       # radial, into the post
PAN_GROOVE_H = 4.0           # at the post's bottom end, open at the end
PAN_KEY_CLEAR = 0.4          # key to groove, radial and axial
CABLE_HOLE_D = 18.0          # through Stand2's socket floor, into the bay


def pan_sector(r_in, r_out, a0, a1, y_lo, y_hi, cz, steps=48):
    """Annular sector around the pan axis (vertical model Y at x = 0, z = cz).

    Angles are in degrees in the XZ plane, measured from +X toward +Z, a0 to a1
    increasing. Built from explicit points, never from Cylinder(arc_size,
    rotation): that pairing put the stop groove on the wrong side and in the
    wrong shape, and its convention changes with whatever rotates it next.
    The result is placed by its measured extent, not by an extrude direction.
    """
    import math
    from build123d import Plane, Polyline, Pos, extrude, make_face
    pts = []
    for i in range(steps + 1):
        a = math.radians(a0 + (a1 - a0) * i / steps)
        pts.append((r_out * math.cos(a), r_out * math.sin(a)))
    for i in range(steps, -1, -1):
        a = math.radians(a0 + (a1 - a0) * i / steps)
        pts.append((r_in * math.cos(a), r_in * math.sin(a)))
    face = make_face(Polyline(*pts, close=True))
    solid = extrude(Plane.XZ * face, amount=y_hi - y_lo)
    b = solid.bounding_box()
    return Pos(0, y_hi - b.max.Y, cz) * solid


def export_print(shape, stl_path, rot=(0, 0, 0)):
    """Export an STL turned the way it prints: rotated, centred, sitting on z = 0.

    rot is (X, Y, Z) degrees. Returns the placed solid so the caller can
    measure what is really on the bed.
    """
    from build123d import Location, export_stl
    s = shape.moved(Location((0, 0, 0), rot))
    b = s.bounding_box()
    s = s.moved(Location((-b.center().X, -b.center().Y, -b.min.Z)))
    export_stl(s, str(stl_path))
    return s


def print_slab_width(s, z0, z1, axis="X"):
    """Extent along one axis of what is built between two print heights."""
    from build123d import Box, Pos, ShapeList
    hit = s.intersect(Pos(0, 0, (z0 + z1) / 2) * Box(400, 400, z1 - z0))
    bits = [h for h in (hit if isinstance(hit, ShapeList) else [hit])
            if getattr(h, "volume", 0) > 1e-9]
    lo = min(getattr(h.bounding_box().min, axis) for h in bits)
    hi = max(getattr(h.bounding_box().max, axis) for h in bits)
    return hi - lo


# ---- the console front panel. Shared by panel_coupon.py and the
# base console. Part sizes from the product listings; the
# coupon decides the *_HOLE_D / standoff / window values. Change them here only.
PANEL_T = 2.4                # console wall where the parts mount

# Barrel jack: 5.5 x 2.1 threaded panel-mount female. The seller lists no
# thread size; 12.0 mm measured across the threads.
JACK_THREAD_D = 12.0
# Coupon result: "-2" (12.4) is good, the smallest tried. The nut
# clamps it, so nothing tighter is needed.
JACK_HOLE_D = 12.4

# Buttons: 12 x 12 x 7.3 tactile switch with a round cap, 11.5 body,
# 12.9 skirt, 8.2 tall. The cap goes through the panel; the skirt stays behind
# it, so the cap cannot be pulled out. Each switch is soldered to a small
# protoboard (about 30 x 18) that screws onto two posts behind the panel.
# Chosen over a printed slide-in cradle, whose switch ledges were
# flat overhangs the slicer flagged as floating cantilevers.
BTN_BODY = 12.0              # switch body, square
BTN_BODY_H = 4.3             # body height, base to where the cap skirt sits (from the image)
BTN_CAP_D = 11.5
BTN_SKIRT_D = 12.9
BTN_SKIRT_H = 1.5            # ESTIMATE, not on the listing
BTN_CAP_H = 8.2
BTN_HOLE_D = 12.2            # 0.35 a side around the cap, smaller than the skirt
# Coupon result: "-" (6.0) won, the shortest of 6.0 / 6.8 / 7.6:
# cap stands out 4.1. It is also the floor: by the listing's numbers the cap
# skirt is only 0.2 behind the wall, and any shorter would hold the switch down.
BTN_STANDOFF = 6.0           # panel back face to the board's front face = post height
BTN_LEG_X = 6.25             # legs exit two opposite sides, 12.5 apart ...
BTN_LEG_Y = 2.5              # ... and 5.0 apart along each side
PROTO_PITCH = 2.54
BTN_POST_SPAN = 9 * PROTO_PITCH   # 22.86, on the grid, along the leg direction
BTN_POST_D = 7.6             # leaves 1.8 of wall round the insert hole

# M3 x 5 heat-set insert: knurl
# 4.2, pilot 3.8, 5 long. 4.0 is scaled from the M4 result (pilot 5.0 -> 5.2
# hole worked). Confirmed on the button posts (vertical holes):
# the inserts went in OK.
INSERT3_KNURL_D = 4.2
INSERT3_L = 5.0
INSERT3_HOLE_D = 4.0
INSERT3_HOLE_DEPTH = INSERT3_L + 0.5

# Display: HT16K33 0.54" 4-digit 14-segment, 50.94 x 27.88 x 11.93 overall.
# Its two LED blocks sit flush with the PCB's top edge; the PCB runs on below
# them to carry the header, so the digits are above the module's centre.
DISP_W, DISP_H, DISP_D = 50.94, 27.88, 11.93
DISP_CLEAR = 0.4             # a side, in the pocket; crush ribs take up the rest
DISP_WIN_W = 48.5            # window; the LED blocks overlap it about 1.2 a side
DISP_WIN_H = 21.0
DISP_WIN_DY = 1.4            # window centre above the module centre (ESTIMATE)

# Display, MEASURED on the real module. Used by
# display_mount.py (coupon v3 and the front panel). Coupon v3 fits.
# The DISP_* estimates above only feed the old panel_coupon.py.
# The old 6 mm pocket wall never reached the board (the block holds it 8 mm
# back), so it only ever touched the digit block: snug on 50.4, loose on 21.
DISPM_BLOCK_W, DISPM_BLOCK_H = 50.4, 21.0    # digit block
DISPM_FACE = 8.0             # digit face to the board's front ("about 8")
DISPM_PCB_W, DISPM_PCB_H = 50.8, 28.0
DISPM_PCB_T = 1.6            # ASSUMED
DISPM_FIT = 0.17             # rib to block, a side: confirmed by the coupon
DISPM_WIN_W, DISPM_WIN_H = 49.0, 18.0   # centred on the block (which is centred
                             # on the board, from the listing photo)
