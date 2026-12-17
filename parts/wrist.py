"""Wrist parts, J4 output to J6 motor.

Assembly order (Option A: U-bracket J4-J5 + U-bracket J5-J6 with 608 bearing):
1. j5_bracket: slide its two legs down onto the dovetails of the turning forearm body's upper end (4 x M3 into nuts each side).
   The cable for J5 comes up through the body's end and the slot in the bracket's floor; plug its bent head in from below.
2. Spring the bracket walls ~1 mm and seat the J5 motor (its rotor stands 1 mm proud; owner: no entry channel);
   bolt -Y stator (6 x M3) and +Y rear cap (4 x M3).
3. Sit j5_spacer (loose, no screws of its own) on the J5 output, inside the -Y wall's hole; its three lugs drop into the rotor's three pockets.
4. Press 608 bearing (8x22x7) into j6_carrier's +Y leg bore (against outer 0.9 mm lip), then the pivot sleeve into the 608 from inside, collar against the inner race; bolt J6 motor onto bridge.
5. Slide j6_carrier straight down (+Z -> -Z) over spacer (-Y); the sleeve's collar passes the +Y wall's flat outside face.
6. One M3x8 cap screw from +Y outside through the sleeve into the wall's insert (head sunk in the sleeve, no washer); 6 long M3 screws (heads sunk in the leg's outside face) through -Y leg + spacer into J5 output.
"""

import math

from build123d import Box, Circle, Face, Line, Plane, Polygon, Pos, Rot, ThreePointArc, Wire, extrude, loft, offset

import fasteners as F
from parts import links as K
import params as P
import lib.robstride_rs00 as RS00

Y_NEG = P.J5_STATOR_Y  # -25.55, J5 stator front face (the output side)
Y_POS = Y_NEG + P.RS00_BODY_L  # +25.55, J5 rear cap

# --- J5 U-bracket (frame: z = 0 at the J4 rotor face, J5 axis along Y at z = J4_TO_J5)
# Owner, 2026-12-06: both walls 7.5 mm (were 8 and 7), heads sunk 3.0, so M3x8 fits J5's front face and its rear cap alike:
# 4.5 mm of wall under the head, 3.5 mm in thread (rear thread 3.9 deep: M3x6 was 0.8 short there, M3x8 bottomed).
# J5's body is centred (owner, 2026-12-09), so both walls' outer faces are at 33.05, level with the legs under them.
WALL_T = 7.5  # -Y wall on J5's front face
WALL_POS_T = 7.5  # +Y wall on J5's rear cap (7 before: owner, 2026-11-29, level with the leg under it)
BR_LOBE = P.RS00_R + P.WALL  # 32.5, wall lobe radius (owner, 2026-12-16: 4 mm outside the motor, as the J2 / J3 plates' round ends are; 28.5 before). The walls widen from the 57 mm floor to it
BR_BLEND_H = 6.0  # height over which the floor's underside opens out from the body's section (the walls' outer faces are 5.55 out)
BR_EDGE_BEVEL = 1.0  # 45 deg bevel round the outer outline of each wall
BR_LEG_OUT = K.FA_BODY_W / 2 + K.ROLL_LEG_T  # 33.05: outer face of the two legs on the 55 mm forearm body, level with both walls (28.5 on the 46 mm body)
PLUG_SLOT_W = 2 * P.PLUG_HALF_W + 4.0  # 20: slot through the floor for J5's bent plug, across the forearm
PLUG_SLOT_END = 2.0  # the slot runs this far past the plug's far edge, and as far the other way (owner: centred, as long as needed)
PLUG_SLOT_R = 3.0  # its corner radius
BR_IN_FILLET = 2.5  # wall-to-base fillet on the motor side (the J5 barrel is 3 mm above the base)
# Rest blocks (owner, 2026-12-16): a block on each wall's round end, on the side that faces the upper arm (+X at q4 = 0).
# Folded onto the upper arm (q3 = 180) the two blocks land on the J2 plates' round ends, so the forearm lies level: the
# J5 joint rests on the J2 plates, printed part on printed part. (2026-12-13 .. 15 a TPU ring on the J5 barrel did this,
# on the J2 motor; owner: no rubber, and it had to be turned by hand to face the upper arm.)
BLOCK_HALF = 8.0  # half length along the forearm; the face is flat and meets the plate's round end along a line

# --- J6 carrier (frame: J5 axis along Y through the origin, tool axis = +Z)
LEG_T = 8.0  # 8 mm legs (fits 7 mm wide 608 bearing + 0.9 mm outer retention lip)
CA_X = 22.0  # half width, and radius of the leg lobes
CA_GAP = P.RUN_CLEAR
J6_SEAT_R = 23.0  # EL05 body radius (46 mm OD)
# Rest tab (owner, 2026-12-15 / 16): one strap off the bridge's end, toward the upper arm (+X), between the J2 plates: level
# with the bridge and as thick, then bent 45 deg down to the J2 motor's barrel, which cuts its end. In the rest pose the J2
# axis is at x = ELBOW_OFFSET, z = 0 of this frame, so the tool's weight (q5 > 0) presses the tab on.
# Every point of it is TAB_Z0 or more along the tool axis, so at q5 = 90 it lies beside the forearm, RUN_CLEAR off it: that
# sets how far out the bend is. (A 45 deg block straight from the bridge's end landed higher on the motor and looked
# better, but met the bracket's floor at q5 = 80: the top-down pick in sim/ needs more.)
# No sharp inside corner (owner: stress points): the bend is two arcs about one centre, and the strap's sides run into the
# bridge's end face through TAB_ROOT_R fillets.
TAB_Z0 = K.FA_BODY_T / 2 + P.RUN_CLEAR  # 25.5
TAB_BEND_R = 6.0  # inside radius of the bend; outside it is this + the bridge's thickness
TAB_ROOT_R = 6.0  # fillet, seen from above, between the strap's sides and the bridge's end face
TAB_Y = (-12.0, 12.0)  # 24 mm wide, centred; a plug on J2's port that faces away from the arm is at y 20.6 .. 25.8
CA_Y_NEG = Y_NEG - WALL_T - CA_GAP  # -34.55, inner face of the drive leg
CA_Y_POS = Y_POS + WALL_POS_T + CA_GAP  # +34.55, inner face of the bearing leg
# Screw holes, cap-head recesses and the insert bore take their sizes from fasteners.py (owner, 2026-12-04: M3 holes 3.1, heads 5.8, insert bore 3.8).
J5_WALL_SINK = 3.0  # J5's stator and rear-cap screws' heads are sunk this deep (flush), not F.M3.sink (3.2): 4.5 mm of wall under them; it sets how far the screws reach

# --- J5 pivot: the common sleeve, links.pivot_sleeve (owner, 2026-12-09; its 8.2 mm OD, 6.7 mm in the bearing and 0.4 mm lead-in were this
# file's, printed and tested). It sits on the +Y wall's outside face; its collar stands where the bracket's 12 mm boss did.
# M3 heat-set insert for the sleeve's screw, pressed into that face, in a bore right through the 7.5 mm wall.
J5_PIVOT_INSERT_L = 5  # owner, 2026-12-07: all inserts 5 mm


def _arc(cx, cy, r):
    """Points round a circle, every 5 deg (parts/shoulder.py draws the fork's outline with it)."""
    return [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in range(0, 360, 5)]


def _fillet_x(hx, y, z, r, sy, sz):
    """Concave fillet along X in the corner at (y, z); (sy, sz) point into the open side."""
    block = Pos(0, y + sy * r / 2, z + sz * r / 2) * Box(2 * hx, r, r)
    return block - K._cyl_x(r, -hx - 1, hx + 1, y + sy * r, z + sz * r)


def _j5_stator_seats():
    """J5 stator front: 6 x M3 on a 50 mm circle (turned with the motor by J5_CLOCK), heads sunk J5_WALL_SINK into the -Y wall's outside face."""
    y = Y_NEG - WALL_T + J5_WALL_SINK
    angles = [math.radians(60 * k + P.J5_CLOCK) for k in range(6)]
    return [K._seat_y(25 * math.cos(t), y, P.J4_TO_J5 + 25 * math.sin(t), -1) for t in angles]


def _j5_rear_seats():
    """J5 rear cap: 4 x M3 on a 38 mm circle (turned with the motor), heads sunk J5_WALL_SINK into the +Y wall's outside face."""
    y = Y_POS + WALL_POS_T - J5_WALL_SINK
    angles = [math.radians(45 + 90 * k + P.J5_CLOCK) for k in range(4)]
    return [K._seat_y(19 * math.cos(t), y, P.J4_TO_J5 + 19 * math.sin(t), 1) for t in angles]


def _j5_pivot_mouth(z):
    """Mouth of the insert for the pivot sleeve's screw: the +Y wall's outside face, on the J5 axis (z = J4_TO_J5 in the bracket's frame, 0 in the J5 output frame)."""
    return K._seat_y(0, Y_POS + WALL_POS_T, z, 1)


def _j5_pivot_seat():
    """Seat of the sleeve screw's head (J5 output frame)."""
    return K.pivot_sleeve_seat(_j5_pivot_mouth(0.0).position.Y)


def _j5_rotor_seats():
    """J5 rotor: 6 long M3 through the carrier's drive leg and the loose spacer, heads sunk F.M3.sink into the leg's outside face (J5 output frame)."""
    y = CA_Y_NEG - LEG_T + F.M3.sink
    angles = [math.radians(30 + 60 * k) for k in range(6)]
    return [K._seat_y(13.5 * math.cos(t), y, 13.5 * math.sin(t), -1) for t in angles]


def _j6_rear_seats():
    """J6 rear cap: 4 x M3 on a 38.5 mm circle at 37 deg, up through the carrier's bridge, heads sunk F.M3.sink into its underside."""
    zb0 = P.J6_FACE_Z - P.EL05_BODY_L - P.J6_BRIDGE_T
    angles = [math.radians(37 + 90 * k) for k in range(4)]
    return [F.seat((19.25 * math.cos(t), 19.25 * math.sin(t), zb0 + F.M3.sink), (0, 0, -1)) for t in angles]


def j5_bracket():
    """One part (owner, 2026-11-22): the U round the J5 motor and the two legs that hold it on the
    forearm's turning body. Frame: the body's end face at z = 0, J5 axis along Y at z = J4_TO_J5.
    A floor on the body's end, a wall on each end of the J5 motor, and under the floor a leg on each
    of the body's Y faces (dovetail pin + 4 x M3, links.add_roll_legs). J5 is turned a quarter turn,
    so one plug points down: a slot through the floor, centred, takes the bent plug's head, and its
    cable drops through the middle into the body. Printed on its side, lid face up.

    Built as two crossed extrusions so every edge is a clean line or arc:
    the U seen along X (inside fillets) and the outline seen along Y (round end about the
    J5 axis, one arc each side from it down to the legs' top corners). The walls' outer
    faces are level with the legs' (owner, 2026-12-09), so the ends are not cut.
    """
    a, top = P.J4_TO_J5, P.WRIST_FLOOR_T
    y_in, y_out = Y_NEG, Y_NEG - WALL_T
    yp_in, yp_out = Y_POS, Y_POS + WALL_POS_T
    z0, z1, r = 0.0, a + BR_LOBE + 1, BR_IN_FILLET
    # Legs and walls are level (J5's body centred, owner 2026-12-09), so the U's outside lower corners are square; a 45 deg cut returns only if a wall is set to stand outside its leg.
    cn, cp = (v if v > 1e-6 else 0.0 for v in (-BR_LEG_OUT - y_out, yp_out - BR_LEG_OUT))
    # U profile in (y, z)
    pts = [(y_out + cn, z0), (yp_out - cp, z0), (yp_out, z0 + cp), (yp_out, z1), (yp_in, z1)]
    pts += [(yp_in - r + r * math.cos(math.radians(t)), top + r + r * math.sin(math.radians(t))) for t in range(0, -91, -10)]
    pts += [(y_in + r + r * math.cos(math.radians(t)), top + r + r * math.sin(math.radians(t))) for t in range(-90, -181, -10)]
    pts += [(y_in, z1), (y_out, z1), (y_out, z0 + cn)]
    pts = [q for i, q in enumerate(pts) if q != pts[i - 1]]  # a cut of zero length leaves the same point twice
    u_shape = Rot(0, 0, 90) * K._prism(Polygon(*pts, align=None), -BR_LOBE - 1, BR_LOBE + 1)
    # Outline in (x, z) (owner, 2026-12-16): the round end about the J5 axis and, from where it ends, one arc each side down
    # to the top corner of the legs (the dovetail blocks under the floor), tangent to the round end and to the leg's side
    # face: no straight side, no corner. Drawn as one wire. (Before: straight 57 mm sides, the two lower corners chamfered
    # in to the body's width, then with the 32.5 mm round end straight tapers up to it.)
    w = K.J4_JOINT_X  # 24: the legs' half width = the body's
    rho = (w**2 + a**2 - BR_LOBE**2) / (2 * (BR_LOBE - w))  # 70.6: the side arcs' radius, centre at (+/-(w + rho), 0)
    k = BR_LOBE / (BR_LOBE + rho)
    tx, tz = k * (w + rho), a - k * a  # (29.8, 28.1): where a side arc leaves the round end, on the line between the two centres
    a_mid = (math.pi + math.atan2(tz, tx - (w + rho))) / 2.0  # half way along a side arc, seen from its centre
    mx, mz = w + rho + rho * math.cos(a_mid), rho * math.sin(a_mid)
    outline = Face(Wire([
        ThreePointArc((w, z0), (mx, mz), (tx, tz)), ThreePointArc((tx, tz), (0, a + BR_LOBE), (-tx, tz)),
        ThreePointArc((-tx, tz), (-mx, mz), (-w, z0)), Line((-w, z0), (w, z0)),
    ]))
    # Limit by the outline, with a 45 deg bevel round the outer outline of each wall (sides and lobe).
    c = BR_EDGE_BEVEL
    full, small = outline, offset(outline, amount=-c).faces()[0]
    cap_neg = Pos(0, y_out + c, 0) * Rot(90, 0, 0) * loft([full, Pos(0, 0, c) * small])
    cap_pos = Pos(0, yp_out, 0) * Rot(90, 0, 0) * loft([small, Pos(0, 0, c) * full])
    part = u_shape & (K._prism(outline, y_out + c, yp_out - c) + cap_neg + cap_pos)
    # Owner, 2026-11-29: the floor blends onto the 55 mm body all round. Its underside starts on the body's own section
    # (55 x 55, R6 corners) and opens out at 45 deg, corners and all, up to the walls' outer faces. Only the two legs'
    # width runs straight down past it.
    h = BR_BLEND_H
    # Owner, 2026-12-02: the body's end is 48 x 55 with square corners (its seat), so the blend is a plain mitred one.
    body = K.Rectangle(K.FA_BODY_T, K.FA_BODY_W).faces()[0]
    wide = Pos(0, 0, h) * K.Rectangle(K.FA_BODY_T + 2 * h, K.FA_BODY_W + 2 * h).faces()[0]
    slab = Pos(0, 0, h / 2) * Box(200, 200, h)
    column = part & (Pos(0, 0, h / 2) * Box(2 * K.J4_JOINT_X, 200, h))  # above each leg: kept as it was
    part = part - (slab - loft([body, wide])) + column
    part = K.add_roll_legs(part, K.J4_JOINT_OV, foot=False)
    # The walls' 1 mm edge bevel also runs along their lower edge, which would leave a V groove across the top of each leg
    # (owner, 2026-11-29: wall and leg one flat face). Over the legs' width the walls' outer layer is the unbevelled outline
    # up to 2c: that fills the groove and the end of the slanted foot edge's bevel, which reaches 0.41 mm inside the legs'
    # width up to z = c * sqrt(2) and left a pocket at each leg's top corner (owner, 2026-12-09).
    for wall in (y_out, yp_out):
        sgn = 1 if wall > 0 else -1
        part = part + (K._prism(outline, wall - sgn * c, wall) & (Pos(0, wall - sgn * c / 2, z0 + c) * Box(2 * K.J4_JOINT_X, c, 2 * c)))
    # Legs and walls are level now; this only acts if a leg is set to stand outside its wall again (45 deg chamfer above it).
    for wall, leg in ((y_out, -BR_LEG_OUT), (yp_out, BR_LEG_OUT)):
        if abs(leg) > abs(wall) + 1e-6:
            wedge = Polygon((wall, z0), (leg, z0), (wall, z0 + abs(leg) - abs(wall)), align=None)
            part = part + extrude(Plane.YZ * wedge, K.J4_JOINT_X, both=True)
    # (The fillet each side of a leg under the walls, owner 2026-11-29, went with the 57 mm floor: the outline now meets the legs' side faces.)
    # Owner, 2026-12-16: the walls' edge bevel carries on round the legs, so each outer face (wall and leg, one plane) has
    # one bevel all round its outline: round end, side arcs, the leg's two sides and its rounded lower end.
    ov, rc = K.J4_JOINT_OV, K.PLATE_CORNER_R
    d = rc * (1 - math.sqrt(0.5))  # a lower corner's arc, half way round, is this far in from the corner along x and z
    whole = Face(Wire([
        Line((w, -ov + rc), (w, z0)), ThreePointArc((w, z0), (mx, mz), (tx, tz)), ThreePointArc((tx, tz), (0, a + BR_LOBE), (-tx, tz)),
        ThreePointArc((-tx, tz), (-mx, mz), (-w, z0)), Line((-w, z0), (-w, -ov + rc)), ThreePointArc((-w, -ov + rc), (-w + d, -ov + d), (-w + rc, -ov)),
        Line((-w + rc, -ov), (w - rc, -ov)), ThreePointArc((w - rc, -ov), (w - d, -ov + d), (w, -ov + rc)),
    ]))
    inner = offset(whole, amount=-c).faces()[0]
    part = part & (
        K._prism(whole, y_out + c, yp_out - c)
        + Pos(0, y_out + c, 0) * Rot(90, 0, 0) * loft([whole, Pos(0, 0, c) * inner])
        + Pos(0, yp_out, 0) * Rot(90, 0, 0) * loft([inner, Pos(0, 0, c) * whole])
    )
    # Slot through the floor for the plug that points down. The plug sits y_a .. y_b along J5's axis;
    # the slot is centred on the floor and long enough to reach PLUG_SLOT_END past it.
    y_b = Y_NEG - RS00.CONNECTOR_SHROUD_Z_MIN  # 22.4: far edge of the plug's shroud (y_a = 16.1)
    half_l = y_b + PLUG_SLOT_END
    part = part - extrude(K.RectangleRounded(PLUG_SLOT_W, 2 * half_l, PLUG_SLOT_R), top + 1)  # from the floor's underside up: the legs below are not cut
    # Rest blocks: from inside each wall's round end out to where the J2 plates' round end stands in the rest pose.
    x_face = P.ELBOW_OFFSET - K.R_LOBE  # 34.0: RUN_CLEAR outside the walls' round end
    for wa, wb in ((y_out, y_in), (yp_in, yp_out)):
        part = part + Pos(x_face / 2, (wa + wb) / 2, a) * Box(x_face, abs(wb - wa), 2 * BLOCK_HALF)
    part = part - K._cyl_y(19.0, y_in + 1, y_out - 1, 0, a)  # the spacer passes through here
    for st in _j5_stator_seats():  # through the wall to 1 mm past the stator face, counterbore to 1 mm past the outside face
        part = part - st * F.clearance(F.M3, WALL_T - J5_WALL_SINK + 1) - st * F.counterbore(F.M3, sink=J5_WALL_SINK)
    for st in _j5_rear_seats():
        part = part - st * F.clearance(F.M3, WALL_POS_T - J5_WALL_SINK + 1) - st * F.counterbore(F.M3, sink=J5_WALL_SINK)
    # M3 heat-set insert for the pivot sleeve's screw: through bore, to 1 mm past the wall's inside face
    part = part - _j5_pivot_mouth(a) * F.insert_bore(J5_PIVOT_INSERT_L, open_to=WALL_POS_T + 1)
    return part


def _rest_tab(zb1):
    """The rest tab of j6_carrier (J5 output frame; the bridge's top face is zb1). See TAB_Z0."""
    t, ri = P.J6_BRIDGE_T, TAB_BEND_R
    zb0, ro, h = zb1 - t, ri + t, math.sqrt(0.5)
    # The strap's lower 45 deg face is the line x + z = low; it meets the J2 motor's barrel at z = TAB_Z0, its lowest point.
    low = P.ELBOW_OFFSET - math.sqrt(P.RS10P_R**2 - TAB_Z0**2) + TAB_Z0  # 79.3
    cx, cz = low - ri / h - zb0 + ri, zb0 - ri  # the bend's centre: ri under the bridge's underside, ri off the lower face
    m = (math.cos(math.radians(67.5)), math.sin(math.radians(67.5)))  # half way round the bend, seen from its centre
    far = P.ELBOW_OFFSET  # inside the barrel: it cuts the strap off before that
    x_in = CA_X - 3.0  # the strap starts inside the bridge
    profile = Face(Wire([
        Line((x_in, zb0), (cx, zb0)), ThreePointArc((cx, zb0), (cx + ri * m[0], cz + ri * m[1]), (cx + ri * h, cz + ri * h)),
        Line((cx + ri * h, cz + ri * h), (far, low - far)), Line((far, low - far), (far, low + t / h - far)), Line((far, low + t / h - far), (cx + ro * h, cz + ro * h)),
        ThreePointArc((cx + ro * h, cz + ro * h), (cx + ro * m[0], cz + ro * m[1]), (cx, zb1)), Line((cx, zb1), (x_in, zb1)), Line((x_in, zb1), (x_in, zb0)),
    ]))
    tab = K._prism(profile, *TAB_Y)
    r = TAB_ROOT_R
    for y, sy in ((TAB_Y[0], -1), (TAB_Y[1], 1)):  # root fillets, seen from above: the strap's side into the bridge's flat end face
        corner = Pos(CA_X + r / 2 - 0.5, y + sy * r / 2, (zb0 + zb1) / 2) * Box(r + 1.0, r, t)  # 1 mm into the bridge
        tab = tab + (corner - Pos(CA_X + r, y + sy * r, 0) * K._cyl_z(r, zb0 - 1, zb1 + 1))
    return tab - K._cyl_y(P.RS10P_R, TAB_Y[0] - r - 1, TAB_Y[1] + r + 1, P.ELBOW_OFFSET, 0.0)  # the J2 motor's barrel in the rest pose


def j6_carrier():
    """U on J5's output: a leg each side of the bracket, the bridge J6's rear cap bolts to, and the rest tab under the bridge
    (_rest_tab). Frame: J5 axis along Y through the origin, tool axis +Z. Printed bridge down."""
    zb0 = P.J6_FACE_Z - P.EL05_BODY_L - P.J6_BRIDGE_T  # underside of the bridge
    zb1 = zb0 + P.J6_BRIDGE_T  # J6 rear cap sits here
    y_lo, y_hi = CA_Y_NEG - LEG_T, CA_Y_POS + LEG_T
    part = Pos(0, (y_lo + y_hi) / 2, (zb0 + zb1) / 2) * Box(2 * CA_X, y_hi - y_lo, zb1 - zb0)
    leg = Pos(0, zb1 / 2) * K.Rectangle(2 * CA_X, zb1) + Circle(CA_X)
    for y_in, s, r in ((CA_Y_NEG, -1, 1.5), (CA_Y_POS, 1, 4.0)):  # inside fillet: what fits each side
        part = part + K._prism(leg, y_in, y_in + s * LEG_T)
        part = part + _fillet_x(CA_X, y_in, zb0, r, -s, -1)
        d = 6.0 * math.sqrt(2)  # outside corner of the U, 45 deg like the J4 joint
        part = part - Pos(0, y_in + s * LEG_T, zb1) * Rot(45, 0, 0) * Box(2 * CA_X + 2, d, d)
    # The bridge's top edge is rounded on the side away from the upper arm only: on the +X side the rest tab leaves a flat end
    # face, which its root fillets run into (2026-12-16; both edges were rounded, and a fillet against a rounded edge does not close).
    part = K._round_corners(part, [(-CA_X, zb1, -1, 1)])
    part = part + _rest_tab(zb1)
    # Round seat under the J6 motor: same diameter as the EL05 body, so its rear face lands fully and flush.
    part = part + K._cyl_z(J6_SEAT_R, zb0, zb1)
    for st in _j5_rotor_seats():  # through the leg to 1 mm past its inside face, counterbore to 1 mm past the outside face
        part = part - st * F.clearance(F.M3, LEG_T - F.M3.sink + 1) - st * F.counterbore(F.M3)
    # 608 bearing bore (22 mm OD x 7 mm W) from inside, leaving 0.9 mm outer retention lip (18 mm opening)
    part = part - K._cyl_y(11.1, CA_Y_POS - 1, CA_Y_POS + 7.1, 0, 0)
    part = part - K._cyl_y(9.0, CA_Y_POS + 6.5, y_hi + 1, 0, 0)
    for st in _j6_rear_seats():  # through the bridge to 1 mm past its top, counterbore to the underside
        part = part - st * F.clearance(F.M3, P.J6_BRIDGE_T - F.M3.sink + 1) - st * F.counterbore(F.M3, above=0.0)
    return part


def j5_spacer():
    """Loose pass-through disc clamped between the J5 rotor and the carrier's drive leg (no screws of its own).

    Three lugs on its rotor side drop into the RS00 rotor's three relief pockets (links.rs00_rotor_lugs), so
    the disc is centred and clocked before the screws go in. It fits in 3 of the 6 screw positions.
    """
    y_rotor = Y_NEG - P.RS00_ROTOR_H
    y_end = CA_Y_NEG  # fills the gap to the drive leg (owner, 2026-12-09: no pull-in; it was drawn 0.3 short)
    part = K._cyl_y(17.0, y_rotor, y_end, 0, 0)
    part = K.rs00_rotor_lugs(part, Pos(0, y_rotor, 0) * Rot(90, 0, 0))  # motor +Z -> -Y: its X and Y are this frame's X and Z
    for st in _j5_rotor_seats():
        part = part - K._cyl_y(F.M3.clear_d / 2, y_rotor + K.LUG_H + 1, y_end - 1, st.position.X, st.position.Z)
    return part


def j5_pivot_sleeve():
    """The common pivot sleeve (links.pivot_sleeve) on the bracket's +Y wall, in the J5 output frame."""
    return K.pivot_sleeve(_j5_pivot_mouth(0.0).position.Y)  # on the wall's outside face, over the insert's mouth


def j5_bracket_parts() -> list:
    """In the wrist frame L4 (fixed to J5's body): the turning forearm body's upper end face."""
    return [("wrist_j5_bracket", j5_bracket(), "DarkOrange")]


def j6_carrier_parts() -> list:
    """In the J5 output frame."""
    return [
        ("wrist_j6_carrier", j6_carrier(), "Goldenrod"),
        ("wrist_j5_spacer", j5_spacer(), "Peru"),
        ("wrist_j5_pivot_sleeve", j5_pivot_sleeve(), "DarkOrange"),
    ]


def j5_bracket_joints() -> list:
    """Every screw of j5_bracket_parts(), in its frame. The leg screws go into the nuts in the forearm body (links)."""
    return [
        K.roll_leg_joint("j5_bracket_legs", "wrist_j5_bracket", K.J4_JOINT_OV, Pos(0, 0, 0)),
        F.Joint(name="j5_stator", size=F.M3, length=8, seats=tuple(_j5_stator_seats()), into="thread:rs00 stator_front", head_part="wrist_j5_bracket"),
        F.Joint(name="j5_rear", size=F.M3, length=8, seats=tuple(_j5_rear_seats()), into="thread:rs00 stator_rear", head_part="wrist_j5_bracket"),
    ]


def j6_carrier_joints() -> list:
    """Every screw of j6_carrier_parts(), in its frame. The sleeve's screw goes into the insert in the bracket's +Y wall."""
    head, mouth = _j5_pivot_seat(), _j5_pivot_mouth(0.0)
    return [
        F.Joint(name="j5_rotor", size=F.M3, length=16, seats=tuple(_j5_rotor_seats()), into="thread:rs00 rotor", head_part="wrist_j6_carrier"),  # j5_spacer fills the gap: nothing for the screws to close (owner, 2026-12-09)
        F.Joint(name="j5_pivot", size=F.M3, length=8, seats=(head,), into=f"insert:{J5_PIVOT_INSERT_L}", head_part="wrist_j5_pivot_sleeve", grip=head.position.Y - mouth.position.Y),
        F.Joint(name="j6_rear", size=F.M3, length=8, seats=tuple(_j6_rear_seats()), into="thread:el05 stator_rear", head_part="wrist_j6_carrier"),
    ]
