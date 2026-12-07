"""Wrist parts, J4 output to J6 motor.

Assembly order (Option A: U-bracket J4-J5 + U-bracket J5-J6 with 608 bearing):
1. j5_bracket: slide its two legs down onto the dovetails of the turning forearm body's upper end (4 x M3 into nuts each side).
   The cable for J5 comes up through the body's end and the slot in the bracket's floor; plug its bent head in from below.
2. Spring the bracket walls ~1 mm and seat the J5 motor (its rotor stands 1 mm proud; owner: no entry channel);
   bolt -Y stator (6 x M3) and +Y rear cap (4 x M3).
3. Sit j5_spacer (loose, no screws of its own) on the J5 output, inside the -Y wall's hole; its three lugs drop into the rotor's three pockets.
4. Press 608 bearing (8x22x7) into j6_carrier's +Y leg bore (against outer 0.9 mm lip); bolt J6 motor onto bridge.
5. Slide j6_carrier straight down (+Z -> -Z) over spacer (-Y) and +Y standoff boss.
6. Press the 8.2 mm sleeve into the 608 inner race from +Y outside, up to the boss, and fix it with one M3 cap screw (head flush in the sleeve, no washer); 6 long M3 screws (heads sunk in the leg's outside face) through -Y leg + spacer into J5 output.
"""

import math

from build123d import Box, Circle, Cone, Plane, Polygon, Pos, Rot, extrude, fillet, loft, offset

import fasteners as F
from parts import links as K
import params as P
import lib.robstride_rs00 as RS00

Y_NEG = P.J5_STATOR_Y  # -25.05, J5 stator front face (the output side)
Y_POS = Y_NEG + P.RS00_BODY_L  # +26.05, J5 rear cap

# --- J5 U-bracket (frame: z = 0 at the J4 rotor face, J5 axis along Y at z = J4_TO_J5)
# Owner, 2026-12-06: both walls 7.5 mm (were 8 and 7), heads sunk 3.0, so M3x8 fits J5's front face and its rear cap alike:
# 4.5 mm of wall under the head, 3.5 mm in thread (rear thread 3.9 deep: M3x6 was 0.8 short there, M3x8 bottomed).
# The walls' outer faces are no longer level with the legs under them: -Y 0.5 mm inside, +Y 0.5 mm outside.
WALL_T = 7.5  # -Y wall on J5's front face
WALL_POS_T = 7.5  # +Y wall on J5's rear cap (7 before: owner, 2026-11-29, level with the leg under it)
BR_LOBE = P.WRIST_BRACKET_HX  # 28.5, wall lobe radius (J5 stator bolts on r = 25: 0.6 mm rim outside their 5.8 mm recesses)
BR_BASE_HX = P.WRIST_BRACKET_HX  # floor half width: same 57 mm as the walls, straight sides
# Owner, 2026-11-29: the floor's two lower edges along the body chamfer onto the 55 mm body (45 deg, from the 57 mm sides in to
# the body's own faces). Before: rounded in to the legs' width, which left the body's end face showing beside the legs.
BR_FOOT_CHAMFER = BR_BASE_HX - K.FA_BODY_T / 2  # 4.5 on the 48 mm body (1.0 on the 55 mm one)
BR_NECK_R = 3.0  # fillet between each leg's side faces and the blend under the walls
BR_BLEND_H = 6.0  # height over which the floor's underside opens out from the body's section (the walls' outer faces are 5.55 out)
BR_EDGE_BEVEL = 1.0  # 45 deg bevel round the outer outline of each wall
BR_LEG_OUT = K.FA_BODY_W / 2 + K.ROLL_LEG_T  # 33.05: outer face of the two legs on the 55 mm forearm body, level with both walls (28.5 on the 46 mm body)
PLUG_SLOT_W = 2 * P.PLUG_HALF_W + 4.0  # 20: slot through the floor for J5's bent plug, across the forearm
PLUG_SLOT_END = 2.0  # the slot runs this far past the plug's far edge, and as far the other way (owner: centred, as long as needed)
PLUG_SLOT_R = 3.0  # its corner radius
BR_IN_FILLET = 2.5  # wall-to-base fillet on the motor side (the J5 barrel is 3 mm above the base)

# --- J6 carrier (frame: J5 axis along Y through the origin, tool axis = +Z)
LEG_T = 8.0  # 8 mm legs (fits 7 mm wide 608 bearing + 0.9 mm outer retention lip)
CA_X = 22.0  # half width, and radius of the leg lobes
CA_GAP = P.RUN_CLEAR
J6_SEAT_R = 23.0  # EL05 body radius (46 mm OD)
CA_Y_NEG = Y_NEG - WALL_T - CA_GAP  # -34.05, inner face of the drive leg
CA_Y_POS = Y_POS + WALL_POS_T + CA_GAP  # +35.05, inner face of the bearing leg
SPACER_SHORT = 0.3  # the screws pull the drive leg in by this much
# Screw holes, cap-head recesses and the insert bore take their sizes from fasteners.py (owner, 2026-12-04: M3 holes 3.1, heads 5.8, insert bore 3.8).
J5_WALL_SINK = 3.0  # J5's stator and rear-cap screws' heads are sunk this deep (flush), not F.M3.sink (3.2): 4.5 mm of wall under them; it sets how far the screws reach

# --- J5 spacer lugs, in the RS00 rotor's three relief pockets (outline and depth: lib/robstride_rs00.py)
LUG_CLEAR = 0.2  # all round, against the pocket's outline
LUG_H = 2.0  # pocket is 3.3 deep: the disc's face seats on the rotor, not the lugs

# --- J5 pivot sleeve (608 inner race: 8.0 bore, 7 wide)
SLEEVE_R = 4.1  # 8.2 mm OD (owner): press fit in the inner race
SLEEVE_L = 6.7  # from the boss to 0.3 short of the bearing's outer face
SLEEVE_LEAD_IN = 0.4  # 45 deg, at the boss end
# M3 heat-set insert for the sleeve's screw, pressed into the boss's end, in a bore right through boss and wall (as before
# 2026-12-04, now 3.8 mm). 8.5 mm of plastic along it (an 8 mm insert would fit; see below).
J5_PIVOT_INSERT_L = 5  # owner, 2026-12-07: all inserts 5 mm (8 before); the bore still runs right through the 8.5 mm of boss and wall
SLEEVE_HEAD_H = 3.0  # recess for the M3 cap head (5.5 dia x 3): head flush, not F.M3.sink (3.2); it sets how far the screw reaches


def _arc(cx, cy, r):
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
    """Mouth of the insert for the pivot sleeve's screw: the end of the bracket's boss, on the J5 axis (z = J4_TO_J5 in the bracket's frame, 0 in the J5 output frame)."""
    return K._seat_y(0, CA_Y_POS, z, 1)


def _j5_pivot_seat():
    """Seat of the sleeve screw's head, SLEEVE_HEAD_H below the sleeve's outer end (J5 output frame)."""
    return K._seat_y(0, CA_Y_POS + SLEEVE_L - SLEEVE_HEAD_H, 0, 1)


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
    the U seen along X (inside fillets) and the outline seen along Y (round lobe about the
    J5 axis, straight 57 mm sides, the two lower corners rounded in to the legs' width). The ends are
    cut at 45 deg down to the legs' outer faces.
    """
    a, top = P.J4_TO_J5, P.WRIST_FLOOR_T
    y_in, y_out = Y_NEG, Y_NEG - WALL_T
    yp_in, yp_out = Y_POS, Y_POS + WALL_POS_T
    z0, z1, r = 0.0, a + BR_LOBE + 1, BR_IN_FILLET
    # The legs now stand outside the walls (0.45 mm on -Y, 1.45 mm on +Y), so the 45 deg cuts on the U's outside lower corners are gone.
    cn, cp = max(0.0, -BR_LEG_OUT - y_out), max(0.0, yp_out - BR_LEG_OUT)
    # U profile in (y, z)
    pts = [(y_out + cn, z0), (yp_out - cp, z0), (yp_out, z0 + cp), (yp_out, z1), (yp_in, z1)]
    pts += [(yp_in - r + r * math.cos(math.radians(t)), top + r + r * math.sin(math.radians(t))) for t in range(0, -91, -10)]
    pts += [(y_in + r + r * math.cos(math.radians(t)), top + r + r * math.sin(math.radians(t))) for t in range(-90, -181, -10)]
    pts += [(y_in, z1), (y_out, z1), (y_out, z0 + cn)]
    pts = [q for i, q in enumerate(pts) if q != pts[i - 1]]  # a cut of zero length leaves the same point twice
    u_shape = Rot(0, 0, 90) * K._prism(Polygon(*pts, align=None), -BR_LOBE - 1, BR_LOBE + 1)
    # Outline in (x, z)
    # (historic) Lower corners were rounded with BR_FOOT_R, like the J4 end piece's plate (owner, 2026-11-22: clean up the
    # corner; this replaces a cone on the floor's four corners, which met the 45 deg end cuts in facets).
    fc = BR_FOOT_CHAMFER
    hull = K._hull(_arc(0, a, BR_LOBE) + [(sx * (BR_BASE_HX - fc), z0) for sx in (-1, 1)] + [(sx * BR_BASE_HX, z0 + fc) for sx in (-1, 1)])
    outline = Polygon(*hull, align=None) + Pos(0, a) * Circle(BR_LOBE)
    # Limit by the outline, with a 45 deg bevel round the outer outline of each wall (sides and lobe).
    c = BR_EDGE_BEVEL
    full, small = outline.faces()[0], offset(outline, amount=-c).faces()[0]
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
    # The walls' 1 mm edge bevel also ran along their lower edge, which left a V groove across the top of each leg:
    # filled over the legs' width, so wall and leg are one flat face (owner, 2026-11-29: level).
    for wall in (y_out, yp_out):
        sgn = 1 if wall > 0 else -1
        part = part + Pos(0, wall - sgn * c / 2, z0 + c / 2) * Box(2 * K.J4_JOINT_X, c, c)
    # Legs and walls are level now; this only acts if a leg is set to stand outside its wall again (45 deg chamfer above it).
    for wall, leg in ((y_out, -BR_LEG_OUT), (yp_out, BR_LEG_OUT)):
        if abs(leg) > abs(wall) + 1e-6:
            wedge = Polygon((wall, z0), (leg, z0), (wall, z0 + abs(leg) - abs(wall)), align=None)
            part = part + extrude(Plane.YZ * wedge, K.J4_JOINT_X, both=True)
    # Owner, 2026-11-29: fillet in the inside corner each side of a leg, where its side face meets the 45 deg blend under
    # the wall. Seen square on the wall it is an arc of BR_NECK_R from the leg's side to the blend's top edge; it is a plain
    # prism along Y (an edge fillet between those two faces fails in the kernel), so it runs back into the blend.
    w, r = K.J4_JOINT_X, BR_NECK_R
    for wall in (y_out, yp_out):
        zc = z0 + abs(wall) - K.FA_BODY_W / 2  # where the blend meets this wall's outer face
        arc = [(w + r - r * math.cos(math.radians(t)), zc - r + r * math.sin(math.radians(t))) for t in range(0, 91, 10)]
        for sx in (-1, 1):
            pts_f = [(sx * x, z) for x, z in [(w, zc)] + arc]
            fill = Polygon(*(pts_f if sx > 0 else pts_f[::-1]), align=None)  # same winding both sides: it decides which way the prism goes
            part = part + K._prism(fill, math.copysign(K.FA_BODY_W / 2, wall), wall)
    part = part + K._cyl_y(6.0, yp_out - 0.5, CA_Y_POS, 0, a)  # 12 mm OD standoff boss for 608 inner race
    # Slot through the floor for the plug that points down. The plug sits y_a .. y_b along J5's axis;
    # the slot is centred on the floor and long enough to reach PLUG_SLOT_END past it.
    y_b = Y_NEG - RS00.CONNECTOR_SHROUD_Z_MIN  # 22.9: far edge of the plug's shroud (y_a = 16.6)
    half_l = y_b + PLUG_SLOT_END
    part = part - extrude(K.RectangleRounded(PLUG_SLOT_W, 2 * half_l, PLUG_SLOT_R), top + 1)  # from the floor's underside up: the legs below are not cut
    part = part - K._cyl_y(19.0, y_in + 1, y_out - 1, 0, a)  # the spacer passes through here
    for st in _j5_stator_seats():  # through the wall to 1 mm past the stator face, counterbore to 1 mm past the outside face
        part = part - st * F.clearance(F.M3, WALL_T - J5_WALL_SINK + 1) - st * F.counterbore(F.M3, sink=J5_WALL_SINK)
    for st in _j5_rear_seats():
        part = part - st * F.clearance(F.M3, WALL_POS_T - J5_WALL_SINK + 1) - st * F.counterbore(F.M3, sink=J5_WALL_SINK)
    # M3 heat-set insert for the 608 inner-race clamp screw: through bore, to 1 mm past the wall's inside face
    part = part - _j5_pivot_mouth(a) * F.insert_bore(J5_PIVOT_INSERT_L, open_to=CA_Y_POS - yp_in + 1)
    return part


def j6_carrier():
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
    part = K._round_corners(part, [(-CA_X, zb1, -1, 1), (CA_X, zb1, 1, 1)])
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

    Three lugs on its rotor side drop into the RS00 rotor's three relief pockets (at 60/180/300
    deg; wedge-shaped, r 6.5 to 16, 3.3 mm deep), so the disc is centred and clocked before the
    screws go in. It fits in 3 of the 6 screw positions.
    """
    y_rotor = Y_NEG - P.RS00_ROTOR_H
    y_end = CA_Y_NEG + SPACER_SHORT
    part = K._cyl_y(17.0, y_rotor, y_end, 0, 0)
    # One lug in the (x, z) plane, on +X: the pocket's outline, LUG_CLEAR smaller all round.
    lug = offset(RS00.robstride_rs00_rotor_pocket_outline(), amount=-LUG_CLEAR)
    for ang in RS00.ROTOR_POCKET_ANGLES_DEG:  # same angles as the motor's own frame: its X and Y are this frame's X and Z
        part = part + K._prism(Rot(0, 0, ang) * lug, y_rotor, y_rotor + LUG_H)
    for st in _j5_rotor_seats():
        part = part - K._cyl_y(F.M3.clear_d / 2, y_rotor + LUG_H + 1, y_end - 1, st.position.X, st.position.Z)
    return part


def j5_pivot_sleeve():
    """8.2 mm OD sleeve pressed into the 608 inner race (8.0 bore) from +Y outside, up against the boss.

    One M3 cap screw through it into the boss's insert; the hole is a close fit on the screw and
    the head sits flush in a recess in the outer end. No washer: the press fit alone holds the
    inner race (owner, 2026-11-21).
    """
    y0, y1 = CA_Y_POS, CA_Y_POS + SLEEVE_L
    c = SLEEVE_LEAD_IN
    part = K._cyl_y(SLEEVE_R, y0 + c, y1, 0, 0)
    part = part + Pos(0, y0 + c / 2, 0) * Rot(90, 0, 0) * Cone(SLEEVE_R, SLEEVE_R - c, c)  # lead-in at the boss end
    st = _j5_pivot_seat()  # through the sleeve to 1 mm past its boss end, head recess to 1 mm past its outer end
    part = part - st * F.clearance(F.M3, SLEEVE_L - SLEEVE_HEAD_H + 1) - st * F.counterbore(F.M3, sink=SLEEVE_HEAD_H)
    return part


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
    """Every screw of j6_carrier_parts(), in its frame. The sleeve's screw goes into the insert in the bracket's boss."""
    head, mouth = _j5_pivot_seat(), _j5_pivot_mouth(0.0)
    return [
        F.Joint(name="j5_rotor", size=F.M3, length=16, seats=tuple(_j5_rotor_seats()), into="thread:rs00 rotor", head_part="wrist_j6_carrier", pull_in=SPACER_SHORT),  # j5_spacer is drawn SPACER_SHORT short of the leg
        F.Joint(name="j5_pivot", size=F.M3, length=8, seats=(head,), into=f"insert:{J5_PIVOT_INSERT_L}", head_part="wrist_j5_pivot_sleeve", grip=head.position.Y - mouth.position.Y),
        F.Joint(name="j6_rear", size=F.M3, length=8, seats=tuple(_j6_rear_seats()), into="thread:el05 stator_rear", head_part="wrist_j6_carrier"),
    ]
