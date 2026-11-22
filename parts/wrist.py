"""Wrist parts, J4 output to J6 motor.

Assembly order (Option A: U-bracket J4-J5 + U-bracket J5-J6 with 608 bearing):
1. j4_spacer (1 mm disc) then j5_bracket base -> J4 output (6 x M3 through both, open from +Z).
2. Spring the bracket walls ~1 mm and seat the J5 motor (its rotor stands 1 mm proud; owner: no entry channel);
   bolt -Y stator (6 x M3) and +Y rear cap (4 x M3).
3. Sit j5_spacer (loose, no screws of its own) on the J5 output, inside the -Y wall's hole; its three lugs drop into the rotor's three pockets.
4. Press 608 bearing (8x22x7) into j6_carrier's +Y leg bore (against outer 0.9 mm lip); bolt J6 motor onto bridge.
5. Slide j6_carrier straight down (+Z -> -Z) over spacer (-Y) and +Y standoff boss.
6. Press the 8.2 mm sleeve into the 608 inner race from +Y outside, up to the boss, and fix it with one M3 cap screw (head flush in the sleeve, no washer); 6 long M3 screws (heads sunk in the leg's outside face) through -Y leg + spacer into J5 output.
"""

import math

from build123d import Box, Circle, Cone, Cylinder, Polygon, Pos, Rot, extrude, loft, offset

from parts import links as K
import params as P
import lib.robstride_rs00 as RS00

Y_NEG = P.J5_STATOR_Y  # -25.05, J5 stator front face (the output side)
Y_POS = Y_NEG + P.RS00_BODY_L  # +26.05, J5 rear cap

# --- J5 U-bracket (frame: z = 0 at the J4 rotor face, J5 axis along Y at z = J4_TO_J5)
WALL_T = 8.0  # -Y wall on J5's front face; thick enough to sink M3 heads
WALL_POS_T = 6.0  # +Y wall on J5's rear cap
BR_LOBE = P.WRIST_BRACKET_HX  # 28.5, wall lobe radius (J5 stator bolts on r = 25: 0.5 mm rim outside their recesses)
BR_BASE_HX = P.WRIST_BRACKET_HX  # floor half width: same 57 mm as the walls, straight sides
BR_EDGE_BEVEL = 1.0  # 45 deg bevel round the outer outline of each wall
J4_SPACER_T = P.J4_SPACER_T  # separate spacer disc between the J4 rotor and the bracket's flat underside
BR_SEAT_H = 20.0  # height of the 45 deg cone that rounds the four lower corners
BR_CHAMFER = 4.5  # 45 deg cut on the U's outside lower corners (brings the base ends in to the J4 motor)
BR_FLOOR_SINK = 1.0  # head recess for all six floor screws
BR_IN_FILLET = 2.5  # wall-to-base fillet on the motor side (the J5 barrel is 3 mm above the base)

# --- J6 carrier (frame: J5 axis along Y through the origin, tool axis = +Z)
LEG_T = 8.0  # 8 mm legs (fits 7 mm wide 608 bearing + 0.9 mm outer retention lip)
CA_X = 22.0  # half width, and radius of the leg lobes
CA_GAP = P.RUN_CLEAR
J6_SEAT_R = 23.0  # EL05 body radius (46 mm OD)
CA_Y_NEG = Y_NEG - WALL_T - CA_GAP  # -34.55, inner face of the drive leg
CA_Y_POS = Y_POS + WALL_POS_T + CA_GAP  # +33.55, inner face of the bearing leg
SPACER_SHORT = 0.3  # the screws pull the drive leg in by this much
HEAD_SINK = 3.2  # depth of the M3 cap-head recesses

# --- J5 spacer lugs, in the RS00 rotor's three relief pockets (outline and depth: lib/robstride_rs00.py)
LUG_CLEAR = 0.2  # all round, against the pocket's outline
LUG_H = 2.0  # pocket is 3.3 deep: the disc's face seats on the rotor, not the lugs

# --- J5 pivot sleeve (608 inner race: 8.0 bore, 7 wide)
SLEEVE_R = 4.1  # 8.2 mm OD (owner): press fit in the inner race
SLEEVE_L = 6.7  # from the boss to 0.3 short of the bearing's outer face
SLEEVE_LEAD_IN = 0.4  # 45 deg, at the boss end
SLEEVE_SCREW_R = 1.55  # 3.1 mm hole, close on the M3 screw
SLEEVE_HEAD_R, SLEEVE_HEAD_H = 2.9, 3.0  # recess for the M3 cap head (5.5 dia x 3): head flush


def _arc(cx, cy, r):
    return [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in range(0, 360, 5)]


def _fillet_x(hx, y, z, r, sy, sz):
    """Concave fillet along X in the corner at (y, z); (sy, sz) point into the open side."""
    block = Pos(0, y + sy * r / 2, z + sz * r / 2) * Box(2 * hx, r, r)
    return block - K._cyl_x(r, -hx - 1, hx + 1, y + sy * r, z + sz * r)


def j5_bracket():
    """One U: base on the J4 output, a wall on each end of the J5 motor.

    Built as two crossed extrusions so every edge is a clean line or arc:
    the U seen along X (inside fillets) and the outline seen along Y (round lobe about the
    J5 axis, tapering to the J4 motor's diameter at the base). The ends are cut at 45 deg
    and a 45 deg cone rounds the four lower corners. No added fillet blocks, no foot beyond the walls.
    """
    a, top = P.J4_TO_J5, P.J4_SPACER_T + P.J4_BRACKET_BASE_T
    y_in, y_out = Y_NEG, Y_NEG - WALL_T
    yp_in, yp_out = Y_POS, Y_POS + WALL_POS_T
    z0, z1, r, c = J4_SPACER_T, a + BR_LOBE + 1, BR_IN_FILLET, BR_CHAMFER
    # U profile in (y, z)
    pts = [(y_out + c, z0), (yp_out - c, z0), (yp_out, z0 + c), (yp_out, z1), (yp_in, z1)]
    pts += [(yp_in - r + r * math.cos(math.radians(t)), top + r + r * math.sin(math.radians(t))) for t in range(0, -91, -10)]
    pts += [(y_in + r + r * math.cos(math.radians(t)), top + r + r * math.sin(math.radians(t))) for t in range(-90, -181, -10)]
    pts += [(y_in, z1), (y_out, z1), (y_out, z0 + c)]
    u_shape = Rot(0, 0, 90) * K._prism(Polygon(*pts, align=None), -BR_LOBE - 1, BR_LOBE + 1)
    # Outline in (x, z)
    hull = K._hull(_arc(0, a, BR_LOBE) + [(-BR_BASE_HX, z0), (BR_BASE_HX, z0)])
    outline = Polygon(*hull, align=None) + Pos(0, a) * Circle(BR_LOBE)
    # Limit by the outline, with a 45 deg bevel round the outer outline of each wall (sides and lobe).
    c = BR_EDGE_BEVEL
    full, small = outline.faces()[0], offset(outline, amount=-c).faces()[0]
    cap_neg = Pos(0, y_out + c, 0) * Rot(90, 0, 0) * loft([full, Pos(0, 0, c) * small])
    cap_pos = Pos(0, yp_out, 0) * Rot(90, 0, 0) * loft([small, Pos(0, 0, c) * full])
    part = u_shape & (K._prism(outline, y_out + c, yp_out - c) + cap_neg + cap_pos)
    # Rounded seat: a 45 deg cone (prints without support) trims the four lower corners. It is
    # sized to pass through the floor's top outer corners, so the floor between the walls keeps
    # its full top face and no thin wedge is left.
    h = BR_SEAT_H
    r0 = P.J4_SEAT_R  # passes through the floor's top outer corners; same radius as the forearm's J4 ring
    cone = Pos(0, 0, z0 + h / 2) * Cone(r0, r0 + h, h)
    part = part - (Pos(0, 0, z0 + h / 2) * Box(200, 200, h) - cone)
    part = part + K._cyl_y(6.0, yp_out - 0.5, CA_Y_POS, 0, a)  # 12 mm OD standoff boss for 608 inner race
    for k in range(6):  # J4 rotor: 6 x M3 on a 27 mm circle
        ang = math.radians(30 + 60 * k)
        x, y = 13.5 * math.cos(ang), 13.5 * math.sin(ang)
        part = part - Pos(x, y, top / 2) * Cylinder(K.SCREW_R, top + 2)
        # All six heads sunk 1 mm (the two on the centreline have only 3.0 mm under the J5 barrel).
        part = part - Pos(x, y, top - BR_FLOOR_SINK / 2 + 0.5) * Cylinder(3.0, BR_FLOOR_SINK + 1)
    part = part - K._cyl_y(19.0, y_in + 1, y_out - 1, 0, a)  # the spacer passes through here
    for k in range(6):  # J5 stator front: 6 x M3 on a 50 mm circle, heads sunk 3.5 mm
        ang = math.radians(60 * k)
        x, z = 25 * math.cos(ang), a + 25 * math.sin(ang)
        part = part - K._cyl_y(K.SCREW_R, y_in + 1, y_out - 1, x, z)
        part = part - K._cyl_y(3.0, y_out + 3.5, y_out - 1, x, z)
    for k in range(4):  # J5 rear cap: 4 x M3 on a 38 mm circle, heads sunk 3.2 mm
        ang = math.radians(45 + 90 * k)
        x, z = 19 * math.cos(ang), a + 19 * math.sin(ang)
        part = part - K._cyl_y(K.SCREW_R, yp_in - 1, yp_out + 1, x, z)
        part = part - K._cyl_y(3.0, yp_out - 3.2, yp_out + 1, x, z)
    part = part - K._cyl_y(2.3, yp_in - 1, CA_Y_POS + 1, 0, a)  # M3 heat-set insert for 608 inner-race clamp screw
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
    for k in range(6):  # 6 long M3 through the leg and the loose spacer into the J5 rotor; heads sunk outside
        ang = math.radians(30 + 60 * k)
        x, z = 13.5 * math.cos(ang), 13.5 * math.sin(ang)
        part = part - K._cyl_y(K.SCREW_R, CA_Y_NEG + 1, y_lo - 1, x, z)
        part = part - K._cyl_y(3.0, y_lo + HEAD_SINK, y_lo - 1, x, z)
    # 608 bearing bore (22 mm OD x 7 mm W) from inside, leaving 0.9 mm outer retention lip (18 mm opening)
    part = part - K._cyl_y(11.1, CA_Y_POS - 1, CA_Y_POS + 7.1, 0, 0)
    part = part - K._cyl_y(9.0, CA_Y_POS + 6.5, y_hi + 1, 0, 0)
    for k in range(4):  # J6 rear cap: 4 x M3 on a 38.5 mm circle at 37 deg; heads flush underneath
        ang = math.radians(37 + 90 * k)
        x, y = 19.25 * math.cos(ang), 19.25 * math.sin(ang)
        part = part - Pos(x, y, (zb0 + zb1) / 2) * Cylinder(K.SCREW_R, P.J6_BRIDGE_T + 2)
        part = part - Pos(x, y, zb0 + 1.6) * Cylinder(3.0, 3.2)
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
    for k in range(6):
        ang = math.radians(30 + 60 * k)
        x, z = 13.5 * math.cos(ang), 13.5 * math.sin(ang)
        part = part - K._cyl_y(K.SCREW_R, y_rotor + LUG_H + 1, y_end - 1, x, z)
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
    part = part - K._cyl_y(SLEEVE_SCREW_R, y0 - 1, y1 + 1, 0, 0)
    part = part - K._cyl_y(SLEEVE_HEAD_R, y1 - SLEEVE_HEAD_H, y1 + 1, 0, 0)
    return part


def j4_spacer():
    """Disc on the J4 rotor face: carries the bracket clear of the ring and screw heads on the J4 stator face."""
    part = K._cyl_z(17.0, 0.0, J4_SPACER_T)
    for k in range(6):
        ang = math.radians(30 + 60 * k)
        part = part - Pos(13.5 * math.cos(ang), 13.5 * math.sin(ang), J4_SPACER_T / 2) * Cylinder(K.SCREW_R, J4_SPACER_T + 2)
    return part


def j5_bracket_parts() -> list:
    """In the J4 output frame (fixed to J5's body)."""
    return [("wrist_j5_bracket", j5_bracket(), "DarkOrange"), ("wrist_j4_spacer", j4_spacer(), "Peru")]


def j6_carrier_parts() -> list:
    """In the J5 output frame."""
    return [
        ("wrist_j6_carrier", j6_carrier(), "Goldenrod"),
        ("wrist_j5_spacer", j5_spacer(), "Peru"),
        ("wrist_j5_pivot_sleeve", j5_pivot_sleeve(), "DarkOrange"),
    ]
