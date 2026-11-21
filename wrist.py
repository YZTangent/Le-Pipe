"""Wrist parts, J4 output to J6 motor.

Assembly order (Option A: U-bracket J4-J5 + U-bracket J5-J6 with 608 bearing):
1. j4_spacer (1 mm disc) then j5_bracket base -> J4 output (6 x M3 through both, open from +Z).
2. Spring the bracket walls ~1 mm and seat the J5 motor (its rotor stands 1 mm proud; owner: no entry channel);
   bolt -Y stator (6 x M3) and +Y rear cap (4 x M3).
3. Sit j5_spacer (loose, no screws of its own) on the J5 output, inside the -Y wall's hole.
4. Press 608 bearing (8x22x7) into j6_carrier's +Y leg bore (against outer 0.9 mm lip); bolt J6 motor onto bridge.
5. Slide j6_carrier straight down (+Z -> -Z) over spacer (-Y) and +Y standoff boss.
6. Insert 8 mm sleeve into 608 inner race from +Y outside and clamp with M3 screw + washer; 6 long M3 screws (heads sunk in the leg's outside face) through -Y leg + spacer into J5 output.
"""

import math

from build123d import Box, Circle, Cone, Cylinder, Polygon, Pos, Rot, extrude

import links as K
import params as P

Y_NEG = P.J5_STATOR_Y  # -25.05, J5 stator front face (the output side)
Y_POS = Y_NEG + P.RS00_BODY_L  # +26.05, J5 rear cap

# --- J5 U-bracket (frame: z = 0 at the J4 rotor face, J5 axis along Y at z = J4_TO_J5)
WALL_T = 8.0  # -Y wall on J5's front face; thick enough to sink M3 heads
WALL_POS_T = 6.0  # +Y wall on J5's rear cap
BR_LOBE = P.WRIST_BRACKET_HX  # 28.5: wall lobe radius = half the bracket's 57 mm width (stator bolts on r = 25: 0.5 mm rim outside their recesses)
BR_EDGE_BEVEL = 1.0  # 45 deg bevel round the outer outline of each wall
J4_SPACER_T = P.J4_SPACER_T  # separate spacer disc between the J4 rotor and the bracket's foot
BR_UNDER_HEAD = 2.3  # plastic under the six floor screw heads

# --- J6 carrier (frame: J5 axis along Y through the origin, tool axis = +Z)
LEG_T = 8.0  # 8 mm legs (fits 7 mm wide 608 bearing + 0.9 mm outer retention lip)
CA_X = 22.0  # half width, and radius of the leg lobes
CA_GAP = P.RUN_CLEAR
J6_SEAT_R = 23.0  # EL05 body radius (46 mm OD)
CA_Y_NEG = Y_NEG - WALL_T - CA_GAP  # -34.55, inner face of the drive leg
CA_Y_POS = Y_POS + WALL_POS_T + CA_GAP  # +33.55, inner face of the bearing leg
SPACER_SHORT = 0.3  # the screws pull the drive leg in by this much
HEAD_SINK = 3.2  # depth of the M3 cap-head recesses


def _arc(cx, cy, r):
    return [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in range(0, 360, 5)]


def _fillet_x(hx, y, z, r, sy, sz):
    """Concave fillet along X in the corner at (y, z); (sy, sz) point into the open side."""
    block = Pos(0, y + sy * r / 2, z + sz * r / 2) * Box(2 * hx, r, r)
    return block - K._cyl_x(r, -hx - 1, hx + 1, y + sy * r, z + sz * r)


def j5_bracket():
    """Wrist bracket: two 57 mm cylinders crossing exactly at right angles (owner).

    - One lies along the J5 axis, centred ON that axis: it is the J5 motor's own outline, so
      only its two ends survive, as the round walls on each end of the motor.
    - One stands on the J4 axis, from a flat 57 mm face on J4 up to the J5 axis. Seen along the
      J5 axis its two sides are the parallel tangents to the J5 circle. Cutting the J5 barrel
      out of it leaves a saddle that wraps the barrel from below, about 5.5 mm thick on the
      centre line.
    There is no second, lower horizontal circle (that was a misreading).
    """
    a, z0, hx = P.J4_TO_J5, P.J4_SPACER_T, BR_LOBE
    y_in, y_out = Y_NEG, Y_NEG - WALL_T
    yp_in, yp_out = Y_POS, Y_POS + WALL_POS_T
    r_in = P.RS00_R + P.J5_CRADLE_CLEAR
    c = BR_EDGE_BEVEL
    cone = lambda y_mid, turn: Pos(0, y_mid, a) * Rot(turn, 0, 0) * Cone(hx, hx - c, c)  # 45 deg bevel on a wall's rim
    part = K._cyl_y(hx, y_out + c, yp_out - c, 0, a) + cone(y_out + c / 2, 90) + cone(yp_out - c / 2, -90)
    part = part + K._cyl_z(hx, z0, a)  # the upright cylinder on J4
    part = part - K._cyl_y(r_in, y_in, yp_in, 0, a)  # the J5 barrel sits here
    part = part + K._cyl_y(6.0, yp_out - 0.5, CA_Y_POS, 0, a)  # 12 mm OD standoff boss for 608 inner race
    for k in range(6):  # J4 rotor: 6 x M3 on a 27 mm circle, heads sunk below the cradle's surface
        ang = math.radians(30 + 60 * k)
        x, y = 13.5 * math.cos(ang), 13.5 * math.sin(ang)
        z_head = z0 + BR_UNDER_HEAD
        part = part - Pos(x, y, a / 2) * Cylinder(K.SCREW_R, a + 2)
        part = part - Pos(x, y, (z_head + a) / 2) * Cylinder(3.0, a - z_head)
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
    """Loose pass-through disc clamped between the J5 rotor and the carrier's drive leg (no screws of its own)."""
    y_rotor = Y_NEG - P.RS00_ROTOR_H
    y_end = CA_Y_NEG + SPACER_SHORT
    part = K._cyl_y(17.0, y_rotor, y_end, 0, 0)
    for k in range(6):
        ang = math.radians(30 + 60 * k)
        x, z = 13.5 * math.cos(ang), 13.5 * math.sin(ang)
        part = part - K._cyl_y(K.SCREW_R, y_rotor + 1, y_end - 1, x, z)
    return part


def j5_pivot_sleeve():
    """8 mm OD sleeve slipped into the 608 inner race from +Y outside before clamping with M3 + washer."""
    part = K._cyl_y(3.95, CA_Y_POS + 0.2, CA_Y_POS + 6.7, 0, 0)
    part = part - K._cyl_y(K.SCREW_R, CA_Y_POS - 1, CA_Y_POS + 8, 0, 0)
    return part


def j4_spacer():
    """Plain disc the size of J4's output, between the rotor and the bracket's flat 57 mm face.
    It holds that face 2 mm clear of J4's fixed front."""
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
