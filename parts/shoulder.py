"""Base and turret: table to the J2 axis (owner decisions of 2026-11-21 / 22). A needle thrust bearing
sits between J1's front face and the turret fork. Print-and-try: nothing here is sized for load.

base_sleeve : sleeve round the J1 motor, square outside with rounded vertical edges and a round bore,
              open underneath, with an inward flange on top. The motor
              goes in from below and hangs from its front face on the flange (6 M3 cap screws);
              its rear cap touches nothing. The flange's top is a pocket for the bearing's lower
              washer and needle cage. Windows on +/-X for the plugs, open to the bottom edge. A
              small rectangular foot bolts to a board the owner supplies.
AXK3552 + 2 x AS3552 : bought parts, drawn as plain rings.
j1_spacer   : on the J1 rotor, up through the flange and the bearing; its upper part centres the
              cage and the upper washer.
turret_fork : one piece, floor on the spacer and on the upper washer, a wall on each side of the
              upper arm. Same coupling as J5: -Y wall bolts through a loose disc to the J2 rotor
              with 6 long M4 screws; +Y wall holds a 608 that runs on the upper arm's pivot boss and sleeve.
j2_spacer   : that loose disc.

The J2 motor's body is on the upper arm (links.upper_arm_parts), its rotor on the fork.

Assembly order:
1. J1 motor up into the sleeve from below; 6 x M3x6 cap screws down through the pocket floor into its front face,
   heads in counterbores 0.2 mm below the floor.
2. Sleeve onto the board; plugs in through the windows.
3. Lower washer and needle cage into the pocket; j1_spacer on the rotor; upper washer over the spacer.
4. Fork: 6 x M3x18 down through the fork floor and the spacer into the J1 rotor.
5. Press a 608 into the fork's +Y wall from inside. Sit j2_spacer on the J2 rotor, inside the arm plate's hole.
6. Lower the upper arm (J2 motor already between its plates) straight into the fork.
7. 6 long M4 through the -Y wall and j2_spacer into the J2 rotor; sleeve, washer and M3 from outside on +Y.
"""

import math

from build123d import Box, Circle, Cylinder, Polygon, Pos, RectangleRounded, Rot, extrude

from parts import links as K
import params as P
from parts import wrist as W

# --- Base sleeve (world frame: table at z = 0, J1 axis = Z, plugs on +/-X)
CUP_FIT = 0.15  # air round the J1 barrel
CUP_WALL = P.WALL  # 4.0
CUP_R_IN = P.RS00_R + CUP_FIT
CUP_R_OUT = CUP_R_IN + CUP_WALL  # 32.65: half the sleeve's side; the wall is 4 mm at the middle of each side
# Outside (owner, 2026-11-22): a square with rounded vertical edges, not a circle, so the ribs can stand
# square on its flat +/-Y faces. The radius is the agent's: with 11 mm the corners reach 41.6 mm from the
# J1 axis, and a folded wrist (EL05s, 23 mm radius, 66.5 mm out) passes them 1.9 mm clear at any J1 angle.
# A radius under 10.1 mm would leave less than the 1.5 mm running clearance.
SLEEVE_CORNER_R = 11.0
ROTOR_BORE_R = 18.5  # 37 mm hole in the flange round the J1 rotor (35 mm) and the spacer
POCKET_R = P.THRUST_POCKET_D / 2.0  # 26.05
# The pocket's rim stops one running clearance under the fork: it holds the lower washer and
# 1.5 mm of the 2 mm cage.
POCKET_DEPTH = P.THRUST_STACK - P.RUN_CLEAR  # 2.5
STATOR_SCREW_CIRCLE = 25.0  # J1 front face: 6 x M3 on a 50 mm circle, under the lower washer
CAP_HEAD_R, CAP_HEAD_SINK = K.CAP_HEAD_R, K.CAP_HEAD_SINK  # M3 cap heads (5.5 x 3) in counterbores, 0.2 below the pocket floor (as at J4)
CAP_ACCESS_R = 3.4  # the screws sit 1 mm inside the pocket's wall: a scallop in the rim above each head
WINDOW_W = 20.0  # plug window
WINDOW_TOP = P.J1_STATOR_Z - 33.1  # 21.0 above the table (plugs sit at 5.9 .. 13.6)
# Foot (owner, 2026-11-21): a rectangle with rounded corners, as deep (X) as the sleeve's diameter,
# so it only sticks out on +/-Y and the plug windows on +/-X open straight off its edge.
FLANGE_D = 2 * CUP_R_OUT  # 65.3, along X
FLANGE_L = 100.0  # ESTIMATE (owner gave no size), along Y
FLANGE_CORNER_R = 8.0
FLANGE_HOLE_R = 2.75  # 4 x M5 to the board
FLANGE_HOLE_X, FLANGE_HOLE_Y = 20.0, 42.0
# One wide rib per side (owner, 2026-11-22), square on the sleeve's +/-Y face, between the foot's two screws
# (x = +/-20): 24 mm leaves 3 mm beside a 10 mm washer under each screw head.
RIB_W, RIB_TOP = 24.0, 40.0

# --- Turret fork (J2 frame: J2 axis along Y through the origin, Z up, J1 axis = Z)
FORK_IN = K.PIVOT_IN  # 38.3, inner faces of the walls
FORK_WALL_T = 8.0  # as the J5 carrier's legs: sinks M4 heads, holds a 7 mm bearing behind a lip
FORK_HX = P.RS00_R  # 28.5: the fork is 57 mm wide at the floor, the motors' diameter
# Round end of both walls (owner, 2026-11-21: all four sloping wall edges at the same slope, so rest
# blocks sit on them squarely). The +Y wall's was 17; with one radius the two walls have one outline.
FORK_LOBE = 21.0
FORK_IN_FILLET = 2.5
FORK_OUT_CHAMFER = 4.0
Z_ROTOR = -(P.J2_AXIS_Z - P.J1_ROTOR_Z)  # -61.2, J1 rotor face
Z_FLOOR0 = Z_ROTOR + P.J1_SPACER_T  # -54.7, underside of the fork = top of the upper washer
Z_FLOOR1 = Z_FLOOR0 + P.TURRET_FLOOR_T  # -45.7: J2's plug swings clear of it (no trough)
M4_R, M4_HEAD_R, M4_HEAD_SINK = 2.2, 3.8, 4.2
M3_HEAD_R = 3.0
ROTOR_HEAD_SINK = 3.5  # J1 rotor screws: 5.5 mm of floor under the head + 8 mm spacer, M3x18 goes 4.5 mm into the rotor (limit 5)
SPACER_SHORT = W.SPACER_SHORT  # 0.3: the screws pull the drive wall in by this much
SPACER_R = 17.0  # as the other rotor spacers
SPACER_GUIDE_R = 17.45  # 34.9 mm: centres the cage and the upper washer (35 mm bores)


def _ring(n, radius, start):
    return [(radius * math.cos(math.radians(start + 360 / n * k)), radius * math.sin(math.radians(start + 360 / n * k))) for k in range(n)]


def _washer(za, zb):
    return K._cyl_z(P.AXK3552_OD / 2, za, zb) - K._cyl_z(P.AXK3552_ID / 2, za - 1, zb + 1)


def base_sleeve():
    foot, z_face, z_seat = P.BASE_FOOT_T, P.J1_STATOR_Z, P.J1_SEAT_Z
    z_rim = z_seat + POCKET_DEPTH
    part = extrude(RectangleRounded(2 * CUP_R_OUT, 2 * CUP_R_OUT, SLEEVE_CORNER_R), z_rim)
    part = part + extrude(RectangleRounded(FLANGE_D, FLANGE_L, FLANGE_CORNER_R), foot)
    rib = Polygon((CUP_R_OUT - 0.5, foot), (FLANGE_L / 2, foot), (CUP_R_OUT - 0.5, RIB_TOP), align=None)  # toe flush with the foot's edge (owner)
    rib = K._prism(rib, -RIB_W / 2, RIB_W / 2)  # in the (x, z) plane, pointing along +X
    for ang in (90, 270):  # onto the +Y and -Y faces
        part = part + Rot(0, 0, ang) * rib
    part = part - K._cyl_z(CUP_R_IN, -1.0, z_face)  # the motor's bore, open underneath; its roof is the flange
    part = part - K._cyl_z(ROTOR_BORE_R, z_face - 1, z_rim + 1)
    part = part - K._cyl_z(POCKET_R, z_seat, z_rim + 1)  # bearing pocket
    for s in (-1, 1):  # plug windows, open to the bottom edge
        part = part - Pos(s * (CUP_R_IN + CUP_WALL / 2), 0, WINDOW_TOP / 2 - 0.5) * Box(CUP_WALL + 4, WINDOW_W, WINDOW_TOP + 1)
    for x, y in _ring(6, STATOR_SCREW_CIRCLE, 0):  # J1 front face: 6 x M3 cap screws, heads in counterbores under the lower washer
        part = part - Pos(x, y, (z_face + z_seat) / 2) * Cylinder(K.SCREW_R, P.J1_SEAT_T + 2)
        part = part - Pos(x, y, 0) * K._cyl_z(CAP_HEAD_R, z_seat - CAP_HEAD_SINK, z_seat + 0.5)
        part = part - Pos(x, y, (z_seat + z_rim) / 2 + 0.5) * Cylinder(CAP_ACCESS_R, POCKET_DEPTH + 1)
    for x in (-FLANGE_HOLE_X, FLANGE_HOLE_X):
        for y in (-FLANGE_HOLE_Y, FLANGE_HOLE_Y):
            part = part - Pos(x, y, foot / 2) * Cylinder(FLANGE_HOLE_R, foot + 2)
    return part


def j1_spacer():
    """Stepped: 34 mm through the flange and the lower washer (which stands still), 34.9 mm in the cage and the upper washer."""
    z_step = Z_FLOOR0 - (P.THRUST_STACK - P.AS3552_T)  # top of the lower washer
    part = K._cyl_z(SPACER_R, Z_ROTOR, z_step) + K._cyl_z(SPACER_GUIDE_R, z_step, Z_FLOOR0)
    for x, y in _ring(6, 13.5, 30):
        part = part - Pos(x, y, (Z_ROTOR + Z_FLOOR0) / 2) * Cylinder(K.SCREW_R, P.J1_SPACER_T + 2)
    return part


def turret_fork():
    y_out = FORK_IN + FORK_WALL_T
    part = Pos(0, 0, (Z_FLOOR0 + Z_FLOOR1) / 2) * Box(2 * FORK_HX, 2 * y_out, P.TURRET_FLOOR_T)
    for s in (-1, 1):
        # Full width up to the floor's top, then straight to the round end: the wall's edge meets the floor's
        # edge and the inside fillet ends flush with it (before: the taper started at the underside, which
        # left a ledge on the floor and the fillet's end sticking out past the wall).
        corners = [(sx * FORK_HX, z) for sx in (-1, 1) for z in (Z_FLOOR0, Z_FLOOR1)]
        hull = K._hull(W._arc(0, 0, FORK_LOBE) + corners)
        outline = Polygon(*hull, align=None) + Circle(FORK_LOBE)
        part = part + K._prism(outline, s * FORK_IN, s * y_out)
        # The fillet is cut to the wall's own outline, so its ends follow the wall's sloping edges.
        part = part + (W._fillet_x(FORK_HX, s * FORK_IN, Z_FLOOR1, FORK_IN_FILLET, -s, 1) & K._prism(outline, -y_out, y_out))
        d = FORK_OUT_CHAMFER * math.sqrt(2)  # outside lower corner, 45 deg like the J5 carrier
        part = part - Pos(0, s * y_out, Z_FLOOR0) * Rot(45, 0, 0) * Box(2 * FORK_HX + 2, d, d)
    for x, y in _ring(6, 13.5, 30):  # J1 rotor: 6 x M3 on a 27 mm circle, heads sunk 1 mm below the floor
        part = part - Pos(x, y, (Z_FLOOR0 + Z_FLOOR1) / 2) * Cylinder(K.SCREW_R, P.TURRET_FLOOR_T + 2)
        part = part - Pos(x, y, Z_FLOOR1 - ROTOR_HEAD_SINK / 2 + 0.5) * Cylinder(M3_HEAD_R, ROTOR_HEAD_SINK + 1)
    for x, z in _ring(6, 13.5, 30):  # J2 rotor: 6 long M4 through the -Y wall and the loose disc, heads sunk outside
        part = part - K._cyl_y(M4_R, -FORK_IN + 1, -y_out - 1, x, z)
        part = part - K._cyl_y(M4_HEAD_R, -y_out + M4_HEAD_SINK, -y_out - 1, x, z)
    return K.b608_seat(part, 0.0, 0.0, y_out)  # 608 in the +Y wall


def j2_spacer():
    """Loose pass-through disc clamped between the J2 rotor and the fork's -Y wall (no screws of its own)."""
    y_rotor = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
    y_end = -FORK_IN + SPACER_SHORT
    part = K._cyl_y(17.0, y_rotor, y_end)
    for x, z in _ring(6, 13.5, 30):
        part = part - K._cyl_y(M4_R, y_rotor + 1, y_end - 1, x, z)
    return part


def base_parts() -> list:
    """In the world frame (fixed to the table). The needle cage turns at half speed; it is a plain ring here."""
    z = P.J1_SEAT_Z
    return [
        ("base_sleeve", base_sleeve(), "LightSteelBlue"),
        ("as3552_j1_lower", _washer(z, z + P.AS3552_T), "Silver"),
        ("axk3552_j1", _washer(z + P.AS3552_T, z + P.AS3552_T + P.AXK3552_T), "Goldenrod"),
    ]


def turret_parts(explode: float = 0.0) -> list:
    """In the J2 frame (turns with J1): J2 axis through the origin."""
    return [
        ("turret_fork", turret_fork(), "DarkOrange"),
        ("j1_spacer", Pos(0, 0, -explode) * j1_spacer(), "Peru"),
        ("as3552_j1_upper", Pos(0, 0, -explode) * _washer(Z_FLOOR0 - P.AS3552_T, Z_FLOOR0), "Silver"),
        ("j2_spacer", Pos(0, -explode, 0) * j2_spacer(), "Peru"),
    ]
