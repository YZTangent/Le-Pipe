"""Base and turret: table to the J2 axis (shape draft, owner decisions of 2026-11-21).

base_cup    : cup round the J1 motor (57 mm bore, rim level with J1's open front face, windows
              on +/-X for the plugs) with a small rectangular flange that bolts to a board the owner supplies.
j1_spacer   : 1 mm disc on the J1 rotor (keeps the fork's flat underside clear of J1's fixed front).
turret_fork : one piece, floor on the J1 rotor and a wall on each side of the upper arm.
              Same coupling as J5: -Y wall bolts through a loose disc to the J2 rotor with 6 long
              M4 screws; +Y wall holds a 608 that runs on the upper arm's pivot boss and sleeve.
j2_spacer   : that loose disc.

The J2 motor's body is on the upper arm (links.upper_arm_parts), its rotor on the fork.

Assembly order:
1. J1 motor into the cup, 4 x M3 up through the floor into its rear cap; cup onto the board; plugs in through the windows.
2. j1_spacer, then the fork: 6 x M3 down through the fork floor and the spacer into the J1 rotor.
3. Press a 608 into the fork's +Y wall from inside. Sit j2_spacer on the J2 rotor, inside the arm plate's hole.
4. Lower the upper arm (J2 motor already between its plates) straight into the fork.
5. 6 long M4 through the -Y wall and j2_spacer into the J2 rotor; sleeve, washer and M3 from outside on +Y.
"""

import math

from build123d import Box, Circle, Cylinder, Polygon, Pos, RectangleRounded, Rot, extrude

from parts import links as K
import params as P
from parts import wrist as W

# --- Base cup (world frame: table at z = 0, J1 axis = Z, plugs on +/-X)
CUP_FIT = 0.15  # air round the J1 barrel
CUP_WALL = P.WALL  # 4.0
CUP_R_IN = P.RS00_R + CUP_FIT
CUP_R_OUT = CUP_R_IN + CUP_WALL  # 32.65
WINDOW_W, WINDOW_TOP = 20.0, 24.0  # plug window: width, and top edge above the table (plugs sit at 8.9 .. 16.6)
# Flange (owner, 2026-11-21): a rectangle with rounded corners, as deep (X) as the cup's diameter,
# so it only sticks out on +/-Y and the plug windows on +/-X open straight off its edge.
FLANGE_D = 2 * CUP_R_OUT  # 65.3, along X
FLANGE_L = 100.0  # ESTIMATE (owner gave no size), along Y
FLANGE_CORNER_R = 8.0
FLANGE_HOLE_R = 2.75  # 4 x M5 to the board
FLANGE_HOLE_X, FLANGE_HOLE_Y = 20.0, 42.0
RIB_T, RIB_TOP = 4.0, 40.0  # ribs from the cup wall out along the flange
RIB_ANGLES = (78, 102, 258, 282)
COLLAR_HOLE_R, COLLAR_HOLE_CIRCLE = 2.0, 44.0  # spare M3 insert holes for a later bearing collar (provision only)
COLLAR_HOLE_ANGLES = (90, 270)

# --- Turret fork (J2 frame: J2 axis along Y through the origin, Z up, J1 axis = Z)
FORK_IN = K.PIVOT_IN  # 36.3, inner faces of the walls
FORK_WALL_T = 8.0  # as the J5 carrier's legs: sinks M4 heads, holds a 7 mm bearing behind a lip
FORK_HX = P.RS00_R  # 28.5: the fork is 57 mm wide at the floor, the motors' diameter
FORK_LOBE_DRIVE = 21.0  # round end of the -Y wall (as the elbow drive plate)
FORK_LOBE_PIVOT = 17.0  # round end of the +Y wall (as the elbow bearing plate)
FORK_IN_FILLET = 2.5
FORK_OUT_CHAMFER = 4.0
Z_ROTOR = -(P.J2_AXIS_Z - P.J1_ROTOR_Z)  # -41, J1 rotor face
Z_FLOOR0 = Z_ROTOR + P.J1_SPACER_T  # -40, underside of the fork
Z_FLOOR1 = Z_FLOOR0 + P.TURRET_FLOOR_T  # -34
M4_R, M4_HEAD_R, M4_HEAD_SINK = 2.2, 3.8, 4.2
M3_HEAD_R, M3_HEAD_SINK = 3.0, 3.2
SPACER_SHORT = W.SPACER_SHORT  # 0.3: the screws pull the drive wall in by this much
# Radius swept by the far corners of J2's outward-facing plug, plus air.
PLUG_SWEEP_R = math.hypot(P.RS10P_R + P.L_PLUG_H, 8.0) + P.RUN_CLEAR  # 40.8


def _ring(n, radius, start):
    return [(radius * math.cos(math.radians(start + 360 / n * k)), radius * math.sin(math.radians(start + 360 / n * k))) for k in range(n)]


def base_cup():
    floor = P.BASE_FLOOR
    part = K._cyl_z(CUP_R_OUT, 0.0, P.J1_STATOR_Z) + extrude(RectangleRounded(FLANGE_D, FLANGE_L, FLANGE_CORNER_R), floor)
    rib = Polygon((CUP_R_OUT - 0.5, floor), (FLANGE_L / 2 - 2.0, floor), (CUP_R_OUT - 0.5, RIB_TOP), align=None)
    rib = K._prism(rib, -RIB_T / 2, RIB_T / 2)
    for ang in RIB_ANGLES:
        part = part + Rot(0, 0, ang) * rib
    part = part - K._cyl_z(CUP_R_IN, floor, P.J1_STATOR_Z + 1)
    for s in (-1, 1):  # plug windows
        h = WINDOW_TOP - floor
        part = part - Pos(s * (CUP_R_IN + CUP_WALL / 2), 0, floor + h / 2) * Box(CUP_WALL + 4, WINDOW_W, h)
    for x, y in _ring(4, 19.0, 45):  # J1 rear cap: 4 x M3 on a 38 mm circle, heads sunk underneath
        part = part - Pos(x, y, floor / 2) * Cylinder(K.SCREW_R, floor + 2)
        part = part - Pos(x, y, M3_HEAD_SINK / 2 - 0.5) * Cylinder(M3_HEAD_R, M3_HEAD_SINK + 1)
    for x in (-FLANGE_HOLE_X, FLANGE_HOLE_X):
        for y in (-FLANGE_HOLE_Y, FLANGE_HOLE_Y):
            part = part - Pos(x, y, floor / 2) * Cylinder(FLANGE_HOLE_R, floor + 2)
    for ang in COLLAR_HOLE_ANGLES:
        x, y = _ring(1, COLLAR_HOLE_CIRCLE, ang)[0]
        part = part - Pos(x, y, floor - 2.0) * Cylinder(COLLAR_HOLE_R, 5.0)
    return part


def j1_spacer():
    part = K._cyl_z(17.0, Z_ROTOR, Z_FLOOR0)
    for x, y in _ring(6, 13.5, 30):
        part = part - Pos(x, y, (Z_ROTOR + Z_FLOOR0) / 2) * Cylinder(K.SCREW_R, P.J1_SPACER_T + 2)
    return part


def turret_fork():
    y_out = FORK_IN + FORK_WALL_T
    part = Pos(0, 0, (Z_FLOOR0 + Z_FLOOR1) / 2) * Box(2 * FORK_HX, 2 * y_out, P.TURRET_FLOOR_T)
    for s, lobe in ((-1, FORK_LOBE_DRIVE), (1, FORK_LOBE_PIVOT)):
        hull = K._hull(W._arc(0, 0, lobe) + [(-FORK_HX, Z_FLOOR0), (FORK_HX, Z_FLOOR0)])
        outline = Polygon(*hull, align=None) + Circle(lobe)
        part = part + K._prism(outline, s * FORK_IN, s * y_out)
        part = part + W._fillet_x(FORK_HX, s * FORK_IN, Z_FLOOR1, FORK_IN_FILLET, -s, 1)
        d = FORK_OUT_CHAMFER * math.sqrt(2)  # outside lower corner, 45 deg like the J5 carrier
        part = part - Pos(0, s * y_out, Z_FLOOR0) * Rot(45, 0, 0) * Box(2 * FORK_HX + 2, d, d)
    for x, y in _ring(6, 13.5, 30):  # J1 rotor: 6 x M3 on a 27 mm circle, heads sunk flush in the floor
        part = part - Pos(x, y, (Z_FLOOR0 + Z_FLOOR1) / 2) * Cylinder(K.SCREW_R, P.TURRET_FLOOR_T + 2)
        part = part - Pos(x, y, Z_FLOOR1 - M3_HEAD_SINK / 2 + 0.5) * Cylinder(M3_HEAD_R, M3_HEAD_SINK + 1)
    # Trough for J2's outward-facing plug as it swings past the floor.
    part = part - K._cyl_y(PLUG_SWEEP_R, P.J2_PLUG_Y[0], P.J2_PLUG_Y[1])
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
    """In the world frame (fixed to the table)."""
    return [("base_cup", base_cup(), "LightSteelBlue")]


def turret_parts(explode: float = 0.0) -> list:
    """In the J2 frame (turns with J1): J2 axis through the origin."""
    return [
        ("turret_fork", turret_fork(), "DarkOrange"),
        ("j1_spacer", Pos(0, 0, -explode) * j1_spacer(), "Peru"),
        ("j2_spacer", Pos(0, -explode, 0) * j2_spacer(), "Peru"),
    ]
