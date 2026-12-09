"""Base and turret: table to the J2 axis (owner decisions of 2026-11-21 / 22). A needle thrust bearing
sits between J1's front face and the turret fork. Print-and-try: nothing here is sized for load.

base_sleeve : sleeve round the J1 motor, square outside with rounded vertical edges and a round bore,
              open underneath, with an inward flange on top. The motor
              goes in from below and hangs from its front face on the flange (6 M3 cap screws);
              its rear cap touches nothing. The flange's top is a pocket for the bearing's lower
              washer and needle cage. Windows on +/-X for the plugs, open to the bottom edge. The
              sleeve is 80 x 80 outside; its foot, 80 x 160, bolts to an 80 x 20 profile (12 x M4).
AXK3552 + 2 x AS3552 : bought parts, drawn as plain rings.
j1_spacer   : on the J1 rotor (three lugs in its pockets), up through the flange and the bearing; its upper part centres the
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
7. 6 long M4 through the -Y wall and j2_spacer into the J2 rotor; sleeve and M3 from outside on +Y (no washer).
"""

import math

from build123d import Box, Circle, Cylinder, Ellipse, Face, Line, Polygon, Pos, Rectangle, RectangleRounded, Rot, ThreePointArc, Wire, extrude, fillet

import fasteners as F
from parts import links as K
import params as P
from parts import wrist as W

# --- Base sleeve (world frame: table at z = 0, J1 axis = Z, plugs on +/-X)
CUP_FIT = 0.15  # air round the J1 barrel
CUP_R_IN = P.RS00_R + CUP_FIT
# Outside (owner, 2026-12-06): an 80 x 80 square, the width of an 80 x 20 profile (was 65.3: a 4 mm wall at the
# middle of each side; a square, not a circle, since 2026-11-22 so the ribs stand square on its flat +/-Y faces).
CUP_R_OUT = 40.0  # half the sleeve's side
CUP_WALL = CUP_R_OUT - CUP_R_IN  # 11.35 at the middle of each side
# 3 mm, as the fork's floor above it. It was 11 so that a folded wrist could pass the corners at any J1 angle; the
# 80 mm sleeve is in that wrist's way whatever the radius, and the 'folded' pose is dropped (owner, 2026-12-06).
SLEEVE_CORNER_R = 3.0
ROTOR_BORE_R = 18.5  # 37 mm hole in the flange round the J1 rotor (35 mm) and the spacer
POCKET_R = P.THRUST_POCKET_D / 2.0  # 26.05
# The pocket's rim stops one running clearance under the fork: it holds the lower washer and
# 1.5 mm of the 2 mm cage.
POCKET_DEPTH = P.THRUST_STACK - P.RUN_CLEAR  # 2.5
STATOR_SCREW_CIRCLE = 25.0  # J1 front face: 6 x M3 on a 50 mm circle, under the lower washer
# Their M3 cap heads (5.5 x 3) sit in counterbores F.M3.sink deep, 0.2 below the pocket floor (as at J4). Sizes: fasteners.py.
CAP_ACCESS_R = 3.4  # the screws sit 1 mm inside the pocket's wall: a scallop in the rim above each head
WINDOW_W = 20.0  # plug window
WINDOW_TOP = P.J1_STATOR_Z - 33.1  # 21.0 above the table (plugs sit at 5.9 .. 13.6)
# Foot (owner, 2026-11-21): a rectangle with rounded corners, as wide (X) as the sleeve, so it only sticks out on
# +/-Y and the plug windows on +/-X open straight off its edge.
# Owner, 2026-12-06: it sits on an 80 x 20 profile lying along Y, whose four slots are 20 mm apart (x = +/-10, +/-30).
# M4 cap screws, heads sunk FOOT_HEAD_SINK. On each side: the two screws beside the rib, 60 mm apart and 10 mm
# from the foot's long edges, and a row of four further out, 20 mm apart. The three Y figures below (first row,
# second row, foot's end) are not the owner's.
FLANGE_D = 2 * CUP_R_OUT  # 80, along X
FOOT_ROW_Y = (50.0, 70.0)  # the row of two beside the rib (10 mm outside the sleeve), the row of four (20 mm further)
FLANGE_L = 2 * (FOOT_ROW_Y[1] + 10.0)  # 160, along Y: 10 mm from the outer row to the end
FLANGE_CORNER_R = 8.0
FOOT_ROW_X = ((-30.0, 30.0), (-30.0, -10.0, 10.0, 30.0))
# Hole and counterbore sizes: fasteners.py (F.M4: 4.1 and 7.2; 4.4 and 7.6 as first drawn on 2026-12-06).
FOOT_HEAD_SINK = 3.2  # owner (not F.M4.sink, 4.2). An M4 cap head is 4 mm tall, so it stands 0.8 mm above the foot; 4.8 mm of foot under it.
# One wide rib per side (owner, 2026-11-22), square on the sleeve's +/-Y face, between the two screws of the
# first row. It stops 10 mm short of the second row, whose inner two screws are in line with it (it ran to the
# foot's end before).
RIB_W, RIB_TOP = 24.0, 40.0
RIB_TOE = FOOT_ROW_Y[1] - 10.0  # 60

# --- Turret fork (J2 frame: J2 axis along Y through the origin, Z up, J1 axis = Z)
FORK_IN = K.PIVOT_IN  # 37.0, inner faces of the walls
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
ROTOR_HEAD_SINK = 4.4  # J1 rotor screws: 4.6 mm of floor under the head + 8 mm spacer, M3x16 goes 3.4 mm into the rotor (limit 5). 2026-12-06: was 3.5 with M3x18 (4.5 in); 4.0 would give exactly the 3.0 wanted. 4.4 is not the owner's figure
SPACER_SHORT = W.SPACER_SHORT  # 0.3: the screws pull the drive wall in by this much
SPACER_R = 17.0  # as the other rotor spacers
SPACER_GUIDE_R = 17.45  # 34.9 mm: centres the cage and the upper washer (35 mm bores)


def _ring(n, radius, start):
    return [(radius * math.cos(math.radians(start + 360 / n * k)), radius * math.sin(math.radians(start + 360 / n * k))) for k in range(n)]


def _washer(za, zb):
    return K._cyl_z(P.AXK3552_OD / 2, za, zb) - K._cyl_z(P.AXK3552_ID / 2, za - 1, zb + 1)


def _j1_stator_seats():
    """J1 front face: 6 x M3 cap screws, heads in counterbores F.M3.sink below the pocket floor, under the lower washer."""
    return [F.seat((x, y, P.J1_SEAT_Z - F.M3.sink), (0, 0, 1)) for x, y in _ring(6, STATOR_SCREW_CIRCLE, 0)]


def _foot_seats():
    """The foot's twelve M4 cap screws into the profile's slots: heads sunk FOOT_HEAD_SINK into the foot's top face."""
    return [F.seat((x, sy * y, P.BASE_FOOT_T - FOOT_HEAD_SINK), (0, 0, 1)) for xs, y in zip(FOOT_ROW_X, FOOT_ROW_Y) for x in xs for sy in (-1, 1)]


def _j1_rotor_seats():
    """J1 rotor: 6 x M3 on a 27 mm circle down through the fork floor and the spacer, heads sunk ROTOR_HEAD_SINK below the floor."""
    return [F.seat((x, y, Z_FLOOR1 - ROTOR_HEAD_SINK), (0, 0, 1)) for x, y in _ring(6, 13.5, 30)]


def _j2_rotor_seats():
    """J2 rotor: 6 x M4x16 through the -Y wall and the loose disc, heads sunk K.RS10P_ROTOR_HEAD_SINK into the wall's outside face (they stand proud)."""
    return [K._seat_y(x, -(FORK_IN + FORK_WALL_T) + K.RS10P_ROTOR_HEAD_SINK, z, -1) for x, z in _ring(6, 13.5, 30)]


def base_sleeve():
    foot, z_face, z_seat = P.BASE_FOOT_T, P.J1_STATOR_Z, P.J1_SEAT_Z
    z_rim = z_seat + POCKET_DEPTH
    part = extrude(RectangleRounded(2 * CUP_R_OUT, 2 * CUP_R_OUT, SLEEVE_CORNER_R), z_rim)
    part = part + extrude(RectangleRounded(FLANGE_D, FLANGE_L, FLANGE_CORNER_R), foot)
    rib = Polygon((CUP_R_OUT - 0.5, foot), (RIB_TOE, foot), (CUP_R_OUT - 0.5, RIB_TOP), align=None)
    rib = K._prism(rib, -RIB_W / 2, RIB_W / 2)  # in the (x, z) plane, pointing along +X
    for ang in (90, 270):  # onto the +Y and -Y faces
        part = part + Rot(0, 0, ang) * rib
    part = part - K._cyl_z(CUP_R_IN, -1.0, z_face)  # the motor's bore, open underneath; its roof is the flange
    part = part - K._cyl_z(ROTOR_BORE_R, z_face - 1, z_rim + 1)
    part = part - K._cyl_z(POCKET_R, z_seat, z_rim + 1)  # bearing pocket
    for s in (-1, 1):  # plug windows, open to the bottom edge
        part = part - Pos(s * (CUP_R_IN + CUP_WALL / 2), 0, WINDOW_TOP / 2 - 0.5) * Box(CUP_WALL + 4, WINDOW_W, WINDOW_TOP + 1)
    for st in _j1_stator_seats():  # through hole to 1 mm below the stator face, counterbore to 0.5 above the pocket floor, scallop in the rim
        part = part - st * F.clearance(F.M3, P.J1_SEAT_T - F.M3.sink + 1) - st * F.counterbore(F.M3, above=0.5)
        part = part - Pos(st.position.X, st.position.Y, (z_seat + z_rim) / 2 + 0.5) * Cylinder(CAP_ACCESS_R, POCKET_DEPTH + 1)
    for st in _foot_seats():  # M4 cap screws into the profile's slots: through the foot to 1 mm below it, counterbore to 1 mm above it
        part = part - st * F.clearance(F.M4, foot - FOOT_HEAD_SINK + 1) - st * F.counterbore(F.M4, sink=FOOT_HEAD_SINK)
    return part


def j1_spacer():
    """Stepped: 34 mm through the flange and the lower washer (which stands still), 34.9 mm in the cage and the upper washer.
    Three lugs on its underside drop into the J1 rotor's three relief pockets, as the J5 spacer's (links.rs00_rotor_lugs)."""
    z_step = Z_FLOOR0 - (P.THRUST_STACK - P.AS3552_T)  # top of the lower washer
    part = K._cyl_z(SPACER_R, Z_ROTOR, z_step) + K._cyl_z(SPACER_GUIDE_R, z_step, Z_FLOOR0)
    part = K.rs00_rotor_lugs(part, Pos(0, 0, Z_ROTOR))  # motor +Z up, as drawn
    for st in _j1_rotor_seats():
        part = part - Pos(st.position.X, st.position.Y, (Z_ROTOR + Z_FLOOR0) / 2) * Cylinder(F.M3.clear_d / 2, P.J1_SPACER_T + 2)
    return part


# --- J2 end stops (owner, 2026-12-06; PROTOTYPE, branch explore/j2-stops; nothing sized for load).
# Sim J2 0 .. 180 deg = q2 -90 .. +90 (arm level, back / forward). Four pads on the fork, one per corner, one piece
# with it: blocks standing on the floor inside each wall, under the J2 plates. At either limit the sloping flank of
# each plate (between its round end and its tongue) lands flat on the top of a pad, 0.0 mm. Every side of a pad is
# vertical and it stands on the print bed (the fork prints floor down), so nothing overhangs. The flank, not the
# tongue's edge: the tongue's straight edge starts 42.7 mm from the axis, where the J6 carrier hangs when the arm
# is folded. The floor is 78 x 90 and the walls stand on its full length, so from the side they cover the pads.
STOP_Y_IN = K.UA_SEAT  # 27.5: inner face of the J2 plates; the body and the motor are inside that
STOP_X_IN = 22.0  # inner face of an ear, on the fork's floor; the pad's lowest point is then 35.9 mm from the axis (plates' round end: 32.5)
STOP_END_MARGIN = 0.3  # the pad stops this far short of the plate's neck fillet


def _stop_flank():
    """The J2 plates' flank with the arm level, in the fork's (x, z): slope angle (rad), its tangent point on the
    round end (x, z), and x where the neck fillet starts."""
    a, hw, r = K.MOTOR_GAP, K.UA_HW, K.R_LOBE
    ang = math.atan2(a, hw) - math.acos(r / math.hypot(hw, a))  # as links._plate_sketch
    x0, z0 = r * math.sin(ang), -r * math.cos(ang)
    length = math.hypot(hw - r * math.cos(ang), a - r * math.sin(ang))
    x_end = x0 + (length - K.PLATE_NECK_R * math.tan(ang / 2)) * math.cos(ang)
    return ang, x0, z0, x_end


# Owner, 2026-12-06: 39.0, so the fork's floor is 78 x 90, and the floor runs that far over its whole width (it was
# 57 with the ears standing past its ends). The plates' neck fillet starts at 39.36; the pad stops 0.36 short of it.
STOP_X_OUT = 39.0  # outer face of an ear = end of the fork's floor
assert STOP_X_OUT <= _stop_flank()[3] - STOP_END_MARGIN, "the pad would run into the plate's neck fillet"


STOP_CORNER_R = 3.0  # the floor's four corners, and from them up and round the outer edge of each wall (owner, 2026-12-06: 3, R6 was "quite something")
STOP_BEND_R = 20.0  # in a wall's outline: the bend from the straight end into the slope (owner: gradual, was a sharp corner). Not an owner figure.


def _stop_top(x):
    """Height of a pad (the plate's flank) at x."""
    ang, x0, z0, _ = _stop_flank()
    return z0 + (abs(x) - x0) * math.tan(ang)


FORK_ARCH = "bell"  # outline of the walls above the pads (owner, 2026-12-07, picked from the four drawn in views/fork_arch_view.py), see _stop_wall
BELL_CORNER_R = 6.0  # "bell" only: the outline's corner at each end of the floor


def _stop_wall(arch=None):
    """(x, z) outline of a wall with the stops (owner, 2026-12-06): the floor's full length at the foot, straight up
    each end to the top of the pad there, then an arch over the J2 axis. Seen from the side the wall covers the pads.
    arch: "tangent"   a bend of STOP_BEND_R, then straight to the R21 round end (as built);
          "tombstone" the same with the round end at the J2 plates' own radius (32.5), so wall and plate share one arc;
          "ellipse"   half an ellipse from end to end, its top where the R21 round end's was;
          "bell"      the R21 round end, flaring out to the ends in a hollow curve."""
    arch = arch or FORK_ARCH
    x, z = STOP_X_OUT, _stop_top(STOP_X_OUT)
    if arch == "ellipse":
        foot = Pos(0, (Z_FLOOR0 + z) / 2) * Rectangle(2 * x, z - Z_FLOOR0)
        return foot + ((Pos(0, z) * Ellipse(x, FORK_LOBE - z)) & (Pos(0, z + 100) * Rectangle(400, 200)))
    if arch == "bell":
        r = FORK_LOBE
        rc = (x * x + z * z - r * r) / (2 * (r - z))  # hollow arc: leaves the end level, touches the round end
        cz = z + rc  # its centre is (x, cz)
        tx, tz = r * x / (r + rc), r * cz / (r + rc)  # where it touches the round end
        a_end = math.atan2(-cz, -x)
        a_end = a_end - 2 * math.pi if a_end > 0 else a_end
        a_mid = (-math.pi / 2 + a_end) / 2
        mid = lambda sx: (sx * (x + rc * math.cos(a_mid)), cz + rc * math.sin(a_mid))  # noqa: E731
        edges = [
            Line((-x, Z_FLOOR0), (x, Z_FLOOR0)), Line((x, Z_FLOOR0), (x, z)),
            ThreePointArc((x, z), mid(1), (tx, tz)), ThreePointArc((tx, tz), (0, r), (-tx, tz)),
            ThreePointArc((-tx, tz), mid(-1), (-x, z)), Line((-x, z), (-x, Z_FLOOR0)),
        ]
        face = Face(Wire(edges))
        return fillet([v for v in face.vertices() if abs(abs(v.X) - x) < 0.01 and abs(v.Y - z) < 0.01], BELL_CORNER_R)
    r, rb = (K.R_LOBE if arch == "tombstone" else FORK_LOBE), STOP_BEND_R
    cx = x - rb  # centre of the bend, level with the pad's top: the bend leaves the straight end there
    t = math.atan2(z, cx) + math.acos((r - rb) / math.hypot(cx, z))  # direction of the slope's normal: it touches the bend and the round end
    on = lambda sx, a: (sx * (cx + rb * math.cos(a)), z + rb * math.sin(a))  # noqa: E731  (a point on a bend)
    top = (r * math.cos(t), r * math.sin(t))
    edges = [
        Line((-x, Z_FLOOR0), (x, Z_FLOOR0)), Line((x, Z_FLOOR0), (x, z)),
        ThreePointArc((x, z), on(1, t / 2), on(1, t)), Line(on(1, t), top),
        ThreePointArc(top, (0, r), (-top[0], top[1])), Line((-top[0], top[1]), on(-1, t)),
        ThreePointArc(on(-1, t), on(-1, t / 2), (-x, z)), Line((-x, z), (-x, Z_FLOOR0)),
    ]
    return Face(Wire(edges))


def _stop_profile(sx):
    """(x, z) outline of one pad block: from the fork's underside up to the plate's flank."""
    pts = [(STOP_X_IN, Z_FLOOR0), (STOP_X_OUT, Z_FLOOR0), (STOP_X_OUT, _stop_top(STOP_X_OUT)), (STOP_X_IN, _stop_top(STOP_X_IN))]
    return Polygon(*(pts if sx > 0 else [(-x, z) for x, z in reversed(pts)]), align=None)


def turret_fork(stops: bool = True, arch: str = None):
    """stops=False: the fork without the J2 end stops (checks/j2_range_check.py compares the two)."""
    y_out = FORK_IN + FORK_WALL_T
    part = Pos(0, 0, (Z_FLOOR0 + Z_FLOOR1) / 2) * Box(2 * (STOP_X_OUT if stops else FORK_HX), 2 * y_out, P.TURRET_FLOOR_T)
    # Full width up to the floor's top, then straight to the round end: the wall's edge meets the floor's
    # edge and the inside fillet ends flush with it (before: the taper started at the underside, which
    # left a ledge on the floor and the fillet's end sticking out past the wall).
    corners = [(sx * FORK_HX, z) for sx in (-1, 1) for z in (Z_FLOOR0, Z_FLOOR1)]
    hull = K._hull(W._arc(0, 0, FORK_LOBE) + corners)
    outline = Polygon(*hull, align=None) + Circle(FORK_LOBE)
    for s in (-1, 1):
        wall = K._prism(_stop_wall(arch) if stops else outline, s * FORK_IN, s * y_out)
        if stops:
            # Outer edge rounded all the way round the outline, from the floor up: the ends, the slopes, the round top.
            face = max((f for f in wall.faces() if abs(f.center().Y - s * y_out) < 1e-6), key=lambda f: f.area)
            wall = fillet([e for e in face.outer_wire().edges() if e.center().Z > Z_FLOOR0 + 0.1], STOP_CORNER_R)
            # The pads: blocks inside the wall, under the J2 plates. Cut to the wall's outline, so no corner of a pad
            # shows past the wall from the side (owner, 2026-12-07: with the bell's rounded end corner the pad's
            # square top corner stood out behind it; the pad's top is 2.3 mm shorter for it).
            behind_wall = K._prism(_stop_wall(arch), -y_out, y_out)
            for sx in (-1, 1):
                part = part + (K._prism(_stop_profile(sx), s * STOP_Y_IN, s * FORK_IN) & behind_wall)
        part = part + wall
        # The fillet is cut to the wall's own outline, so its ends follow the wall's sloping edges.
        part = part + (W._fillet_x(FORK_HX, s * FORK_IN, Z_FLOOR1, FORK_IN_FILLET, -s, 1) & K._prism(outline, -y_out, y_out))
        d = FORK_OUT_CHAMFER * math.sqrt(2)  # outside lower corner, 45 deg like the J5 carrier
        part = part - Pos(0, s * y_out, Z_FLOOR0) * Rot(45, 0, 0) * Box(2 * STOP_X_OUT + 2, d, d)  # along the ears too
    if stops:  # round the floor's four corners (the walls' ends above them are rounded already, to the same radius)
        part = part & (Pos(0, 0, Z_FLOOR0 - 1) * extrude(RectangleRounded(2 * STOP_X_OUT, 2 * y_out, STOP_CORNER_R), 200))
    for st in _j1_rotor_seats():  # through the floor to 1 mm below it, counterbore to 1 mm above it
        part = part - st * F.clearance(F.M3, P.TURRET_FLOOR_T - ROTOR_HEAD_SINK + 1) - st * F.counterbore(F.M3, sink=ROTOR_HEAD_SINK)
    for st in _j2_rotor_seats():  # through the wall to 1 mm past its inside face, counterbore to 1 mm past the outside face
        part = part - st * F.clearance(F.M4, FORK_WALL_T - K.RS10P_ROTOR_HEAD_SINK + 1) - st * F.counterbore(F.M4, sink=K.RS10P_ROTOR_HEAD_SINK)
    return K.b608_seat(part, 0.0, 0.0, y_out)  # 608 in the +Y wall


def j2_spacer():
    """Loose pass-through disc clamped between the J2 rotor and the fork's -Y wall (no screws of its own).
    On its rotor side a centre boss sits in the rotor's pilot bore and three nubs in its dowel holes (links.rs10p_rotor_boss)."""
    y_rotor = P.RS10P_STATOR_Y - P.RS10P_ROTOR_H
    y_end = -FORK_IN + SPACER_SHORT
    part = K._cyl_y(17.0, y_rotor, y_end)
    part = K.rs10p_rotor_boss(part, Pos(0, y_rotor, 0) * Rot(90, 0, 0))  # motor +Z -> -Y: its X and Y are this frame's X and Z
    for st in _j2_rotor_seats():
        part = part - K._cyl_y(F.M4.clear_d / 2, y_rotor + 1, y_end - 1, st.position.X, st.position.Z)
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


def base_joints() -> list:
    """Every screw of base_parts(), in its frame."""
    return [
        F.Joint(name="j1_stator", size=F.M3, length=6, seats=tuple(_j1_stator_seats()), into="thread:rs00 stator_front", head_part="base_sleeve"),
        F.Joint(name="base_to_profile", size=F.M4, length=None, seats=tuple(_foot_seats()), into="free:T-nuts in the slots of the 20 mm profile the foot sits on (profile and nuts not drawn); 4.8 mm of foot under the head, length not in the code", head_part="base_sleeve"),
    ]


def turret_joints() -> list:
    """Every screw of turret_parts(), in its frame. (The +Y wall's 608 runs on the upper arm's sleeve: links.upper_arm_joints.)"""
    return [
        F.Joint(name="j1_rotor", size=F.M3, length=16, seats=tuple(_j1_rotor_seats()), into="thread:rs00 rotor", head_part="turret_fork"),
        F.Joint(name="j2_rotor", size=F.M4, length=16, seats=tuple(_j2_rotor_seats()), into="thread:rs10p rotor", head_part="turret_fork", pull_in=SPACER_SHORT),  # j2_spacer is drawn SPACER_SHORT short of the wall
    ]
