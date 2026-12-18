"""Base and turret: table to the J2 axis (owner decisions of 2026-11-21 / 22). A needle thrust bearing
sits between J1's front face and the turret fork. Print-and-try: nothing here is sized for load.

base_sleeve : sleeve round the J1 motor, an octagon outside (60 x 70) with a round bore,
              open underneath, with an inward flange on top. The motor
              goes in from below and hangs from its front face on the flange (6 M3 cap screws);
              its rear cap touches nothing. The flange's top is a pocket for the bearing's lower
              washer and needle cage. Windows on +/-X for the plugs, open to the bottom edge. The
              foot, 60 x 150, bolts to a 60 x 20 profile (10 x M4).
AXK3552 + 2 x AS3552 : bought parts, drawn as plain rings.
j1_spacer   : on the J1 rotor (three lugs in its pockets), up through the flange and the bearing; its upper part centres the
              cage and the upper washer. links.rs00_thrust_spacer: one print for J1 and J4, 0.1 mm short of the stack.
turret_fork : one piece, floor on the spacer and on the upper washer, a wall on each side of the
              upper arm. Same coupling as J5: -Y wall bolts through a loose disc to the J2 rotor
              with 6 long M4 screws; +Y wall holds a 608 that runs on the upper arm's pivot sleeve.
j2_spacer   : that loose disc (links.rs10p_spacer: one print for J2 and J3; it fills the gap, no pull-in).

The J2 motor's body is on the upper arm (links.upper_arm_parts), its rotor on the fork.

Assembly order:
1. J1 motor up into the sleeve from below; 6 x M3x6 cap screws down through the pocket floor into its front face,
   heads in counterbores 0.2 mm below the floor.
2. Sleeve onto the board; plugs in through the windows.
3. Lower washer and needle cage into the pocket; j1_spacer on the rotor; upper washer over the spacer.
4. Fork: 6 x M3x18 down through the fork floor and the spacer into the J1 rotor.
5. Press a 608 into the fork's +Y wall from inside, then the pivot sleeve into the 608 from inside, collar against
   the inner ring. Sit j2_spacer on the J2 rotor, inside the arm plate's hole.
6. Lower the upper arm (J2 motor already between its plates) straight into the fork, past the sleeve's collar.
7. 6 long M4 through the -Y wall and j2_spacer into the J2 rotor; M3 from outside on +Y through the sleeve into the
   pivot plate's insert (no washer).
"""

import math

from build123d import Box, Circle, Cylinder, Ellipse, EllipticalCenterArc, Face, Line, Polygon, Pos, Rectangle, RectangleRounded, Rot, ThreePointArc, Wire, chamfer, extrude, fillet

import fasteners as F
from parts import links as K
import params as P
from parts import wrist as W

# --- Base sleeve (world frame: table at z = 0, J1 axis = Z, plugs on +/-X)
CUP_FIT = 0.15  # air round the J1 barrel
CUP_R_IN = P.RS00_R + CUP_FIT
# Outside (owner, 2026-12-15: "smaller and not to be so fat", picked from five renders): an octagon, 60 across X, the
# width of a 60 x 20 profile, and 70 along Y, so the ribs stand square on its flat +/-Y faces. It was an 80 x 80
# square with R3 corners (2026-12-06), on an 80 x 20 profile. The chamfer is not the owner's figure.
SLEEVE_HX, SLEEVE_HY = 30.0, 35.0  # half the sleeve's size across and along the profile
SLEEVE_CHAMFER = 12.0  # the four vertical corners: 8.8 mm of wall there
SLEEVE_WALL_X = SLEEVE_HX - CUP_R_IN  # 1.35 at the middle of the +/-X sides (the plug windows are in them); 6.35 on +/-Y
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
# Owner, 2026-12-15: it sits on a 60 x 20 profile lying along Y, whose three slots are 20 mm apart (x = 0, +/-20), or
# on a 40 x 20 lying across under each end (the two rows are 20 mm apart). It was an 80 x 20 (2026-12-06).
# M4 cap screws, heads sunk FOOT_HEAD_SINK. On each side: two screws beside the rib, 40 mm apart and 10 mm
# from the foot's long edges, then the rib's toe, then a row of three further out, 20 mm apart. The three Y figures
# below (first row, second row, foot's end) are not the owner's.
FLANGE_D = 2 * SLEEVE_HX  # 60, along X
FOOT_ROW_Y = (SLEEVE_HY + 10.0, SLEEVE_HY + 30.0)  # 45, 65: the row of two beside the rib (10 mm outside the sleeve), the row of three (20 mm further)
FLANGE_L = 2 * (FOOT_ROW_Y[1] + 10.0)  # 150, along Y: 10 mm from the outer row to the end
FLANGE_CORNER_R = 8.0
FOOT_ROW_X = ((-20.0, 20.0), (-20.0, 0.0, 20.0))
# Hole and counterbore sizes: fasteners.py (F.M4: 4.1 and 7.2; 4.4 and 7.6 as first drawn on 2026-12-06).
FOOT_HEAD_SINK = 3.2  # owner (not F.M4.sink, 4.2). An M4 cap head is 4 mm tall, so it stands 0.8 mm above the foot; 4.8 mm of foot under it.
# One wide rib per side (owner, 2026-11-22), square on the sleeve's +/-Y face, between the two screws of the
# first row. It stops 10 mm short of the second row, whose middle screw is in line with it (it ran to the
# foot's end before).
RIB_W, RIB_TOP = 24.0, 40.0
RIB_TOE = FOOT_ROW_Y[1] - 10.0  # 55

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


def _ring(n, radius, start):
    return [(radius * math.cos(math.radians(start + 360 / n * k)), radius * math.sin(math.radians(start + 360 / n * k))) for k in range(n)]


def _washer(za, zb):
    return K._cyl_z(P.AXK3552_OD / 2, za, zb) - K._cyl_z(P.AXK3552_ID / 2, za - 1, zb + 1)


def _j1_stator_seats():
    """J1 front face: 6 x M3 cap screws, heads in counterbores F.M3.sink below the pocket floor, under the lower washer."""
    return [F.seat((x, y, P.J1_SEAT_Z - F.M3.sink), (0, 0, 1)) for x, y in _ring(6, STATOR_SCREW_CIRCLE, 0)]


def _foot_seats():
    """The foot's ten M4 cap screws into the profile's slots: heads sunk FOOT_HEAD_SINK into the foot's top face."""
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
    part = extrude(chamfer(Rectangle(2 * SLEEVE_HX, 2 * SLEEVE_HY).vertices(), SLEEVE_CHAMFER), z_rim)
    part = part + extrude(RectangleRounded(FLANGE_D, FLANGE_L, FLANGE_CORNER_R), foot)
    rib = Polygon((SLEEVE_HY - 0.5, foot), (RIB_TOE, foot), (SLEEVE_HY - 0.5, RIB_TOP), align=None)
    rib = K._prism(rib, -RIB_W / 2, RIB_W / 2)  # in the (x, z) plane, pointing along +X
    for ang in (90, 270):  # onto the +Y and -Y faces
        part = part + Rot(0, 0, ang) * rib
    part = part - K._cyl_z(CUP_R_IN, -1.0, z_face)  # the motor's bore, open underneath; its roof is the flange
    part = part - K._cyl_z(ROTOR_BORE_R, z_face - 1, z_rim + 1)
    part = part - K._cyl_z(POCKET_R, z_seat, z_rim + 1)  # bearing pocket
    for s in (-1, 1):  # plug windows, open to the bottom edge
        part = part - Pos(s * (CUP_R_IN + SLEEVE_WALL_X / 2), 0, WINDOW_TOP / 2 - 0.5) * Box(SLEEVE_WALL_X + 4, WINDOW_W, WINDOW_TOP + 1)
    for st in _j1_stator_seats():  # through hole to 1 mm below the stator face, counterbore to 0.5 above the pocket floor, scallop in the rim
        part = part - st * F.clearance(F.M3, P.J1_SEAT_T - F.M3.sink + 1) - st * F.counterbore(F.M3, above=0.5)
        part = part - Pos(st.position.X, st.position.Y, (z_seat + z_rim) / 2 + 0.5) * Cylinder(CAP_ACCESS_R, POCKET_DEPTH + 1)
    for st in _foot_seats():  # M4 cap screws into the profile's slots: through the foot to 1 mm below it, counterbore to 1 mm above it
        part = part - st * F.clearance(F.M4, foot - FOOT_HEAD_SINK + 1) - st * F.counterbore(F.M4, sink=FOOT_HEAD_SINK)
    # J1's hard stop (see links.DOG_R): the bore opened to a ring all round, less the fixed block in the plate's lower half.
    at, pz = Pos(0, 0, P.J1_ROTOR_Z), K.DOG_PLATE_Z
    part = part - at * (K._cyl_z(K.DOG_POCKET_R, pz[0] - 0.5, pz[1] + 0.5) - K._cyl_z(ROTOR_BORE_R - 0.5, pz[0] - 1, pz[1] + 1))
    return part + at * _j1_block()


# --- J1 hard stop, +/-210 (owner, 2026-12-15 / 16; nothing sized for load). links.DOG_R has the principle. In the spacer's frame.
J1_BLOCK_HALF = 35.0  # fixed block, about links.DOG_AT (+Y: owner)
J1_BLOCK_Z = (K.DOG_PLATE_Z[0], 1.2)  # lower half of the plate; the dog passes 0.4 above it
J1_SHUTTLE_ARC = 100.0
J1_TRAVEL = 720.0 - 2 * K.DOG_HALF - 2 * J1_BLOCK_HALF - 2 * J1_SHUTTLE_ARC  # 420
SHUTTLE_R = (18.8, 20.2)  # in the ring r 18.5 .. 20.5
SHUTTLE_IN_R = 17.3  # its upper part reaches in over the rotor, so the dog meets 2.7 mm of it
assert J1_TRAVEL == 420.0


def _j1_block():
    """The fixed block. Its two ends are flanks of the dog's strip, so the shuttle's ends fit dog and block alike."""
    r0, r1, inner = ROTOR_BORE_R, K.DOG_POCKET_R + 0.5, J1_BLOCK_HALF - K.DOG_HALF
    part = K._sector(r0, r1, -inner, inner, *J1_BLOCK_Z)
    for q in (-inner, inner):
        part = part + Rot(0, 0, q) * K.dog_strip(r0, r1, *J1_BLOCK_Z)
    return Rot(0, 0, K.DOG_AT) * part


def j1_shuttle():
    """Loose piece in the base sleeve's ring, drawn about +X in the spacer's frame. It lies on J1's stator face. Each end is cut
    to the dog's flank. Goes in after the J1 motor is screwed up into the sleeve, before the spacer and the lower washer."""
    reach = K.DOG_HALF + J1_SHUTTLE_ARC / 2
    part = K._sector(SHUTTLE_R[0], SHUTTLE_R[1], -reach, reach, K.DOG_PLATE_Z[0] + 0.1, K.DOG_Z[1])
    part = part + K._sector(SHUTTLE_IN_R, SHUTTLE_R[0] + 0.2, -reach, reach, 0.3, K.DOG_Z[1])
    for q in (-reach, reach):
        part = part - Rot(0, 0, q) * K.dog_strip(10.0, 30.0, K.DOG_PLATE_Z[0] - 1, K.DOG_Z[1] + 1)
    return part


def j1_shuttle_angle(q1):
    """Where the shuttle's middle sits (deg, base frame) once the dog has pushed it; opposite the block when the dog is not on it."""
    reach = K.DOG_HALF + J1_SHUTTLE_ARC / 2
    if q1 + reach > 180.0:
        return K.DOG_AT + q1 + reach
    if q1 - reach < -180.0:
        return K.DOG_AT + q1 - reach
    return K.DOG_AT + 180.0


def j1_spacer():
    """The spacer on the J1 rotor, up through the flange and the bearing: links.rs00_thrust_spacer, the same print as J4's."""
    return Pos(0, 0, Z_ROTOR) * K.rs00_thrust_spacer()  # motor +Z up, as drawn


# --- J2 end stops (owner, 2026-12-06; PROTOTYPE, branch explore/j2-stops; nothing sized for load).
# Sim J2 0 .. 180 deg = q2 -90 .. +90 (arm level, back / forward). Four pads on the fork, one per corner, one piece
# with it: blocks standing on the floor inside each wall, under the J2 plates. At either limit the sloping flank of
# each plate (between its round end and its tongue) lands flat on the top of a pad, 0.0 mm. Every side of a pad is
# vertical and it stands on the print bed (the fork prints floor down), so nothing overhangs. The flank, not the
# tongue's edge: the tongue's straight edge starts 42.7 mm from the axis, where the J6 carrier hangs when the arm
# is folded. The floor is 65 x 90 and the walls stand on its full length, so from the side they cover the pads.
STOP_Y_IN = K.UA_SEAT  # 27.5: inner face of the J2 plates; the body and the motor are inside that
STOP_X_IN = 22.0  # inner face of an ear, on the fork's floor; the pad's lowest point is then 34.5 mm from the axis (35.9 under the straight flank; plates' round end: 32.5)
STOP_END_MARGIN = 0.3  # the pad stops this far short of the plate's neck fillet (straight flank) or of the tongue's straight edge (arc)
# Owner, 2026-12-18: the plates' flank is one arc now (links.PLATE_NECK = "arc", R70.6, 2026-12-17), not a straight
# line: it lies up to 1.5 mm inside the old flank, so the flat pads no longer met it (1.500 mm of air at q2 = +/-90,
# found in j2_stop_check.txt after the merge). The pads' tops are that arc: the plate lands on them face to face.


def _stop_arc():
    """The J2 plates' one-arc flank (links.PLATE_NECK "arc" or a radius) with the arm level, in the fork's (x, z):
    its radius, its centre (x, z), and x where it leaves the round end. It meets the tongue's straight edge at the
    centre's x."""
    hw, r = K.UA_HW, K.R_LOBE
    if K.PLATE_NECK == "spline":
        raise NotImplementedError("J2 stop pads are drawn for the straight flank and for the one-arc flank, not for the spline")
    rho = K.plate_neck_arc_r(K.MOTOR_GAP, hw) if K.PLATE_NECK == "arc" else float(K.PLATE_NECK)
    cx = math.sqrt((r + rho) ** 2 - (hw + rho) ** 2)  # along the link: MOTOR_GAP for "arc"
    return rho, cx, -(hw + rho), r * cx / (r + rho)


def _stop_span():
    """x from .. to over which the plates' flank (straight, or the arc) runs with the arm level: a pad lies inside it."""
    if K.PLATE_NECK == "taper":
        _, x0, _, x_end = _stop_flank()
        return x0, x_end
    _, cx, _, x_tan = _stop_arc()
    return x_tan, cx


def _stop_flank():
    """The J2 plates' straight flank (links.PLATE_NECK = "taper") with the arm level, in the fork's (x, z): slope
    angle (rad), its tangent point on the round end (x, z), and x where the neck fillet starts."""
    a, hw, r = K.MOTOR_GAP, K.UA_HW, K.R_LOBE
    ang = math.atan2(a, hw) - math.acos(r / math.hypot(hw, a))  # as links._plate_sketch
    x0, z0 = r * math.sin(ang), -r * math.cos(ang)
    length = math.hypot(hw - r * math.cos(ang), a - r * math.sin(ang))
    x_end = x0 + (length - K.PLATE_NECK_R * math.tan(ang / 2)) * math.cos(ang)
    return ang, x0, z0, x_end


# Owner, 2026-12-15: 32.5, so the fork's floor is 65 x 90 and a pad is 10.5 mm long (2026-12-06: 39.0, 78 x 90, 17 mm;
# before that 57 with the ears standing past its ends). The floor runs that far over its whole width. The plates' neck
# fillet starts at 39.36.
STOP_X_OUT = 32.5  # outer face of an ear = end of the fork's floor
assert STOP_X_OUT <= _stop_span()[1] - STOP_END_MARGIN, "the pad would run past the end of the plate's flank"
assert STOP_X_IN >= _stop_span()[0], "the pad would start under the plate's round end"
assert STOP_X_OUT > FORK_LOBE, "the walls' flare needs the floor to end outside the round end"


STOP_CORNER_R = 3.0  # the floor's four corners, and from them up and round the outer edge of each wall (owner, 2026-12-06: 3, R6 was "quite something")
STOP_BEND_R = 20.0  # in a wall's outline: the bend from the straight end into the slope (owner: gradual, was a sharp corner). Not an owner figure.


def _stop_top(x):
    """Height of a pad (the plate's flank) at x."""
    if K.PLATE_NECK == "taper":
        ang, x0, z0, _ = _stop_flank()
        return z0 + (abs(x) - x0) * math.tan(ang)
    rho, cx, cz, _ = _stop_arc()
    return cz + math.sqrt(rho * rho - (abs(x) - cx) ** 2)


FORK_ARCH = "bell"  # outline of the walls above the pads (owner, 2026-12-07, picked from the four drawn in views/fork_arch_view.py), see _stop_wall
BELL_CORNER_R = 6.0  # "bell" only: the outline's corner at each end of the floor


def _stop_wall(arch=None):
    """(x, z) outline of a wall with the stops (owner, 2026-12-06): the floor's full length at the foot, straight up
    each end to the top of the pad there, then an arch over the J2 axis. Seen from the side the wall covers the pads.
    arch: "tangent"   a bend of STOP_BEND_R, then straight to the R21 round end (as built);
          "tombstone" the same with the round end at the J2 plates' own radius (32.5), so wall and plate share one arc;
          "ellipse"   half an ellipse from end to end, its top where the R21 round end's was;
          "bell"      the R21 round end, flaring out to the ends in a hollow curve: a quarter ellipse from the round
                      end's side, where it is vertical, to the pad's top at the floor's end, where it is level
                      (owner, 2026-12-16: vertical tangent at the round end, no straight; picked from five renders.
                      It was one arc, level at the end, that met the round end wherever it touched it: at 78 mm
                      nearly at its side, at 65 well under it, so the outline necked in)."""
    arch = arch or FORK_ARCH
    x, z = STOP_X_OUT, _stop_top(STOP_X_OUT)
    if arch == "ellipse":
        foot = Pos(0, (Z_FLOOR0 + z) / 2) * Rectangle(2 * x, z - Z_FLOOR0)
        return foot + ((Pos(0, z) * Ellipse(x, FORK_LOBE - z)) & (Pos(0, z + 100) * Rectangle(400, 200)))
    if arch == "bell":
        r = FORK_LOBE
        # Quarter ellipses centred level with the J2 axis over the floor's ends: semi-axes x - r across, -z down.
        edges = [
            Line((-x, Z_FLOOR0), (x, Z_FLOOR0)), Line((x, Z_FLOOR0), (x, z)),
            EllipticalCenterArc((x, 0), x - r, -z, 180, arc_size=90), ThreePointArc((r, 0), (0, r), (-r, 0)),
            EllipticalCenterArc((-x, 0), x - r, -z, 270, arc_size=90), Line((-x, z), (-x, Z_FLOOR0)),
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
    if K.PLATE_NECK == "taper":
        return Polygon(*(pts if sx > 0 else [(-x, z) for x, z in reversed(pts)]), align=None)
    x_mid = (STOP_X_IN + STOP_X_OUT) / 2
    a, b, c, d, m = [(sx * x, z) for x, z in pts + [(x_mid, _stop_top(x_mid))]]  # the top is the plate's own arc, not its chord
    edges = [Line(a, b), Line(b, c), ThreePointArc(c, m, d), Line(d, a)] if sx > 0 else [Line(a, d), ThreePointArc(d, m, c), Line(c, b), Line(b, a)]
    face = Face(Wire(edges))  # counter-clockwise on both sides: a mirrored wire run the same way round faces -Z, and K._prism then extrudes it to the wrong side
    assert face.normal_at().Z > 0, "pad profile faces the wrong way"
    return face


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
    """The loose disc between the J2 rotor and the fork's -Y wall: links.rs10p_spacer, the same print as the J3 one."""
    return K.rs10p_spacer()


def base_parts() -> list:
    """In the world frame (fixed to the table). The needle cage turns at half speed; it is a plain ring here."""
    z = P.J1_SEAT_Z
    return [
        ("base_sleeve", base_sleeve(), "LightSteelBlue"),
        ("as3552_j1_lower", _washer(z, z + P.AS3552_T), "Silver"),
        ("axk3552_j1", _washer(z + P.AS3552_T, z + P.AS3552_T + P.AXK3552_T), "Goldenrod"),
        ("j1_shuttle", Pos(0, 0, P.J1_ROTOR_Z) * Rot(0, 0, j1_shuttle_angle(0.0)) * j1_shuttle(), "Peru"),  # loose; drawn opposite the block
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
        F.Joint(name="j1_rotor", size=F.M3, length=16, seats=tuple(_j1_rotor_seats()), into="thread:rs00 rotor", head_part="turret_fork", pull_in=K.THRUST_SPACER_SHORT),  # j1_spacer is drawn THRUST_SPACER_SHORT short of the fork floor
        F.Joint(name="j2_rotor", size=F.M4, length=16, seats=tuple(_j2_rotor_seats()), into="thread:rs10p rotor", head_part="turret_fork"),  # j2_spacer fills the gap: nothing for the screws to close
    ]
