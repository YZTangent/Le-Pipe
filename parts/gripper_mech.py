"""Gripper mechanism on the gripper motor's output face: PROTOTYPE, best-effort copy of the
Maker Arm gripper (carryover/maker_arm_reference, meshes part_026/027/031-034/043/045).

What the Maker Arm meshes show (measured, in this file's frame):
- rail carrier (part_026): a ring bolted to the motor's front face with one arm out each side
  along the rail. The arms are low next to the ring (the crank sweeps over them) and step up
  to the rail seat 12.6 mm above the motor face. The rail itself bridges the gap over the crank.
- MGN7 rail, 160 mm; one MGN7C carriage per jaw.
- jaw = mount block on the carriage + a wedge finger screwed to it (4 corner screws).
- each jaw's rod pin hangs off the mount block 16 mm to the side of the rail; the rod end
  lies BESIDE the rail, at the rail's height (not under a plate).
The crank and the rods are not in the Maker Arm meshes: those are worked out here.

Differences from the Maker Arm (owner): carrier ring fits the EL05 (was RS00), finger 70 mm
(was 80).

Frame: Z = 0 at the gripper motor's output face, +Z towards the fingertips, X along the rail,
motor axis on Z. Jaw A is on +X, jaw B is jaw A turned 180 deg about Z. In the arm this is the
L6 frame moved out by P.GRIP_FACE_Z and turned by P.GRIP_RAIL_CLOCK. The gripper motor keeps its
P.GRIP_MOTOR_CLOCK in L6, so in this frame it sits at MOTOR_ANGLE and the carrier's eight screw
holes are turned by that angle.

Assembly order:
1. grip_carrier -> motor front face: 8 x M3x6 cap screws, heads in counterbores 0.2 mm under the ring's top (the crank
   sweeps over them). M3x6: 3.1 mm into a thread 4.8 deep in the STEP (6 in the manual); the M3x8 named here before 2026-12-04 would go 5.1.
   The gusset on the side of each rail arm is the crank's stop at full open.
2. grip_crank -> rotor: 3 x M4x8, heads sunk; the rotor's three pins in their holes.
3. Rail -> carrier arms: 4 x M2 per arm. Carriages on the rail.
4. Rods: 2 x 683ZZ (3 x 7 x 3) in each eye. Crank end: M3 down through the eye into a nut
   under the crank.
5. grip_jaw_block -> carriage: 4 x M2. Jaw end of the rod: M3 down through the block and the
   eye, nut underneath.
6. grip_finger -> block: 4 x M3 through the finger's foot, in the open corners beside its core.
   Rubber pad (2 mm, 12 mm tall, full width: 20 mm at the tip, 27.4 mm at its lower edge) glued onto the step at the tip of each gripping face.
7. grip_end_cover (TPU) -> pushed onto each arm end from outside until its two ribs snap into
   the grooves in the arm's sides. No screws.
"""

import math

from build123d import Axis, Box, Circle, Cylinder, Plane, Polygon, Pos, RectangleRounded, Rot, extrude, fillet

import fasteners as F
import lib.mgn7c_linear_guide as G
import params as P
from lib import robstride_el05 as E

# --- Travel and linkage
JAW_OPEN = P.JAW_OPEN_MM  # owner: opening between the two gripping faces
MOTOR_ANGLE = P.GRIP_MOTOR_CLOCK - P.GRIP_RAIL_CLOCK  # gripper motor about Z, in this file's frame
STROKE = JAW_OPEN / 2  # per jaw
RAIL_L = 160.0
CAR_X0 = 16.25  # carriage centre when closed (Maker Arm: carriage 5 .. 27.5 from the centre line)
PIN_Y = 16.0  # jaw rod pin, to the side of the rail (Maker Arm)
CRANK_R = 30.5  # crank pin radius: smallest that keeps the rod eyes 1.5 mm off the carriages
PHI_OPEN = math.degrees(math.acos(STROKE / (2 * CRANK_R)))  # crank angle from the rail, jaws open
PHI_CLOSED = 180.0 - PHI_OPEN
ROD_L = math.hypot(CAR_X0 + STROKE / 2, PIN_Y - CRANK_R * math.sin(math.radians(PHI_OPEN)))

# --- Heights above the motor face (Maker Arm values unless noted)
# Owner, 2026-11-24: cap screws, no countersinks. The ring is 1.5 mm thicker than the Maker Arm's 4.6 so
# the eight counterbored M3 heads keep 2.9 mm of ring under them, and everything above it is 1.5 mm higher.
GRIP_LIFT = 1.5
Z_RING = 4.6 + GRIP_LIFT  # 6.1: top of the carrier ring and of the low part of the arms
Z_CRANK0, Z_CRANK1 = 5.6 + GRIP_LIFT, 10.6 + GRIP_LIFT  # crank bar (worked out: between the ring and the rods)
Z_ROD0, Z_ROD1 = 11.6 + GRIP_LIFT, 17.6 + GRIP_LIFT  # rods, beside the rail
Z_SEAT = 12.6 + GRIP_LIFT  # 14.1: rail seat. Its own number since 2026-12-06: params.GRIP_RAIL_SEAT is now the rack gripper's (the arm builds gripper_rack.py)
Z_STOP = Z_SEAT + 5.0  # end stops, a little above the rail's top
Z_CAR_TOP = Z_SEAT + G.CAR_TOP  # 22.1
Z_BLOCK0, Z_BLOCK1 = 18.1 + GRIP_LIFT, 28.6 + GRIP_LIFT  # jaw mount block
Z_BLOCK_THIN = 22.0 + GRIP_LIFT  # underside of the block on the side away from its rod: the other jaw's
#                      crank pin head passes under it when the jaws are closed
FINGER_L = P.JAW_L  # owner (Maker Arm: 80), from the block's top face to the tip

# --- Plan sizes
R_MOTOR = E.STATOR_HOUSING_RADIUS  # 23
# The ring stands 2 mm proud of the motor (was flush) and its bore is 1 mm smaller (was 17.5), so each
# counterbore (17.8 .. 23.7 mm from the axis) keeps about 1.3 mm of wall on both sides.
R_RING = R_MOTOR + 2.0  # 25
R_BORE = 16.5  # carrier ring bore: 1.5 mm round the crank's hub (15) on the rotor
ARM_HALF_W = 6.0
X_ARM_UP = 24.0  # the arms step up to the rail seat from here out; the crank bar reaches 21.6
X_STOP = RAIL_L / 2
STOP_T = 3.0
BLOCK_HALF_L = G.CAR_L / 2  # 11.25, along the rail
BLOCK_HALF_W = 20.0
EYE_R, BRG_R = 5.5, 3.55  # rod eye and its bore for 683ZZ bearings
ROD_HALF_W = 3.0
BAR_HALF_W = 5.0
# Screw holes, cap-head counterbores and the nut pockets take their sizes from fasteners.py (owner, 2026-12-04: M3 3.1 / 5.8, M4 4.1 / 7.2; M2 as it was).
CARRIAGE_HEAD_SINK = 2.5  # the carriage screws' M2 heads are sunk this deep, not F.M2.sink (2.2); it sets how far the screws reach
M4_UNDER_HEAD = 5.5  # an M4x8 then goes 2.5 mm into the rotor (tip limit 2.7; thread 2.8 in the STEP, 3.0 in the manual)
M4_USED = (1, 3, 5)
NUT_H = 2.6  # depth of the hex pocket (F.M3.nut_pocket_af across flats, corners along the bar) for the M3 nut under each crank pin; a round 6.6 mm pocket before 2026-12-04
PIN_LIP_R = 2.4  # lip on the crank round each pin, under the rod bearing's inner ring
PIN_LIP_GAP = 0.2  # the lip is drawn this far short of the rod's underside; the pin's nut closes it
JAW_CORNER_R = 3.5  # plan corners of the jaw block and of the finger's foot (owner: fillet)
# Open stop (owner, 2026-11-22): a gusset on the side of each rail arm that the crank lands on at
# full open, so the carrier itself keeps the crank from turning further. Its face is the crank's own
# outline at PHI_OPEN: the bar's flat flank, then round the eye. Only the open end has one.
OPEN_STOP_Y = PIN_Y - F.NUT_M3_AC / 2 - 1.3  # 11.5: the gusset's outer edge, 1.3 mm short of the M3 nut (6.4 across corners) under the jaw's rod pin, which passes at y = 16
OPEN_STOP_LAND = 1.5  # flat past the end of the face, before the gusset slopes back to the arm
OPEN_STOP_RUN = 3.5  # length of that slope along the arm

# --- End covers (owner): TPU, one on each arm end, over the end stop
COVER_WALL = 3.5  # TPU under and beside the arm
COVER_END = 4.0  # TPU beyond the end stop: the bumper
COVER_TOP = 3.4  # TPU over the end stop
COVER_X0 = 64.0  # inner end of the sleeve part
COVER_TALL_X0 = X_STOP  # the tall part's inner face: the jaw block lands flat on it when fully open (owner: snug)
COVER_SLEEVE_Z1 = 11.0 + GRIP_LIFT  # 12.5: the sleeve's side walls stop below the rods (13.1) and the carriages (15.6)
COVER_FIT = 0.1  # air between the cover and the arm
COVER_R = 3.0  # fillet on the outside edges (owner: aggressive). The two faces that look at the
#                mechanism (the sleeve's top and the tall part's inner face) keep square edges (owner)
SNAP_X, SNAP_R = 70.0, 2.0  # groove in each side of the arm (owner: bigger); the cover's ribs are 0.1 smaller
# Finger (owner): gripping face as wide as the block, 20 mm tip (Maker Arm: 24 mm finger, 8 mm
# tip), no round access bores. The finger is a full-width foot on the block, a solid core up the
# middle as deep as the block, and a full-width face plate carrying the gripping face. The four
# screws stand on the foot in the open corners beside the core and behind the face plate, reached
# straight from above.
# 2026-11-29 (owner: "i dont like how thin the connection between the face and the base is"; picked
# from six rendered looks, after the Maker Arm's solid wedge): the slot down the core's back is
# gone, the 15 mm root fillet and its four screw-head pockets are gone, and the corner between the
# face plate's back and the core's side is one fillet centred on the front screw. A 45 deg chamfer
# across the full width joins the finger's underside to the gripping face (owner, same day: "start
# from the bottom"; it started halfway up the foot before, at the foot's top before that).
FINGER_XY = [(x, sy * 15.5) for x in (-6.0, 6.5) for sy in (-1, 1)]  # Maker Arm: (+/-8, +/-16)
FINGER_TIP_W = 20.0
FINGER_SEAT = 6.4  # foot thickness = plastic under the screw heads
FINGER_HEAD_R = 3.0  # room round an M3 cap head (5.5 mm); also the radius of the fillet round each front screw (the largest that clears the head with the face plate and the core where they are). Stays here, not F.M3.cbore_d / 2: it shapes the finger, it is not a counterbore
FINGER_SPINE_HW = 15.5 - FINGER_HEAD_R  # 12.5: the core is 25 mm wide
FINGER_WING_X = -6.0 - FINGER_HEAD_R  # -9: back of the face plate, in the jaw's frame
FINGER_FACE_Z = CAR_X0 - BLOCK_HALF_L  # 5.0: top of the 45 deg chamfer, which starts at the finger's underside; the gripping face is flat and full width from here up
# Rubber pad (owner): 2 mm thick, across the WHOLE width of the gripping face right at the tip.
# Its seat is a flat step as deep as the pad, open at the tip's end and at both sides; the pad
# follows the finger's outline (20 mm wide at the tip, 27.4 mm at its lower edge) and sits FLUSH
# with the gripping face (owner asked why it stuck out). Flush pads keep the full 105 mm opening.
PAD_H, PAD_T = 12.0, 2.0  # along the finger, thickness
PAD_SINK = PAD_T  # depth of the step
FINGER_TIP_T = 4.0  # finger thickness at the tip (was 2.5, Maker Arm): leaves 2 mm behind the pad
PAD_FIT = 0.2  # the step runs this far below the pad's lower edge

def stroke_at(phi: float) -> float:
    """Travel of one jaw from closed, for the crank at `phi` degrees from the rail."""
    p = math.radians(phi)
    return CRANK_R * math.cos(p) + math.sqrt(ROD_L**2 - (PIN_Y - CRANK_R * math.sin(p)) ** 2) - CAR_X0


def phi_at(opening: float) -> float:
    """Crank angle for a given opening between the gripping faces (bisection)."""
    lo, hi = PHI_OPEN, PHI_CLOSED
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if stroke_at(mid) < opening / 2 else (mid, hi)
    return (lo + hi) / 2


def _cyl(r, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, z1 - z0)


def _box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def _prism_y(points_xz, y0, y1):
    """Extrude an (x, z) outline along Y from y0 to y1."""
    return Pos(0, y0, 0) * extrude(Plane.XZ * Polygon(*points_xz, align=None), y1 - y0, dir=(0, 1, 0))


def _prism_x(points_yz, x0, x1):
    """Extrude a (y, z) outline along X from x0 to x1."""
    return Pos(x0, 0, 0) * extrude(Plane.YZ * Polygon(*points_yz, align=None), x1 - x0, dir=(1, 0, 0))


def _rounded_box(x0, x1, y0, y1, z0, z1, r):
    """Box with its four vertical corners rounded."""
    plan = Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * RectangleRounded(x1 - x0, y1 - y0, r)
    return extrude(plan, z1 - z0, dir=(0, 0, 1))


def _carrier_seats():
    """Motor front face: 8 x M3 cap screws (the motor is clocked by MOTOR_ANGLE), heads sunk F.M3.sink below the ring's top."""
    c, sn = math.cos(math.radians(MOTOR_ANGLE)), math.sin(math.radians(MOTOR_ANGLE))
    return [F.seat((c * mx - sn * my, sn * mx + c * my, Z_RING - F.M3.sink), (0, 0, 1)) for mx, my in E.STATOR_FRONT_MOUNT_HOLES_XY]


def _rail_seats():
    """Rail screws (M2) into the carrier's two arms: heads in the rail's own counterbores. The rail's holes over the gap between the arms stay empty."""
    z = Z_SEAT + G.RAIL_H - G.RAIL_CBORE_H
    return [F.seat((x, 0, z), (0, 0, 1)) for x in G.rail_hole_xs(RAIL_L) if abs(x) > X_ARM_UP + 2]


def _crank_rotor_seats():
    """Rotor: 3 x M4 into 3 of its 6 holes, heads sunk in the crank's top with M4_UNDER_HEAD under them (crank's own frame)."""
    return [F.seat((*E.ROTOR_MOUNT_HOLES_XY[k], M4_UNDER_HEAD), (0, 0, 1)) for k in M4_USED]


def _crank_pin_seats():
    """The two crank pins (A on +X, B on -X; crank's own frame): M3 down through the rod eye's two bearings, head on the upper one's inner ring at the rod's top."""
    return [F.seat((s * CRANK_R, 0, Z_ROD1), (0, 0, 1)) for s in (1, -1)]


def _carriage_seats():
    """Jaw block to its carriage: 4 x M2, heads sunk CARRIAGE_HEAD_SINK into the block's top (jaw's frame)."""
    return [F.seat((x, y, Z_BLOCK1 - CARRIAGE_HEAD_SINK), (0, 0, 1)) for x, y in G.CAR_HOLES_XY]


def _finger_seats():
    """Finger to jaw block: 4 x M3, heads on the finger's foot (jaw's frame)."""
    return [F.seat((x, y, Z_BLOCK1 + FINGER_SEAT), (0, 0, 1)) for x, y in FINGER_XY]


def _rod_pin_seat():
    """Jaw end of the rod: M3 down through the block and the rod eye, head sunk F.M3.sink into the block's top, under the finger (jaw's frame)."""
    return F.seat((0, -PIN_Y, Z_BLOCK1 - F.M3.sink), (0, 0, 1))


def carrier():
    """Ring on the motor's front face + two arms carrying the rail."""
    x_fair = 45.0  # the ring fairs into the arms out to here
    plan = Circle(R_RING) + Polygon(
        (0, R_RING), (x_fair, ARM_HALF_W), (x_fair, -ARM_HALF_W), (0, -R_RING),
        (-x_fair, -ARM_HALF_W), (-x_fair, ARM_HALF_W), align=None,
    )
    part = extrude(plan, Z_RING, dir=(0, 0, 1))
    for s in (-1, 1):
        x0, x1 = sorted((s * X_ARM_UP, s * X_STOP))
        part = part + _box(x0, x1, -ARM_HALF_W, ARM_HALF_W, 0, Z_SEAT)
        x0, x1 = sorted((s * X_STOP, s * (X_STOP + STOP_T)))
        part = part + _box(x0, x1, -ARM_HALF_W, ARM_HALF_W, 0, Z_STOP)
    for turn in (0, 180):
        part = part + Rot(0, 0, turn) * _open_stop()
    part = part - _cyl(R_BORE, -1, Z_RING + 1)
    for st in _carrier_seats():  # 8 x M3 cap screws: hole to 1 mm below the ring, counterbore to 1 mm above it
        part = part - st * F.clearance(F.M3, Z_RING - F.M3.sink + 1) - st * F.counterbore(F.M3)
    for st in _rail_seats():  # rail screws: 2.0 mm holes the M2 screws cut their own thread in
        part = part - _cyl(F.M2_PILOT_D / 2, -1, Z_SEAT + 1, st.position.X, 0)
    for sx in (-1, 1):  # grooves the TPU end covers snap into
        for sy in (-1, 1):
            part = part - _cyl(SNAP_R, -1, Z_SEAT + 1, sx * SNAP_X, sy * ARM_HALF_W)
    return part


def _open_stop():
    """Gusset on the -Y side of the +X arm: stops crank end A at PHI_OPEN. The other arm's is this
    one turned 180 deg about Z, so the two contacts load the rotor with a pure couple."""
    p = math.radians(PHI_OPEN)
    x_face_end = CRANK_R * math.cos(p) + math.sqrt(EYE_R**2 - (OPEN_STOP_Y - CRANK_R * math.sin(p)) ** 2)  # where the eye's circle crosses the outer edge
    x_land = x_face_end + OPEN_STOP_LAND
    blank = extrude(Polygon(
        (X_ARM_UP, -ARM_HALF_W), (X_ARM_UP, -OPEN_STOP_Y), (x_land, -OPEN_STOP_Y),
        (x_land + OPEN_STOP_RUN, -ARM_HALF_W), align=None,
    ), Z_CRANK1, dir=(0, 0, 1))
    swept = _box(-CRANK_R, CRANK_R, -BAR_HALF_W, BAR_HALF_W, -1, Z_CRANK1 + 1) + _cyl(EYE_R, -1, Z_CRANK1 + 1, CRANK_R)
    return blank - Rot(0, 0, -PHI_OPEN) * swept


def end_cover():
    """TPU cover for the +X arm end: a sleeve under and beside the arm, a cap over the end stop.
    Pushed on from the end; a rib inside each side wall snaps into the arm's grooves."""
    hw = ARM_HALF_W + COVER_FIT + COVER_WALL
    z0 = -COVER_FIT - COVER_WALL
    x1 = X_STOP + STOP_T + COVER_FIT + COVER_END
    z1 = Z_STOP + COVER_FIT + COVER_TOP
    part = _box(COVER_X0, x1, -hw, hw, z0, COVER_SLEEVE_Z1) + _box(COVER_TALL_X0, x1, -hw, hw, z0, z1)

    def inside(edge):  # lies in the sleeve's top face or in the tall part's inner face
        pts = [edge.position_at(t) for t in (0.0, 0.5, 1.0)]
        on_top = all(abs(q.Z - COVER_SLEEVE_Z1) < 1e-6 and q.X < COVER_TALL_X0 + 1e-6 for q in pts)
        on_face = all(abs(q.X - COVER_TALL_X0) < 1e-6 and q.Z > COVER_SLEEVE_Z1 - 1e-6 for q in pts)
        return on_top or on_face

    part = fillet([e for e in part.edges() if not inside(e)], COVER_R)
    in_hw = ARM_HALF_W + COVER_FIT
    part = part - _box(COVER_X0 - 1, X_STOP + STOP_T + COVER_FIT, -in_hw, in_hw, -COVER_FIT, Z_SEAT + 0.5)  # the arm
    part = part - _box(COVER_TALL_X0 - 4, X_STOP + STOP_T + COVER_FIT, -in_hw, in_hw, 0, Z_STOP + COVER_FIT)  # the end stop and the rail's end
    for sy in (-1, 1):
        part = part + (_cyl(SNAP_R - 0.1, 0, COVER_SLEEVE_Z1, SNAP_X, sy * in_hw) & _box(0, 99, -in_hw, in_hw, -1, 99))
    return part


def crank():
    """On the rotor. Built with the pins on the X axis; turn it with Rot(0, 0, angle)."""
    part = _cyl(E.ROTOR_FLANGE_RADIUS, 0, Z_CRANK1)
    part = part + _box(-CRANK_R, CRANK_R, -BAR_HALF_W, BAR_HALF_W, Z_CRANK0, Z_CRANK1)
    for st in _crank_pin_seats():
        x = st.position.X
        part = part + _cyl(EYE_R, Z_CRANK0, Z_CRANK1, x)
        part = part + _cyl(PIN_LIP_R, Z_CRANK1, Z_ROD0 - PIN_LIP_GAP, x)  # lip under the bearing's inner ring
        part = part - _cyl(F.M3.clear_d / 2, Z_CRANK0 - 1, Z_ROD0 + 1, x)
        part = part - Pos(x, 0, Z_CRANK0) * Rot(180, 0, 0) * F.nut_pocket(F.M3, NUT_H, above=1.0)  # open underneath
    for st in _crank_rotor_seats():  # hole to 1 mm below the crank, head recess to 1 mm above it
        part = part - st * F.clearance(F.M4, M4_UNDER_HEAD + 1) - st * F.counterbore(F.M4, sink=Z_CRANK1 - M4_UNDER_HEAD)
    for x, y in E.ROTOR_DOWEL_PINS_XY:
        part = part - _cyl(E.ROTOR_DOWEL_SLIP_BORE_D / 2, -1, 3.6, x, y)
    return part


def rod():
    """Two bearing eyes ROD_L apart. Built along X from the origin (crank end)."""
    part = _box(0, ROD_L, -ROD_HALF_W, ROD_HALF_W, Z_ROD0, Z_ROD1)
    for x in (0.0, ROD_L):
        part = part + _cyl(EYE_R, Z_ROD0, Z_ROD1, x)
    for x in (0.0, ROD_L):
        part = part - _cyl(BRG_R, Z_ROD0 - 1, Z_ROD1 + 1, x)
    return part


def jaw_block():
    """Mount block of jaw A, centred on its carriage (x = 0 is the carriage centre)."""
    part = _rounded_box(-BLOCK_HALF_L, BLOCK_HALF_L, -BLOCK_HALF_W, BLOCK_HALF_W, Z_BLOCK0, Z_BLOCK1, JAW_CORNER_R)
    half_car = G.CAR_W / 2 + 0.25
    part = part - _box(-20, 20, -half_car, BLOCK_HALF_W + 1, Z_BLOCK0 - 1, Z_CAR_TOP)  # sits on the carriage
    part = part - _box(-20, 20, half_car, BLOCK_HALF_W + 1, Z_BLOCK0 - 1, Z_BLOCK_THIN)
    for st in _carriage_seats():  # 4 x M2 into the carriage, heads sunk: hole to 1 mm below the block, recess to 1 mm above it
        part = part - st * F.clearance(F.M2, Z_BLOCK1 - CARRIAGE_HEAD_SINK - Z_BLOCK0 + 1) - st * F.counterbore(F.M2, sink=CARRIAGE_HEAD_SINK)
    for st in _finger_seats():  # the finger's four screws: plain holes right through the block
        part = part - _cyl(F.M3.clear_d / 2, Z_BLOCK0 - 1, Z_BLOCK1 + 1, st.position.X, st.position.Y)
    st = _rod_pin_seat()  # rod pin, head sunk under the finger
    part = part - st * F.clearance(F.M3, Z_BLOCK1 - F.M3.sink - Z_BLOCK0 + 1) - st * F.counterbore(F.M3)
    return part


def _finger_front(z0, top):
    """The finger's outline seen along the rail: straight, then narrowing to the tip."""
    hw, tip_hw = BLOCK_HALF_W, FINGER_TIP_W / 2
    return [(-hw, z0), (-hw, z0 + 37.4), (-tip_hw, top), (tip_hw, top), (hw, z0 + 37.4), (hw, z0)]


def finger(length: float = FINGER_L):
    """Wedge finger of jaw A, same frame as jaw_block(). Gripping face at x = -CAR_X0."""
    z0, top = Z_BLOCK1, Z_BLOCK1 + length
    x_in, x_out = -CAR_X0, BLOCK_HALF_L  # gripping face, outer face at the base
    hw, zf = BLOCK_HALF_W, z0 + FINGER_SEAT
    side = [  # seen along the rail's width: chamfer from the underside, flat gripping face, back sloping straight from the tip to the foot
        (-BLOCK_HALF_L, z0), (x_in, z0 + FINGER_FACE_Z), (x_in, top), (x_in + FINGER_TIP_T, top), (x_out, zf), (x_out, z0),
    ]
    # The two rear corners are rounded like the block's over the whole height; the front ones are
    # square down to the block (no rounding on the gripping face, owner), so each overhangs the
    # block's rounded front corner by 1.45 mm.
    wedge = _prism_y(side, -hw, hw) & _prism_x(_finger_front(z0, top), x_in - 1, x_out + 1)
    wedge = wedge & _rounded_box(x_in - JAW_CORNER_R - 1, x_out, -hw, hw, z0, top + 1, JAW_CORNER_R)
    part = wedge & _box(-99, 99, -FINGER_SPINE_HW, FINGER_SPINE_HW, z0, top)  # core
    part = part + (wedge & _box(-99, FINGER_WING_X, -hw, hw, z0, top))  # face plate
    part = part + (wedge & _box(-99, 99, -hw, hw, z0, zf))  # foot
    for (x, y), st in zip(FINGER_XY, _finger_seats()):
        if x < 0:  # front screws: one fillet between the face plate's back and the core's side, centred on the screw
            y0, y1 = sorted((math.copysign(FINGER_SPINE_HW, y), y))
            part = part + ((_box(FINGER_WING_X, x, y0, y1, zf, top) - _cyl(FINGER_HEAD_R, z0, top + 1, x, y)) & wedge)
        part = part - st * F.clearance(F.M3, FINGER_SEAT + 1)  # through the foot, 1 mm past each face
    part = part - _box(x_in - 1, x_in + PAD_SINK, -hw - 1, hw + 1, top - PAD_H - PAD_FIT, top + 1)
    return part


def pad():
    """Rubber pad of jaw A, same frame as finger(): the full width of the finger at the tip."""
    x_in, z0, top = -CAR_X0, Z_BLOCK1, Z_BLOCK1 + FINGER_L
    slab = _box(x_in + PAD_SINK - PAD_T, x_in + PAD_SINK, -BLOCK_HALF_W, BLOCK_HALF_W, top - PAD_H, top)
    return slab & _prism_x(_finger_front(z0, top), x_in - PAD_T, x_in + PAD_T)


def parts(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """All parts for a given opening between the gripping faces, as (label, solid, colour)."""
    crank_at, jaws = _placements(opening)
    rail_at = Pos(0, 0, Z_SEAT)
    out = [
        ("grip_carrier", carrier(), "SteelBlue"),
        ("grip_crank", crank_at * crank(), "Tomato"),
        ("mgn7_rail", rail_at * G.mgn7_rail(RAIL_L), "Silver"),
    ]
    for name, turn, rod_at, jaw_at in jaws:
        out += [
            (f"grip_rod_{name}", rod_at * rod(), "Goldenrod"),
            (f"mgn7c_carriage_{name}", jaw_at * rail_at * G.mgn7c_carriage(), "DarkGray"),
            (f"grip_jaw_block_{name}", jaw_at * jaw_block(), "SeaGreen"),
            (f"grip_finger_{name}", jaw_at * finger(), "MediumPurple"),
            (f"grip_pad_{name}", jaw_at * pad(), "FireBrick"),
            (f"grip_end_cover_{name}", turn * end_cover(), "Orange"),
        ]
    return out


def joints(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """Every screw of parts(opening), in its frame. The M2 screws and the fingers' screws are 'free:': the code gives neither their length nor what they thread into."""
    fixed = [
        F.Joint(name="carrier_stator", size=F.M3, length=6, seats=tuple(_carrier_seats()), into="thread:el05 stator_front", head_part="grip_carrier"),
        F.Joint(name="rail", size=F.M2, length=None, seats=tuple(_rail_seats()), into="free:thread the screw cuts in the carrier arm's 2.0 mm hole; length not in the code", head_part="mgn7_rail"),
    ]
    return fixed + moving_joints(opening)


def moving_joints(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """The screws of joints(opening) that move with the jaws: on the crank, the rods and the two jaws. Checks test these at both ends of the travel."""
    crank_at, jaws = _placements(opening)
    out = [F.Joint(name="crank_rotor", size=F.M4, length=8, seats=tuple(crank_at * st for st in _crank_rotor_seats()), into="thread:el05 rotor", head_part="grip_crank")]
    pin_grip = Z_ROD1 - (Z_CRANK0 + NUT_H)  # rod and lip, down to the nut in its pocket under the crank
    rod_pin = _rod_pin_seat()
    for (name, turn, rod_at, jaw_at), pin in zip(jaws, _crank_pin_seats(), strict=True):
        bearing = f"bought:683ZZ inner ring in grip_rod_{name}"
        eye = Z_ROD1 - Z_ROD0  # the rod eye's thickness: two 683ZZ, not drawn
        out += [
            # head on the upper bearing; the eye's two bearings (not drawn) fill the rod's thickness; the lip is PIN_LIP_GAP short of them
            F.Joint(name=f"crank_rod_{name}", size=F.M3, length=12, seats=(crank_at * pin,), into="nut", head_part=bearing, grip=pin_grip, pull_in=PIN_LIP_GAP, undrawn=eye, nut_part="grip_crank"),
            # nut under the rod eye, on the lower bearing's inner ring; the block's underside is drawn Z_BLOCK0 - Z_ROD1 above the eye, with nothing between: the nut closes it
            F.Joint(name=f"rod_pin_{name}", size=F.M3, length=18, seats=(jaw_at * rod_pin,), into="nut", head_part=f"grip_jaw_block_{name}", grip=rod_pin.position.Z - Z_ROD0, pull_in=Z_BLOCK0 - Z_ROD1, undrawn=eye, nut_part=bearing),
            F.Joint(name=f"carriage_{name}", size=F.M2, length=None, seats=tuple(jaw_at * st for st in _carriage_seats()), into="free:MGN7C carriage's threads (2.5 deep in lib, from memory); length not in the code", head_part=f"grip_jaw_block_{name}"),
            F.Joint(name=f"finger_{name}", size=F.M3, length=None, seats=tuple(jaw_at * st for st in _finger_seats()), into="free:plain 3.1 mm holes through the jaw block, nothing drawn to thread into; under the block the two rod-side screws have 0.5 mm before the rod (no room for a nut), the two thin-side screws 4.4 mm", head_part=f"grip_finger_{name}"),
        ]
    return out


def _placements(opening):
    """Where parts() puts the moving parts at a given opening: the crank's placement, and per jaw (name, turn, rod's placement, jaw's placement)."""
    phi = phi_at(opening)
    s = stroke_at(phi)
    p = math.radians(phi)
    pin = (CRANK_R * math.cos(p), -CRANK_R * math.sin(p))  # crank pin A
    jaw_pin = (CAR_X0 + s, -PIN_Y)
    rod_angle = math.degrees(math.atan2(jaw_pin[1] - pin[1], jaw_pin[0] - pin[0]))
    jaw_at = Pos(CAR_X0 + s, 0, 0)
    turns = (("a", Rot(0, 0, 0)), ("b", Rot(0, 0, 180)))
    return Rot(0, 0, -phi), [(name, turn, turn * Pos(pin[0], pin[1], 0) * Rot(0, 0, rod_angle), turn * jaw_at) for name, turn in turns]
