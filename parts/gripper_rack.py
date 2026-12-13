"""Low-profile rack-and-pinion gripper prototype on the EL05 gripper motor.

Alternative to the crank-slider mechanism in parts/gripper_mech.py:
- Compact 12T m=1.2 pinion (Ø16.8 mm OD — ~1/3 the Ø46 mm motor face) on a 5.5 mm rotor
  flange, teeth down to the flange (owner, 2026-12-12). 3 x M4x8 DIN 7991 countersunk screws
  at R=12 mm, heads flush with the flange's top, each in a tooth gap (the teeth reach R=8.4,
  the heads' inner edge R=8.0), reached from above.
- Opposing racks tuck alongside the MGN7C carriages; their backs are at Y = +/-16.0 mm, flush
  with the 32 mm wide rack blocks and fingers (since 2026-12-05; 12.0 before).
- Drops mechanism stack height (motor face to finger base) from 30.1 mm to 23.4 mm (-6.7 mm).
- Unifies the rack and slider block into one printed piece per jaw (identical for jaws A and B
  via 180 deg Z rotation). Its vertical drop wall doubles as the carriage locating lip.
- The gripper finger bolts directly onto the MGN7C carriage THROUGH the unified rack-slider
  block using 4 x M2x8 SHCS (2.8 mm finger seat + 3.0 mm block web + 2.2 mm into the
  carriage's 2.5 mm M2 threads). The unified block has only 4 x M2 clearance through-holes.
- Two guide blocks on grip_carrier, one behind each rack at the pinion (GUIDE_GAP behind the
  rack's back; owner, 2026-12-12), take the gear's separating force so the racks cannot bend
  away from the pinion or skip.
- Each arm ends in a nub past the rail's end with an M2x5 heat-set insert; a TPU end block
  (grip_end_block, 32 mm wide) slides onto it and is held by one M2x10 from the top. The jaw's
  whole outer face meets it at full opening (owner, 2026-12-12; snap-on covers before).

Frame: Z = 0 at the gripper motor's output face, +Z towards the fingertips, X along the rail,
motor axis on Z. Jaw A is on +X (rack on -Y), jaw B is jaw A turned 180 deg about Z (rack on +Y).
"""

import math

from bd_warehouse.gear import RackGear, SpurGear
from build123d import (
    Box,
    Cylinder,
    Face,
    Line,
    Mode,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    Rot,
    ThreePointArc,
    Wire,
    extrude,
    fillet,
)

import fasteners as F
import lib.mgn7c_linear_guide as G
import params as P
from lib import robstride_el05 as E

# --- Travel and compact gear parameters
JAW_OPEN = P.JAW_OPEN_MM  # 105.0 mm opening between gripping faces
MOTOR_ANGLE = P.GRIP_MOTOR_CLOCK - P.GRIP_RAIL_CLOCK  # -90 deg (-82 until 2026-12-12, the motor then at clock 8): the motor's eight front holes are at 22.5 + 45k from the rail
STROKE = JAW_OPEN / 2.0  # 52.5 mm per jaw
RAIL_L = 160.0
CAR_X0 = 16.25  # carriage centre when closed (carriage 5.0 .. 27.5 mm from centre)

GEAR_MOD = 1.2  # mm module
GEAR_PA = 20.0  # deg pressure angle
PINION_TEETH = 12  # even, div by 4 -> 180 deg symmetry; Ø16.8 mm OD. The M4 screws at R=12 sit in tooth gaps (PINION_HOLE_CLOCK): their heads reach in to R=8.0, the teeth out to 8.4
R_PITCH = GEAR_MOD * PINION_TEETH / 2.0  # 7.20 mm
R_ADD = R_PITCH + GEAR_MOD  # 8.40 mm tip radius (Ø16.8 mm OD!)
R_ROOT = R_PITCH - 1.25 * GEAR_MOD  # 5.70 mm root radius
GEAR_PITCH = math.pi * GEAR_MOD  # 3.7699 mm linear pitch
GEAR_BACKLASH = 0.25  # mm radial centre-distance clearance for FDM printing

# Rack on -Y for Jaw A (teeth point +Y toward pinion)
Y_RACK_PITCH = -(R_PITCH + GEAR_BACKLASH)  # -7.45 mm
Y_RACK_TIP = Y_RACK_PITCH + GEAR_MOD  # -6.25 mm (clears 10 mm carrier arms by 1.25 mm)
Y_RACK_ROOT = Y_RACK_PITCH - 1.25 * GEAR_MOD  # -8.95 mm (clears MGN7C carriage at -8.5 by 0.45 mm)
RACK_BASE_H = 7.05  # mm solid spine behind tooth roots (owner, 2026-12-05: wider, was 3.05), out to the block's side
Y_RACK_BACK = Y_RACK_ROOT - RACK_BASE_H  # -16.00 mm = -BLOCK_HALF_W: the rack's back is flush with the block's side
RACK_TEETH = 18  # 67.86 mm toothed length
# Pinion (z=12) has a tooth at -Y for theta=0; RackGear (even teeth) has a valley at local x=0.
# Integer pitch shift aligns a rack valley with x_local = -CAR_X0 (world X=0 when closed).
RACK_CENTER_X = -CAR_X0 - 7.0 * GEAR_PITCH  # -42.639 mm -> spans [-76.57, -8.71] in jaw frame

# --- Low-profile Z stackup (mm above motor output face Z = 0)
Z_RING = 5.0  # carrier ring: 3.2 mm M3 cbore + 1.8 mm web (M3x6 engages 4.2 mm, matching J1/J4)
Z_FLANGE = 5.5  # pinion's rotor flange (owner, 2026-12-12: 3 x M4x8 DIN 7991 countersunk, flush; 8 - 5.5 = 2.5 mm into the rotor, limit 2.7). 0.5 mm under the racks. Was 3.5 under M4x6 button heads
Z_GEAR0 = 6.0  # racks' underside (1.0 mm over carrier ring, 0.5 mm over the pinion's flange and its flush screw heads). Until 2026-12-12 also the underside of the pinion's teeth
Z_TEETH0 = Z_FLANGE  # pinion's teeth start on the flange (owner, 2026-12-12: "extend all the way to the plate"; they hung 2.5 mm above it on a stem)
GEAR_H = 5.6  # rack face width; the pinion's teeth are Z_GEAR1 - Z_TEETH0 = 6.1 tall
Z_GEAR1 = Z_GEAR0 + GEAR_H  # 11.6 mm pinion & rack top
Z_SEAT = P.GRIP_RAIL_SEAT  # 12.4: rail seat (0.8 mm air above pinion top; crank-slider: 14.1 mm)
Z_STOP = Z_SEAT + 5.0  # 17.4 mm: the nubs' top (the rail end stops' height until 2026-12-13); the carriage's end meets the nub's face at full opening
Z_CAR_TOP = Z_SEAT + G.CAR_TOP  # 20.4 mm carriage top (was 22.1 mm)
BLOCK_WEB_T = 3.0  # unified block top plate clamped between finger and carriage
Z_BLOCK1 = Z_CAR_TOP + BLOCK_WEB_T  # 23.4 mm finger base (was 30.1 mm -> 6.7 mm lower!)
FINGER_L = P.JAW_L  # 70.0 mm

# --- Plan dimensions & clearances
R_MOTOR = E.STATOR_HOUSING_RADIUS  # 23.0 mm
R_RING = R_MOTOR + 2.0  # 25.0 mm
R_FLANGE = 16.0  # pinion's flange (owner, 2026-12-12; was the rotor's own 15.0): the countersunk heads (8.0 across on the 12.0 circle) reach 16.0 and lie wholly in it. The head's edge is on the flange's rim at the top face: no wall outside it there. Past the rotor (15.0) the flange hangs over the motor's recessed gap (1.0 mm lower in the model out past 18.0; lib ROTOR_SEAL_MOAT_RADIUS 18.5), so it rubs nothing
R_BORE = 16.5  # carrier ring's bore: 0.5 mm radial clearance around the pinion's flange (1.5 before 2026-12-12, flange 15.0)
ARM_HALF_W = 5.0  # 10 mm wide rail arms (MGN7 rail is 7 mm wide; clears rack tips at 6.25 mm)
X_ARM_UP = R_BORE  # 16.5 mm: rail arms step up right at the carrier ring bore
X_STOP = RAIL_L / 2.0  # 80.0 mm: the rail's ends; a jaw's outer face at full opening

# Guide blocks behind the racks, fairing, nubs (owner, 2026-12-12 / 13; docs/changes/2026-12-13-rack-guides-end-blocks-requirement-plan.md)
GUIDE_GAP = 0.2  # owner: running gap between a rack's back and the guide block behind it
GUIDE_HALF_L = 4.5  # guide block's half length along the rail (not the owner's): the level pair of motor screw recesses have their edges at 7.94 - 2.9 = 5.04, so 0.54 mm of plate is left each side (for MOTOR_ANGLE = -90: work it out again if the motor is clocked again). The jaws never reach the blocks: everything of a jaw lies within |y| <= 16.0
FAIR_X = 45.0  # where the fairing meets the arm's side (not the owner's: where the straight taper ended before 2026-12-13)
# Fairing: seen from above, an arc tangent to the ring and to the arm's side (owner: "a nice curve", tangent to both). Its radius follows from FAIR_X: the centre is at
# (FAIR_X, ARM_HALF_W + r) and R_RING + r from the motor's axis, so FAIR_X^2 + (ARM_HALF_W + r)^2 = (R_RING + r)^2
FAIR_R = (FAIR_X**2 - (R_RING**2 - ARM_HALF_W**2)) / (2.0 * (R_RING - ARM_HALF_W))  # 35.625
NUB_L = 8.0  # nub: the arm carried on past the rail's end, up to Z_STOP, into the end block (owner: the carrier carries the nub; the length is not the owner's). 2.55 mm of wall from the insert's bore to the nub's end
X_NUB_SCREW = X_STOP + NUB_L / 2.0  # 84.0: the end block's screw, in the middle of the nub; parallel to the rail screws (owner)
END_INSERT_L = 5  # owner: M2 heat-set insert, 5 long, in the nub's top (sizes in fasteners.py); the end block's M2x10 goes into it

# Unified slider-block & finger geometry (32 mm width: midpoint between 24 mm rack seat and 40 mm old finger)
BLOCK_HALF_L = G.CAR_L / 2.0  # 11.25 mm
BLOCK_HALF_W = 16.0  # 32 mm width — finger base and unified rack-block saddle match flush
CAR_LIP_CLEAR = 0.25  # clearance around carriage Y = +/-8.5 mm
CAR_LIP_H = 2.0  # downward locating lip depth on +Y side (Z = 18.4..20.4)
CAR_LIP_T = 2.5  # +Y lip width
JAW_CORNER_R = 3.5

# Fasteners: hole, head and counterbore sizes from fasteners.py (2026-12-06: M3 holes 3.1 and counterbores 5.8, were 3.4 and
# 5.9; M4 holes 4.1, were 4.5; M2 as it was). The pinion's M4x8 are countersunk, DIN 7991 (owner, 2026-12-12): F.M4_CSK, countersink F.countersink.
RAIL_INSERT_L = 5  # M2 heat-set inserts under the rail, pressed in from the rail seat (owner, 2026-12-08: 3.0 outside, bore 2.9, 5 long; sizes in fasteners.py)
M4_USED = (1, 3, 5)
# Finger bolts directly to carriage through block with 4 x M2x8 SHCS:
# 2.8 mm finger seat + 3.0 mm block web + 2.2 mm into carriage (2.5 mm depth) = 8.0 mm.
FINGER_M2_SEAT = 2.8
# The pinion's screw and pin holes are turned against its teeth so that a tooth gap is centred on each screw (2026-12-12; the pinion sits on a rotor,
# so how its holes are clocked against its teeth is free; not the owner's figure). The gear has a tooth at -Y (270 deg) at pinion angle 0 (see RACK_CENTER_X),
# so gap centres are at 270 + half a tooth pitch + whole pitches; this is the smallest turn that moves hole M4_USED[0] (90.4 deg on the rotor) onto one: +14.6 deg, to 105.
# The three holes are 120 deg apart, four tooth pitches: all three then sit in gaps.
_TOOTH_PITCH_DEG = 360.0 / PINION_TEETH  # 30
PINION_HOLE_CLOCK = (270.0 + _TOOTH_PITCH_DEG / 2 - E.ROTOR_MOUNT_ANGLES_DEG[M4_USED[0]] + _TOOTH_PITCH_DEG / 2) % _TOOTH_PITCH_DEG - _TOOTH_PITCH_DEG / 2
PINION_PIN_DEPTH = 3.6  # blind pockets for the rotor's three pins, from the underside (the pins stand 3.0; as the J6 disc's PIN_DEPTH). Through holes would cut the teeth: the pin holes span radius 6.7 .. 11.0, the teeth 5.7 .. 8.4
# Open center pocket in the finger back so all 4 M2 screws sit exposed on a flat floor
FINGER_POCKET_HW = 9.5  # 19 mm wide opening (clears M2 heads at y=+/-6 by 3.5 mm; leaves 6.5 mm side cheeks)
FINGER_POCKET_X0 = -7.5  # front wall of pocket (clears M2 heads at x=-4 by 3.5 mm; 8.75 mm solid gripping face)
FINGER_POCKET_R = 2.0  # corner fillet on inner front corners of pocket

# Finger silhouette & flush rubber pad (matches parts/gripper_mech.py)
FINGER_TIP_W = 20.0
FINGER_SEAT = 6.4
FINGER_FACE_Z = CAR_X0 - BLOCK_HALF_L  # 5.0 mm 45 deg bottom chamfer height
PAD_H, PAD_T = 12.0, 2.0
PAD_SINK = PAD_T
FINGER_TIP_T = 4.0
PAD_FIT = 0.2

# TPU end blocks (owner, 2026-12-12 / 13: they cover the whole of a jaw's outer face, slot over the carrier's nub, and are held by one M2x10 into the nub's insert, parallel to the rail screws).
# Until 2026-12-13 snap-on covers over the arm ends (as parts/gripper_mech.py still has). The sizes below are not the owner's.
END_FIT = 0.1  # between the nub and the block's socket, on every side (as the old cover's fit)
# Owner, 2026-12-13: "The same design principles for the old stopper applies here still." The old cover's, from DESIGN_NOTES (2026-11) and its code: TPU wrapped round the arm's end, under it too;
# "outside edges rounded 3 mm, the faces towards the mechanism square; the jaw block lands flat on it at full open". Its walls were 3.5 (sides, underneath), 4.0 (end), 3.4 (top).
END_R = 3.0  # rounding of every outside edge of the block; the edges of its face towards the mechanism stay square (owner, as the old cover)
END_WALL = 3.5  # TPU under the nub (as the old cover's wall under the arm): the socket is closed underneath, the block wraps the nub's end
END_END = 4.0  # TPU beyond the nub's end (as the old cover's end wall; 2.4 as first drawn)
END_BLOCK_L = NUB_L + END_FIT + END_END  # 12.1: the block along the rail, x 80.0 .. 92.1. Its face at X_STOP is where a jaw's outer face stands at full opening (as the old cover's stop face)
Z_END_BOTTOM = -(END_FIT + END_WALL)  # -3.6: the block's underside (as the old cover's)
END_TOP = 3.4  # TPU under the screw's head, over the nub's top and END_FIT (as the old cover's top)
Z_END_SEAT = Z_STOP + END_FIT + END_TOP  # 20.9: the screw's seat. M2x10 from here: 3.5 to the insert's mouth, 5.0 in the insert, tip 1.5 past it, in the relief hole
Z_END_TOP = Z_BLOCK1 + FINGER_SEAT  # 29.8: the block's top, where the finger's flat outer face ends (the rack block's and the finger's outer face are flat from Z_GEAR0 to here)


def pinion_angle_deg(opening: float) -> float:
    """Pinion rotation (deg about +Z) for a given jaw opening in mm.
    0 deg = closed; positive rotation opens both jaws symmetrically."""
    return math.degrees((opening / 2.0) / R_PITCH)


def _cyl(r, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, (z0 + z1) / 2.0) * Cylinder(r, z1 - z0)


def _box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0) * Box(x1 - x0, y1 - y0, z1 - z0)


def _prism_y(points_xz, y0, y1):
    return Pos(0, y0, 0) * extrude(Plane.XZ * Polygon(*points_xz, align=None), y1 - y0, dir=(0, 1, 0))


def _prism_x(points_yz, x0, x1):
    return Pos(x0, 0, 0) * extrude(Plane.YZ * Polygon(*points_yz, align=None), x1 - x0, dir=(1, 0, 0))


def _rounded_box(x0, x1, y0, y1, z0, z1, r):
    plan = Pos((x0 + x1) / 2.0, (y0 + y1) / 2.0, z0) * RectangleRounded(x1 - x0, y1 - y0, r)
    return extrude(plan, z1 - z0, dir=(0, 0, 1))


def _carrier_seats():
    """Motor front face: 8 x M3x6 cap screws (the motor is clocked by MOTOR_ANGLE), heads sunk F.M3.sink below the ring's top."""
    c, sn = math.cos(math.radians(MOTOR_ANGLE)), math.sin(math.radians(MOTOR_ANGLE))
    return [F.seat((c * mx - sn * my, sn * mx + c * my, Z_RING - F.M3.sink), (0, 0, 1)) for mx, my in E.STATOR_FRONT_MOUNT_HOLES_XY]


def _rail_seats():
    """Rail screws (M2x10) into the inserts in the carrier's two arms: heads in the rail's own counterbores. The rail's holes over the ring's bore stay empty."""
    z = Z_SEAT + G.RAIL_H - G.RAIL_CBORE_H
    return [F.seat((x, 0, z), (0, 0, 1)) for x in G.rail_hole_xs(RAIL_L) if abs(x) > X_ARM_UP + 2.0]


def _rail_insert_mouths():
    """Mouths of the rail's eight insert bores: on the rail seat, under each rail screw, +Z out of the bore."""
    return [F.seat((st.position.X, 0, Z_SEAT), (0, 0, 1)) for st in _rail_seats()]


def _end_block_seats():
    """End block's screw (M2x10) into the insert in the nub: head on the floor of the block's access hole (the +X block's frame, which is the carrier's)."""
    return [F.seat((X_NUB_SCREW, 0, Z_END_SEAT), (0, 0, 1))]


def _end_insert_mouths():
    """Mouths of the two nubs' insert bores: on each nub's top face, +Z out of the bore."""
    return [Rot(0, 0, turn) * F.seat((st.position.X, 0, Z_STOP), (0, 0, 1)) for turn in (0, 180) for st in _end_block_seats()]


def _pinion_seats():
    """Rotor: 3 x M4x8 countersunk screws into 3 of its 6 holes, heads flush with the flange's top: the seats are on that face (pinion's own frame). Turned by PINION_HOLE_CLOCK against the teeth."""
    return [Rot(0, 0, PINION_HOLE_CLOCK) * F.seat((*E.ROTOR_MOUNT_HOLES_XY[k], Z_FLANGE), (0, 0, 1)) for k in M4_USED]


def _pinion_gear():
    """The pinion's teeth alone, placed as in the part: on the flange, up to the racks' top."""
    return Pos(0, 0, (Z_TEETH0 + Z_GEAR1) / 2.0) * SpurGear(
        module=GEAR_MOD,
        tooth_count=PINION_TEETH,
        pressure_angle=GEAR_PA,
        thickness=Z_GEAR1 - Z_TEETH0,
        mode=Mode.PRIVATE,
    )


def _finger_seats():
    """Finger through the rack block into the carriage: 4 x M2x8, heads on the floor of the finger's pocket (jaw's frame)."""
    return [F.seat((x, y, Z_BLOCK1 + FINGER_M2_SEAT), (0, 0, 1)) for x, y in G.CAR_HOLES_XY]


def _carrier_plan():
    """The ring plate's outline seen from above: the ring's circle, and on each side a strip as wide as the arms (+/-ARM_HALF_W) out to FAIR_X, joined to the circle by four arcs
    of radius FAIR_R, each tangent to the circle and to the strip's side (owner, 2026-12-12). Until 2026-12-13 straight tapers from (0, +/-R_RING) to
    (+/-FAIR_X, +/-ARM_HALF_W): each of those lines left the ring's circle where the arc now touches it and ended where the arc ends, so the new outline is the old
    one less the four slivers between chord and arc. Drawn as one wire (the circle fused with the tapers less the arcs' discs gave three faces and an invalid solid:
    the curves only touch). The strip's ends at +/-FAIR_X are square: they lie inside the arms."""
    w, r = ARM_HALF_W, FAIR_R
    k = R_RING / (R_RING + r)
    tx, ty = k * FAIR_X, k * (w + r)  # where an arc touches the ring: on the line from the motor's axis to the arc's centre (FAIR_X, w + r)
    a_mid = (-math.pi / 2 + math.atan2(ty - (w + r), tx - FAIR_X)) / 2.0  # half way round the arc, seen from its centre: it starts straight below the centre, on the arm's side
    mx, my = FAIR_X + r * math.cos(a_mid), w + r + r * math.sin(a_mid)

    def arc(sx, sy):
        return ThreePointArc((sx * FAIR_X, sy * w), (sx * mx, sy * my), (sx * tx, sy * ty))

    return Face(Wire([
        Line((FAIR_X, -w), (FAIR_X, w)), arc(1, 1), ThreePointArc((tx, ty), (0, R_RING), (-tx, ty)), arc(-1, 1),
        Line((-FAIR_X, w), (-FAIR_X, -w)), arc(-1, -1), ThreePointArc((-tx, -ty), (0, -R_RING), (tx, -ty)), arc(1, -1),
    ]))


def carrier():
    """Low-profile ring on motor front face + slender rail arms + a guide block behind each rack + a nub past each end of the rail for the end block."""
    part = extrude(_carrier_plan(), Z_RING, dir=(0, 0, 1))

    # Rail arms stepping up to Z_SEAT at R_BORE; past the rail's end each is carried on NUB_L as a nub, up to Z_STOP (the old end stop's height): it stops the carriage and the end block slots over it
    for s in (-1, 1):
        x0, x1 = sorted((s * X_ARM_UP, s * X_STOP))
        part = part + _box(x0, x1, -ARM_HALF_W, ARM_HALF_W, 0, Z_SEAT)
        x0, x1 = sorted((s * X_STOP, s * (X_STOP + NUB_L)))
        part = part + _box(x0, x1, -ARM_HALF_W, ARM_HALF_W, 0, Z_STOP)

    # Guide blocks: from GUIDE_GAP behind each rack's back out to the ring's outline, from the ring plate up to the racks' top. Added before the bore and the
    # motor screws' recesses are cut, so those cut through whatever of a block stands in them (the bore, 1 mm above the plate, takes a 0.3 mm notch out of each block's foot: the pinion's flange stands 0.5 mm above the plate there)
    for s in (-1, 1):
        y0, y1 = sorted((s * (BLOCK_HALF_W + GUIDE_GAP), s * (R_RING + 1.0)))
        part = part + (_box(-GUIDE_HALF_L, GUIDE_HALF_L, y0, y1, Z_RING, Z_GEAR1) & _cyl(R_RING, Z_RING - 1.0, Z_GEAR1 + 1.0))

    # Center bore for the pinion's flange (R_FLANGE, 0.5 mm clear all round)
    part = part - _cyl(R_BORE, -1, Z_RING + 1)

    # 8 x M3 stator front mounting holes (clocked by MOTOR_ANGLE; full tool access from above)
    for st in _carrier_seats():  # hole to 1 mm below the ring; counterbore up to 1 mm above the rail seat, through whatever stands over it
        part = part - st * F.clearance(F.M3, Z_RING - F.M3.sink + 1) - st * F.counterbore(F.M3, above=Z_SEAT + 1 - Z_RING)

    # MGN7 rail: an M2 heat-set insert under each screw, pressed in from the rail seat; below it a relief hole of the
    # screw's clearance size through to the underside (the M2x10's tip runs 2 mm past the bore's bottom)
    for mouth in _rail_insert_mouths():
        part = part - mouth * F.insert_bore(RAIL_INSERT_L, size=F.M2) - mouth * F.clearance(F.M2, Z_SEAT + 1)

    # End blocks: an M2 insert in each nub's top face, and as under the rail a relief hole of the screw's clearance size below it through to the underside
    for mouth in _end_insert_mouths():
        part = part - mouth * F.insert_bore(END_INSERT_L, size=F.M2) - mouth * F.clearance(F.M2, Z_STOP + 1)
    return part


def pinion():
    """Compact 12T m=1.2 pinion (Ø16.8 mm OD) on an EL05 rotor flange Z_FLANGE thick, the teeth
    standing on the flange (no stem, nothing overhangs: it prints flange down).

    3 x M4x8 DIN 7991 countersunk screws at R=12 mm, heads flush with the flange's top. They are
    NOT outside the teeth (r_a = 8.4 mm; the heads and their countersinks reach in to R = 8.0):
    the holes are turned by PINION_HOLE_CLOCK so that each screw sits in a tooth gap, and is
    reached from above through it. The rotor's three pins sit in blind pockets in the underside.
    """
    part = _cyl(R_FLANGE, 0.0, Z_FLANGE) + _pinion_gear()
    for st in _pinion_seats():  # through the flange, 1 mm past each face, and the countersink in the flange's top (1 mm of its width above the face, in the tooth gap)
        part = part - st * F.clearance(F.M4_CSK, Z_FLANGE + 1.0) - st * F.countersink(F.M4_CSK)
    pins_at = Rot(0, 0, PINION_HOLE_CLOCK)  # the pins turn with the screw holes
    for x, y in E.ROTOR_DOWEL_PINS_XY:
        part = part - pins_at * _cyl(E.ROTOR_DOWEL_SLIP_BORE_D / 2.0, -1.0, PINION_PIN_DEPTH, x, y)
    return part


def rack_block():
    """Unified slider block + compact involute rack for Jaw A (centred on carriage X = 0).

    - Sits on top of the MGN7C carriage (Z = 20.4 .. 23.4 mm), completely within the
      40 mm finger footprint (Y in [-20, +20]).
    - Contains ONLY 4 x M2 clearance through-holes matching G.CAR_HOLES_XY so the finger
      bolts straight through this block into the MGN7C carriage.
    - Vertical drop wall at Y in [-16.0, -8.95] sits right beside the carriage (-8.5 mm),
      acting as both the -Y carriage locating rail and the direct load path to the rack!
    """
    # Body: the top face's outline (22.5 x 32, rounded corners). On the rack's side (-Y) it is carried straight
    # down to the rack's underside, the full width of the rack. On the other side (+Y) it stops at the short lip
    # beside the carriage (owner, 2026-12-05), so the OTHER jaw's rack passes under it with 6.8 mm of air.
    # A channel for the carriage, the rail and the carrier arm is cut up to the carriage's top.
    half_car = G.CAR_W / 2.0 + CAR_LIP_CLEAR  # 8.75 mm
    body = _rounded_box(
        -BLOCK_HALF_L, BLOCK_HALF_L, -BLOCK_HALF_W, BLOCK_HALF_W, Z_GEAR0, Z_BLOCK1, JAW_CORNER_R
    )
    # The corner the rack leaves from is square over the full height (owner, 2026-12-06), so the block's side and
    # the rack's back are one flat face; the rounding left a notch on top of the rack there.
    body = body + _box(
        -BLOCK_HALF_L, -BLOCK_HALF_L + JAW_CORNER_R, -BLOCK_HALF_W, -BLOCK_HALF_W + JAW_CORNER_R, Z_GEAR0, Z_BLOCK1
    )
    body = body - _box(-BLOCK_HALF_L - 1, BLOCK_HALF_L + 1, Y_RACK_ROOT, half_car, Z_GEAR0 - 1, Z_CAR_TOP)
    body = body - _box(
        -BLOCK_HALF_L - 1, BLOCK_HALF_L + 1, 0.0, BLOCK_HALF_W + 1, Z_GEAR0 - 1, Z_CAR_TOP - CAR_LIP_H
    )

    # Integral involute rack beam (teeth point +Y, pitch line at Y_RACK_PITCH)
    rack = (
        Pos(RACK_CENTER_X, Y_RACK_PITCH, (Z_GEAR0 + Z_GEAR1) / 2.0)
        * Rot(-90, 0, 0)
        * RackGear(
            module=GEAR_MOD,
            tooth_count=RACK_TEETH,
            pressure_angle=GEAR_PA,
            thickness=GEAR_H,
            base_height=RACK_BASE_H,
            mode=Mode.PRIVATE,
        )
    )

    part = body + rack

    # ONLY 4 x M2 clearance through-holes connecting carriage threads to gripper finger
    for st in _finger_seats():
        part = part - _cyl(F.M2.clear_d / 2, Z_CAR_TOP - CAR_LIP_H - 1.0, Z_BLOCK1 + 1.0, st.position.X, st.position.Y)

    return part


def _finger_front(z0, top):
    hw, tip_hw = BLOCK_HALF_W, FINGER_TIP_W / 2.0
    return [(-hw, z0), (-hw, z0 + 37.4), (-tip_hw, top), (tip_hw, top), (hw, z0 + 37.4), (hw, z0)]


def finger(length: float = FINGER_L):
    """Wedge finger for Jaw A, bolted directly to the MGN7C carriage through rack_block()."""
    z0, top = Z_BLOCK1, Z_BLOCK1 + length
    x_in, x_out = -CAR_X0, BLOCK_HALF_L
    hw, zf = BLOCK_HALF_W, z0 + FINGER_SEAT
    side = [
        (-BLOCK_HALF_L, z0),
        (x_in, z0 + FINGER_FACE_Z),
        (x_in, top),
        (x_in + FINGER_TIP_T, top),
        (x_out, zf),
        (x_out, z0),
    ]
    part = _prism_y(side, -hw, hw) & _prism_x(_finger_front(z0, top), x_in - 1, x_out + 1)
    part = part & _rounded_box(x_in - JAW_CORNER_R - 1, x_out, -hw, hw, z0, top + 1, JAW_CORNER_R)

    # Open center pocket in the back of the finger so all 4 M2 screw holes sit exposed on a flat floor
    pocket = _rounded_box(
        FINGER_POCKET_X0,
        x_out + FINGER_POCKET_R + 2.0,
        -FINGER_POCKET_HW,
        FINGER_POCKET_HW,
        z0 + FINGER_M2_SEAT,
        top + 1.0,
        FINGER_POCKET_R,
    )
    part = part - pocket

    # 4 x M2x8 SHCS clearance holes through the flat floor into rack_block and MGN7C carriage
    for st in _finger_seats():  # through the pocket's floor, 1 mm past each face
        part = part - st * F.clearance(F.M2, FINGER_M2_SEAT + 1.0)

    # Flush rubber pad step at the tip
    part = part - _box(x_in - 1, x_in + PAD_SINK, -hw - 1, hw + 1, top - PAD_H - PAD_FIT, top + 1)
    return part


def pad():
    """Flush 2 mm rubber pad at the finger tip."""
    x_in, z0, top = -CAR_X0, Z_BLOCK1, Z_BLOCK1 + FINGER_L
    slab = _box(x_in + PAD_SINK - PAD_T, x_in + PAD_SINK, -BLOCK_HALF_W, BLOCK_HALF_W, top - PAD_H, top)
    return slab & _prism_x(_finger_front(z0, top), x_in - PAD_T, x_in + PAD_T)


def end_block():
    """TPU end block for the +X end: covers the whole of the jaw's outer face (the jaw lands flat on its face at X_STOP at full opening), slots over the carrier's nub
    along the rail (socket open towards the carrier only: the block wraps the nub's top, sides, end and underside) and is held by one M2x10 down into the nub's insert,
    its head at the foot of an access hole from the top. Every outside edge is rounded END_R; the face towards the mechanism keeps square edges (owner: as the old cover)."""
    part = _box(X_STOP, X_STOP + END_BLOCK_L, -BLOCK_HALF_W, BLOCK_HALF_W, Z_END_BOTTOM, Z_END_TOP)
    part = fillet([e for e in part.edges() if not all(abs(e.position_at(t).X - X_STOP) < 1e-6 for t in (0.0, 0.5, 1.0))], END_R)  # all edges but the four of the face at X_STOP
    in_hw = ARM_HALF_W + END_FIT
    part = part - _box(X_STOP - 1.0, X_STOP + NUB_L + END_FIT, -in_hw, in_hw, -END_FIT, Z_STOP + END_FIT)  # socket: the nub and END_FIT round it, 1 mm past its open face
    for st in _end_block_seats():  # hole from the seat to 1 mm into the socket; the head's access hole from the seat up through the top, 1 mm past it
        part = part - st * F.clearance(F.M2, END_TOP + 1.0) - st * F.counterbore(F.M2, above=1.0, sink=Z_END_TOP - Z_END_SEAT)
    return part


def _placements(opening):
    """Where parts() puts the moving parts at a given opening: the pinion's placement, and per jaw (name, turn, jaw's placement)."""
    jaw_at = Pos(CAR_X0 + opening / 2.0, 0, 0)
    turns = (("a", Rot(0, 0, 0)), ("b", Rot(0, 0, 180)))
    return Rot(0, 0, pinion_angle_deg(opening)), [(name, turn, turn * jaw_at) for name, turn in turns]


def carriage_placements(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """[(label, placement)] of the two MGN7C carriages (lib.mgn7c_linear_guide's frame) at a given opening."""
    return [(f"mgn7c_carriage_{name}", jaw_at * Pos(0, 0, Z_SEAT)) for name, _, jaw_at in _placements(opening)[1]]


def parts(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """All parts for a given opening between gripping faces, as (label, solid, colour)."""
    pinion_at, jaws = _placements(opening)
    rail_at = Pos(0, 0, Z_SEAT)
    out = [
        ("grip_carrier", carrier(), "SteelBlue"),
        ("grip_pinion", pinion_at * pinion(), "Tomato"),
        ("mgn7_rail", rail_at * G.mgn7_rail(RAIL_L), "Silver"),
    ]
    for name, turn, jaw_at in jaws:
        out += [
            (f"mgn7c_carriage_{name}", jaw_at * rail_at * G.mgn7c_carriage(), "DarkGray"),
            (f"grip_rack_block_{name}", jaw_at * rack_block(), "SeaGreen"),
            (f"grip_finger_{name}", jaw_at * finger(), "MediumPurple"),
            (f"grip_pad_{name}", jaw_at * pad(), "FireBrick"),
            (f"grip_end_block_{name}", turn * end_block(), "Orange"),
        ]
    return out


def joints(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """Every screw of parts(opening), in its frame."""
    fixed = [
        F.Joint(name="carrier_stator", size=F.M3, length=6, seats=tuple(_carrier_seats()), into="thread:el05 stator_front", head_part="grip_carrier"),
        # 2.5 mm of rail under each head (its height less its counterbore), then the insert's mouth on the rail seat
        F.Joint(name="rail", size=F.M2, length=10, seats=tuple(_rail_seats()), into=f"insert:{RAIL_INSERT_L}", head_part="mgn7_rail", grip=G.RAIL_H - G.RAIL_CBORE_H),
    ]
    for name, turn, _ in _placements(opening)[1]:
        # END_TOP of end block under each head, then END_FIT of air that stays (the socket's fit over the nub), then the insert's mouth on the nub's top. One joint per block: a joint names one head part
        fixed.append(F.Joint(name=f"end_block_{name}", size=F.M2, length=10, seats=tuple(turn * st for st in _end_block_seats()), into=f"insert:{END_INSERT_L}", head_part=f"grip_end_block_{name}", grip=END_TOP + END_FIT, pull_in=END_FIT))  # the 0.1 fit over the nub is in the clamped stack and nothing else holds the block in z: the screw closes it
    return fixed + moving_joints(opening)


def moving_joints(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """The screws of joints(opening) that move with the jaws: on the pinion and through the two fingers. Checks test these at both ends of the travel."""
    pinion_at, jaws = _placements(opening)
    out = [F.Joint(name="pinion_rotor", size=F.M4_CSK, length=8, seats=tuple(pinion_at * st for st in _pinion_seats()), into="thread:el05 rotor", head_part="grip_pinion")]
    for name, _, jaw_at in jaws:
        # through the finger's pocket floor and the block's web into the carriage's four M2 threads
        out.append(F.Joint(name=f"finger_{name}", size=F.M2, length=8, seats=tuple(jaw_at * st for st in _finger_seats()), into="thread:mgn7c carriage", head_part=f"grip_finger_{name}"))
    return out
