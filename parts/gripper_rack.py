"""Low-profile rack-and-pinion gripper prototype on the EL05 gripper motor.

Alternative to the crank-slider mechanism in parts/gripper_mech.py:
- Compact 12T m=1.2 pinion (Ø16.8 mm OD — ~1/3 the Ø46 mm motor face) on a low-profile
  rotor flange (3 x M4x6 button-head / low-head screws sit completely OUTSIDE the pinion
  teeth at R=12 mm with direct top access).
- Opposing 20T racks tuck tightly alongside the MGN7C carriages (Y = +/-12.0 mm outer face,
  24 mm total mechanism width — well inside both the 40 mm fingers and 46 mm motor).
- Drops mechanism stack height (motor face to finger base) from 30.1 mm to 23.4 mm (-6.7 mm).
- Unifies the rack and slider block into one printed piece per jaw (identical for jaws A and B
  via 180 deg Z rotation). Its vertical drop wall doubles as the carriage locating lip.
- The gripper finger bolts directly onto the MGN7C carriage THROUGH the unified rack-slider
  block using 4 x M2x8 SHCS (2.8 mm finger seat + 3.0 mm block web + 2.2 mm into the
  carriage's 2.5 mm M2 threads). The unified block has only 4 x M2 clearance through-holes.
- Stationary backing guide bridges on grip_carrier directly behind the pinion mesh zone
  react the 20 deg radial gear separating force so the plastic racks cannot deflect or skip.

Frame: Z = 0 at the gripper motor's output face, +Z towards the fingertips, X along the rail,
motor axis on Z. Jaw A is on +X (rack on -Y), jaw B is jaw A turned 180 deg about Z (rack on +Y).
"""

import math

from bd_warehouse.gear import RackGear, SpurGear
from build123d import (
    Box,
    Circle,
    Cylinder,
    Mode,
    Plane,
    Polygon,
    Pos,
    RectangleRounded,
    Rot,
    extrude,
    fillet,
)

import fasteners as F
import lib.mgn7c_linear_guide as G
import params as P
from lib import robstride_el05 as E

# --- Travel and compact gear parameters
JAW_OPEN = P.JAW_OPEN_MM  # 105.0 mm opening between gripping faces
MOTOR_ANGLE = P.GRIP_MOTOR_CLOCK - P.GRIP_RAIL_CLOCK  # -82 deg
STROKE = JAW_OPEN / 2.0  # 52.5 mm per jaw
RAIL_L = 160.0
CAR_X0 = 16.25  # carriage centre when closed (carriage 5.0 .. 27.5 mm from centre)

GEAR_MOD = 1.2  # mm module
GEAR_PA = 20.0  # deg pressure angle
PINION_TEETH = 12  # even, div by 4 -> 180 deg symmetry; Ø16.8 mm OD clears M4 bolts at R=12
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
Z_FLANGE = 3.5  # pinion lower rotor flange (3 x M4x6 button-head: 2.5 mm into rotor, head top 5.7 mm)
Z_GEAR0 = 6.0  # pinion & rack underside (1.0 mm over carrier ring, 0.3 mm over M4x6 button heads)
GEAR_H = 5.6  # gear face width
Z_GEAR1 = Z_GEAR0 + GEAR_H  # 11.6 mm pinion & rack top
Z_SEAT = P.GRIP_RAIL_SEAT  # 12.4: rail seat (0.8 mm air above pinion top; crank-slider: 14.1 mm)
Z_STOP = Z_SEAT + 5.0  # 17.4 mm rail end stops
Z_CAR_TOP = Z_SEAT + G.CAR_TOP  # 20.4 mm carriage top (was 22.1 mm)
BLOCK_WEB_T = 3.0  # unified block top plate clamped between finger and carriage
Z_BLOCK1 = Z_CAR_TOP + BLOCK_WEB_T  # 23.4 mm finger base (was 30.1 mm -> 6.7 mm lower!)
FINGER_L = P.JAW_L  # 70.0 mm

# --- Plan dimensions & clearances
R_MOTOR = E.STATOR_HOUSING_RADIUS  # 23.0 mm
R_RING = R_MOTOR + 2.0  # 25.0 mm
R_BORE = 16.5  # 1.5 mm radial clearance around pinion rotor flange (R=15.0)
ARM_HALF_W = 5.0  # 10 mm wide rail arms (MGN7 rail is 7 mm wide; clears rack tips at 6.25 mm)
X_ARM_UP = R_BORE  # 16.5 mm: rail arms step up right at the carrier ring bore
X_STOP = RAIL_L / 2.0  # 80.0 mm
STOP_T = 3.0

# Unified slider-block & finger geometry (32 mm width: midpoint between 24 mm rack seat and 40 mm old finger)
BLOCK_HALF_L = G.CAR_L / 2.0  # 11.25 mm
BLOCK_HALF_W = 16.0  # 32 mm width — finger base and unified rack-block saddle match flush
CAR_LIP_CLEAR = 0.25  # clearance around carriage Y = +/-8.5 mm
CAR_LIP_H = 2.0  # downward locating lip depth on +Y side (Z = 18.4..20.4)
CAR_LIP_T = 2.5  # +Y lip width
JAW_CORNER_R = 3.5

# Fasteners: hole, head and counterbore sizes from fasteners.py (2026-12-06: M3 holes 3.1 and counterbores 5.8, were 3.4 and
# 5.9; M4 holes 4.1, were 4.5; M2 as it was). The pinion's M4x6 are button / low heads: F.M4_BUTTON.
RAIL_INSERT_L = 5  # M2 heat-set inserts under the rail, pressed in from the rail seat (owner, 2026-12-08: 3.0 outside, bore 2.9, 5 long; sizes in fasteners.py)
M4_USED = (1, 3, 5)
# Finger bolts directly to carriage through block with 4 x M2x8 SHCS:
# 2.8 mm finger seat + 3.0 mm block web + 2.2 mm into carriage (2.5 mm depth) = 8.0 mm.
FINGER_M2_SEAT = 2.8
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

# TPU end covers (same snap-on design as gripper_mech.py, lowered for Z_SEAT = 12.4)
COVER_WALL = 3.5
COVER_END = 4.0
COVER_TOP = 3.4
COVER_X0 = 64.0
COVER_TALL_X0 = X_STOP
COVER_SLEEVE_Z1 = Z_SEAT - 1.5  # 10.9 mm (below carriage bottom 13.9 mm)
COVER_FIT = 0.1
COVER_R = 3.0
SNAP_X, SNAP_R = 70.0, 2.0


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


def _pinion_seats():
    """Rotor: 3 x M4x6 button-head screws into 3 of its 6 holes, heads on the flange's shelf (pinion's own frame)."""
    return [F.seat((*E.ROTOR_MOUNT_HOLES_XY[k], Z_FLANGE), (0, 0, 1)) for k in M4_USED]


def _finger_seats():
    """Finger through the rack block into the carriage: 4 x M2x8, heads on the floor of the finger's pocket (jaw's frame)."""
    return [F.seat((x, y, Z_BLOCK1 + FINGER_M2_SEAT), (0, 0, 1)) for x, y in G.CAR_HOLES_XY]


def carrier():
    """Low-profile ring on motor front face + slender rail arms + end stops."""
    x_fair = 45.0
    plan = Circle(R_RING) + Polygon(
        (0, R_RING), (x_fair, ARM_HALF_W), (x_fair, -ARM_HALF_W), (0, -R_RING),
        (-x_fair, -ARM_HALF_W), (-x_fair, ARM_HALF_W), align=None,
    )
    part = extrude(plan, Z_RING, dir=(0, 0, 1))

    # Rail arms stepping up to Z_SEAT at R_BORE, plus end stops
    for s in (-1, 1):
        x0, x1 = sorted((s * X_ARM_UP, s * X_STOP))
        part = part + _box(x0, x1, -ARM_HALF_W, ARM_HALF_W, 0, Z_SEAT)
        x0, x1 = sorted((s * X_STOP, s * (X_STOP + STOP_T)))
        part = part + _box(x0, x1, -ARM_HALF_W, ARM_HALF_W, 0, Z_STOP)

    # Center bore for pinion rotor flange (clears R=15.0 flange by 1.5 mm)
    part = part - _cyl(R_BORE, -1, Z_RING + 1)

    # 8 x M3 stator front mounting holes (clocked by MOTOR_ANGLE; full tool access from above)
    for st in _carrier_seats():  # hole to 1 mm below the ring; counterbore up to 1 mm above the rail seat, through whatever stands over it
        part = part - st * F.clearance(F.M3, Z_RING - F.M3.sink + 1) - st * F.counterbore(F.M3, above=Z_SEAT + 1 - Z_RING)

    # MGN7 rail: an M2 heat-set insert under each screw, pressed in from the rail seat; below it a relief hole of the
    # screw's clearance size through to the underside (the M2x10's tip runs 2 mm past the bore's bottom)
    for mouth in _rail_insert_mouths():
        part = part - mouth * F.insert_bore(RAIL_INSERT_L, size=F.M2) - mouth * F.clearance(F.M2, Z_SEAT + 1)

    # TPU end cover snap grooves
    for sx in (-1, 1):
        for sy in (-1, 1):
            part = part - _cyl(SNAP_R, -1, Z_SEAT + 1, sx * SNAP_X, sy * ARM_HALF_W)
    return part


def pinion():
    """Compact 12T m=1.2 pinion (Ø16.8 mm OD) on a low-profile EL05 rotor flange.

    3 x M4x6 button-head / low-head screws sit at R=12 mm on the Z=3.5 mm flange shelf,
    completely outside the pinion teeth (r_a = 8.4 mm) for direct vertical tool access.
    """
    flange = _cyl(E.ROTOR_FLANGE_RADIUS, 0.0, Z_FLANGE)
    stem = _cyl(R_ROOT, Z_FLANGE - 0.5, Z_GEAR0 + 0.5)
    gear = Pos(0, 0, (Z_GEAR0 + Z_GEAR1) / 2.0) * SpurGear(
        module=GEAR_MOD,
        tooth_count=PINION_TEETH,
        pressure_angle=GEAR_PA,
        thickness=GEAR_H,
        mode=Mode.PRIVATE,
    )
    part = flange + stem + gear
    for st in _pinion_seats():  # through the flange, 1 mm past each face; no counterbore: the low heads stand on the shelf
        part = part - st * F.clearance(F.M4_BUTTON, Z_FLANGE + 1.0)
    for x, y in E.ROTOR_DOWEL_PINS_XY:
        part = part - _cyl(E.ROTOR_DOWEL_SLIP_BORE_D / 2.0, -1.0, Z_FLANGE + 1.0, x, y)
    return part


def rack_block():
    """Unified slider block + compact involute rack for Jaw A (centred on carriage X = 0).

    - Sits on top of the MGN7C carriage (Z = 20.4 .. 23.4 mm), completely within the
      40 mm finger footprint (Y in [-20, +20]).
    - Contains ONLY 4 x M2 clearance through-holes matching G.CAR_HOLES_XY so the finger
      bolts straight through this block into the MGN7C carriage.
    - Vertical drop wall at Y in [-12.0, -8.95] sits right beside the carriage (-8.5 mm),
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


def end_cover():
    """Snap-on TPU bumper for the +X arm end, scaled to the lower Z_SEAT."""
    hw = ARM_HALF_W + COVER_FIT + COVER_WALL
    z0 = -COVER_FIT - COVER_WALL
    x1 = X_STOP + STOP_T + COVER_FIT + COVER_END
    z1 = Z_STOP + COVER_FIT + COVER_TOP
    part = _box(COVER_X0, x1, -hw, hw, z0, COVER_SLEEVE_Z1) + _box(COVER_TALL_X0, x1, -hw, hw, z0, z1)

    def inside(edge):
        pts = [edge.position_at(t) for t in (0.0, 0.5, 1.0)]
        on_top = all(abs(q.Z - COVER_SLEEVE_Z1) < 1e-6 and q.X < COVER_TALL_X0 + 1e-6 for q in pts)
        on_face = all(abs(q.X - COVER_TALL_X0) < 1e-6 and q.Z > COVER_SLEEVE_Z1 - 1e-6 for q in pts)
        return on_top or on_face

    part = fillet([e for e in part.edges() if not inside(e)], COVER_R)
    in_hw = ARM_HALF_W + COVER_FIT
    part = part - _box(COVER_X0 - 1, X_STOP + STOP_T + COVER_FIT, -in_hw, in_hw, -COVER_FIT, Z_SEAT + 0.5)
    part = part - _box(COVER_TALL_X0 - 4, X_STOP + STOP_T + COVER_FIT, -in_hw, in_hw, 0, Z_STOP + COVER_FIT)
    for sy in (-1, 1):
        part = part + (_cyl(SNAP_R - 0.1, 0, COVER_SLEEVE_Z1, SNAP_X, sy * in_hw) & _box(0, 99, -in_hw, in_hw, -1, 99))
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
            (f"grip_end_cover_{name}", turn * end_cover(), "Orange"),
        ]
    return out


def joints(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """Every screw of parts(opening), in its frame."""
    fixed = [
        F.Joint(name="carrier_stator", size=F.M3, length=6, seats=tuple(_carrier_seats()), into="thread:el05 stator_front", head_part="grip_carrier"),
        # 2.5 mm of rail under each head (its height less its counterbore), then the insert's mouth on the rail seat
        F.Joint(name="rail", size=F.M2, length=10, seats=tuple(_rail_seats()), into=f"insert:{RAIL_INSERT_L}", head_part="mgn7_rail", grip=G.RAIL_H - G.RAIL_CBORE_H),
    ]
    return fixed + moving_joints(opening)


def moving_joints(opening: float = P.GRIP_DEFAULT_OPEN) -> list:
    """The screws of joints(opening) that move with the jaws: on the pinion and through the two fingers. Checks test these at both ends of the travel."""
    pinion_at, jaws = _placements(opening)
    out = [F.Joint(name="pinion_rotor", size=F.M4_BUTTON, length=6, seats=tuple(pinion_at * st for st in _pinion_seats()), into="thread:el05 rotor", head_part="grip_pinion")]
    for name, _, jaw_at in jaws:
        # through the finger's pocket floor and the block's web into the carriage's four M2 threads
        out.append(F.Joint(name=f"finger_{name}", size=F.M2, length=8, seats=tuple(jaw_at * st for st in _finger_seats()), into="thread:mgn7c carriage", head_part=f"grip_finger_{name}"))
    return out
