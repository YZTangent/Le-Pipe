"""J6 output to the gripper motor, after the reBot-DevArm gripper connector
(research/rebot_devarm: "Gripper Connector A" on the J6 rotor, "Gripper Connector B" on the
gripper motor's stator): a disc on J6, a ring on the gripper motor that slips over the disc,
and screws driven in from the side through the ring into the disc.

Assembly order:
1. grip_j6_disc -> J6 output face: 3 x M4 into the rotor (heads sunk in the disc's top), the
   three 4 mm pins in their holes. Drop an M3 hex nut into each of the three slots near its centre.
2. grip_ring (a plain donut, as tall as the disc) -> gripper motor's rear cap: 4 x M3 up
   through the ring's wall from its underside, heads sunk.
3. Slip the ring over the disc and drive 3 x M3 in from the side (at 0, 105 and 240 deg), into the nuts.
No heat-set inserts in the joint itself (owner: they cost wall thickness in a printed part). The
side screws are at mid height of both parts.

Accessory pads (owner, 2026-11-22): grip_ring carries two tongues, on +X and -X, that run forward
along the gripper motor's barrel. Each has a flat face with six M3 heat-set inserts (owner: inserts
here, the one exception to the rule above), pressed in from the face. The side screw at 0 deg lies
under the +X tongue: its head bore runs out through the tongue's face. parts/d405_mount.py bolts on.
"""

import math

from build123d import Axis, Box, Cylinder, Pos, Rot, fillet

import fasteners as F
from parts import links as K
import params as P
import lib.robstride_el05 as E

# Screw holes, cap-head recesses and insert bores take their sizes from fasteners.py (owner, 2026-12-04: M3 3.1 / 5.8, M4 4.1 / 7.2, insert bore 3.8).
M4_UNDER_HEAD = 3.5  # plastic under the M4 heads (owner, 2026-12-07: M4x6 here, not M4x8; 5.5 before): an M4x6 then goes 2.5 mm into the rotor (tip limit 2.7; thread 2.8 in the STEP, 3.0 in the manual).
# Ring's four screws into the gripper motor's rear cap: heads sunk this deep into the ring's underside (F.M3.sink, 3.2, before 2026-12-07). The ring is 7.5 tall now (was 10): 2.5 mm of it is left
# under the heads and an M3x8 then goes 5.5 mm past the rear cap's face (thread from 2.0, limit 7.5); with 3.2 no allowed length fits (M3x12 goes 7.7). 5.0 is not the owner's figure.
RING_REAR_SINK = 5.0
M4_USED = (1, 3, 5)  # 3 of the rotor's 6 M4 holes (owner: 3 is enough): 90.4, 210.4, 330.4 deg on the rotor; turned by DISC_CLOCK they are at 75.4, 195.4, 315.4 in the disc
NUT_W, NUT_T, NUT_HALF_H = F.M3.nut_pocket_af, 2.7, 3.3  # slot for an M3 hex nut: 5.5 across flats, 2.4 thick, 6.35 across corners
NUT_R = 3.8  # inner face of the nut slots, from the axis. 2026-12-06: 2.0 mm further out (was 1.8, owner then: as close to the centre as they go; the three nuts would touch at 1.6), so the side screws are M3x16: grip 13.3, tip 0.3 past the nut. 3.8 is not the owner's figure
HEAD_STEP = 0.4  # the disc's scallops are this much bigger in radius than the ring's head recesses
PIN_R, PIN_DEPTH = E.ROTOR_DOWEL_SLIP_BORE_D / 2, 3.6  # the pins stand 3.0 mm proud
SIDE_ANGLES = (0.0, 105.0, 240.0)  # side screws. 105 was 120 until 2026-12-12: with the motor at clock 0 a rear screw sits at 127 (owner: "we can move the side screw if needed"). Probed: 1.83 mm to that rear screw's recess in the ring. 105 is not the owner's figure
REAR_ANGLES = tuple(a + P.GRIP_MOTOR_CLOCK for a in E.STATOR_REAR_MOUNT_ANGLES_DEG)  # gripper motor's 4 rear-cap screws, in this file's frame: 37 / 127 / 217 / 307 with the motor at clock 0 (owner, 2026-12-09; 45 / 135 / 225 / 315 written out before, the motor then at clock 8)
DISC_CLOCK = -15.0  # deg: the disc's rotor pattern (3 x M4, 3 pins) turned against the ring, so the side holes and rim scallops miss it (probed 2026-12-12: thinnest wall 0.69 mm, an M4 recess to a scallop). With J6 at its zero the gripper therefore sits 15 deg from where the rotor's own pattern would put it; J6's zero is set to suit (owner: the disc turns on the J6 face, how it is clocked does not matter). -15 is not the owner's figure

REAR_XY = [
    (E.STATOR_REAR_MOUNT_RADIUS * math.cos(math.radians(a)), E.STATOR_REAR_MOUNT_RADIUS * math.sin(math.radians(a)))
    for a in REAR_ANGLES
]
R_DISC = P.GRIP_DISC_R
R_RING_IN = R_DISC + P.GRIP_FIT
R_OUT = P.EL05_R  # ring is flush with the motors
Z_BOSS = P.GRIP_BOSS_H
Z_TOP = P.GRIP_GAP_TO_J6  # gripper motor's rear cap; top of the ring
Z_DISC = Z_TOP - 0.5  # top of the disc
Z_RING_LOW = Z_BOSS + 0.5  # ring stops 0.5 mm above the disc's stop flange (4.5 above J6's fixed front face)

# --- J6 hard stop, +/-180 (owner, 2026-12-17: for end seeking, not load bearing; a small printed shuttle, as little bought
# hardware as possible; docs/changes/2026-12-17-wrist-stops-j5-j6-requirement-plan.md). Every figure is the agent's.
# Fixed: one M3 x 6 set screw in J6's front stator hole at STOP_HOLE, STOP_SCREW_PROUD proud. Under the disc a flange, flush with
# the motors' barrel, with an open step all round its underside and one short pocket above the step. The shuttle is an L-section
# block lying on J6's face: its foot runs in the step and meets the screw, its tongue sits in the pocket, which carries it round.
# The disc passes over the screw. Travel = (360 - foot - screw) + (pocket - tongue) = 360.
# Hand sum, not checked: about 300 N on 4 mm2 faces at the EL05's 6 N.m peak (72 MPa; 22 at the 1.8 N.m rated).
STOP_HOLE = E.STATOR_FRONT_MOUNT_ANGLES_DEG[1]  # 67.5 deg
STOP_SCREW_PROUD = 1.5  # the screw's own size is fasteners.M3.d
STOP_FLANGE_R, STOP_FLANGE_Z0 = P.EL05_R, 0.5  # up to Z_BOSS
STOP_R_IN = 17.85  # inner wall of the step and of the pocket
STOP_STEP_TOP = 1.7
STOP_POCKET_R1, STOP_POCKET_TOP = 21.15, 3.1  # 1.85 mm of flange outside the pocket, 0.9 over it
SHUTTLE_HALF = 10.0  # deg, foot and tongue alike
SHUTTLE_FOOT_R, SHUTTLE_FOOT_Z = (18.0, 22.4), (0.15, 1.55)
SHUTTLE_TONGUE_R, SHUTTLE_TONGUE_Z = (18.0, 21.0), (1.55, 2.95)
STOP_SCREW_HALF = math.degrees(math.asin(F.M3.d / 2 / E.STATOR_FRONT_MOUNT_RADIUS))  # 4.145: the screw's centre from a flat radial end touching it
SHUTTLE_PLAY = SHUTTLE_HALF + STOP_SCREW_HALF  # 14.145: the tongue's travel each way in the pocket, so the whole is +/-180
STOP_POCKET_AT = STOP_HOLE + 180.0  # middle of the pocket at q6 = 0
Z_SIDE = (Z_RING_LOW + Z_TOP) / 2  # side screws at the ring's mid height

# Accessory pads
PAD_Z1 = Z_RING_LOW + P.PAD_LEN  # 31.5: forward end of the tongues
PAD_EDGE_R = 1.0  # rounding of each tongue's two outer edges along the tool axis; no more, so 1.9 mm of plastic stays round the insert bores next to them
PAD_INSERT_L = 5  # M3 heat-set inserts 5 mm long: bore 5.5 deep (F.insert_bore; was 6.2 for a 5.7 mm insert). 2.5 mm of pad left under it at the bore's edge nearest the gripper motor's barrel, 3.5 on its axis; an 8 mm insert's bore (8.5) would break through
PAD_INSERTS = [(s, y, z) for s in (1, -1) for z in P.PAD_INSERT_Z for y in (-P.PAD_INSERT_Y, P.PAD_INSERT_Y)]  # (side, y, z)


def _hole(r, z0, z1, x, y):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, z1 - z0)


def _radial(r, r0, r1, angle, z):
    """Cylinder of radius r along the radial direction at `angle`, from radius r0 to r1."""
    return Rot(0, 0, angle) * (Pos((r0 + r1) / 2, 0, z) * Rot(0, 90, 0) * Cylinder(r, r1 - r0))


def _disc_rotor_seats():
    """J6 rotor: 3 x M4 into 3 of its 6 holes, heads sunk in the disc's top with M4_UNDER_HEAD of disc under them. The pattern is turned by DISC_CLOCK against the ring."""
    return [Rot(0, 0, DISC_CLOCK) * F.seat((*E.ROTOR_MOUNT_HOLES_XY[k], M4_UNDER_HEAD), (0, 0, 1)) for k in M4_USED]


def _ring_rear_seats():
    """Gripper motor's rear cap: 4 x M3 up through the ring's wall, heads sunk RING_REAR_SINK into its underside."""
    return [F.seat((x, y, Z_RING_LOW + RING_REAR_SINK), (0, 0, -1)) for x, y in REAR_XY]


def _ring_side_seats():
    """Side screws: 3 x M3 in through the ring's wall at mid height, heads sunk F.M3.sink below its outside."""
    r = R_OUT - F.M3.sink
    dirs = [(math.cos(math.radians(a)), math.sin(math.radians(a))) for a in SIDE_ANGLES]
    return [F.seat((r * c, r * s, Z_SIDE), (c, s, 0)) for c, s in dirs]


def _pad_mouth(sign, y, z):
    """Mouth of one pad insert, on the mounting face of the pad on side `sign`: pressed in along X."""
    return F.seat((sign * P.PAD_FACE_X, y, z), (sign, 0, 0))


def pad_insert_mouths():
    """Mouths of the twelve pad inserts, in the order of PAD_INSERTS."""
    return [_pad_mouth(sign, y, z) for sign, y, z in PAD_INSERTS]


def j6_disc():
    """On the J6 rotor. A boss the size of the rotor keeps the disc clear of J6's fixed front face."""
    part = K._cyl_z(E.ROTOR_FLANGE_RADIUS, 0.0, Z_BOSS) + K._cyl_z(R_DISC, Z_BOSS, Z_DISC)
    part = part + (K._cyl_z(STOP_FLANGE_R, STOP_FLANGE_Z0, Z_BOSS) - K._cyl_z(E.ROTOR_FLANGE_RADIUS - 0.5, STOP_FLANGE_Z0 - 1, Z_BOSS + 1))  # stop flange
    for st in _ring_rear_seats():  # scallops in the rim, full height, so the ring's four screw heads clear the disc
        part = part - _hole(F.M3.cbore_d / 2 + HEAD_STEP, Z_BOSS, Z_DISC + 1, st.position.X, st.position.Y)
    for st in _disc_rotor_seats():  # 3 x M4 into the rotor (tip limit 2.7; thread 2.8 / 3.0): hole to 1 mm below the disc, head recess to 1 mm above it
        part = part - st * F.clearance(F.M4, M4_UNDER_HEAD + 1) - st * F.counterbore(F.M4, sink=Z_DISC - M4_UNDER_HEAD)
    for x, y in E.ROTOR_DOWEL_PINS_XY:  # the rotor's three fixed 4 mm pins, turned with the M4 holes
        part = part - Rot(0, 0, DISC_CLOCK) * _hole(PIN_R, -1, PIN_DEPTH, x, y)
    for a in SIDE_ANGLES:  # side screws: a clearance hole in from the rim to a hex nut in a slot near the centre
        part = part - _radial(F.M3.clear_d / 2, NUT_R - 0.5, R_DISC + 1, a, Z_SIDE)
        z0 = Z_SIDE - NUT_HALF_H  # the nut rests on its lower corner at the screw's height
        slot = Pos(NUT_R + NUT_T / 2, 0, (z0 + Z_DISC + 1) / 2) * Box(NUT_T, NUT_W, Z_DISC + 1 - z0)
        part = part - Rot(0, 0, a) * slot
    # J6's hard stop: the step all round under the flange, and the shuttle's pocket.
    part = part - (K._cyl_z(STOP_FLANGE_R + 2, STOP_FLANGE_Z0 - 1, STOP_STEP_TOP) - K._cyl_z(STOP_R_IN, STOP_FLANGE_Z0 - 2, STOP_STEP_TOP + 1))
    half = SHUTTLE_HALF + SHUTTLE_PLAY
    return part - Rot(0, 0, STOP_POCKET_AT) * K._sector(STOP_R_IN, STOP_POCKET_R1, -half, half, STOP_STEP_TOP - 0.5, STOP_POCKET_TOP)


def j6_shuttle():
    """Loose printed piece of J6's hard stop, drawn about +X in the J6 output frame: 4.7 x 7.8 x 2.8 mm. It is laid in the disc's
    pocket before the disc goes onto the rotor."""
    return K._sector(*SHUTTLE_FOOT_R, -SHUTTLE_HALF, SHUTTLE_HALF, *SHUTTLE_FOOT_Z) + K._sector(*SHUTTLE_TONGUE_R, -SHUTTLE_HALF, SHUTTLE_HALF, SHUTTLE_TONGUE_Z[0] - 0.01, SHUTTLE_TONGUE_Z[1])


def j6_shuttle_angle(q6):
    """The shuttle's middle, in the frame of J6's body, once the pocket's end has pushed it; the pocket's middle at q6 = 0."""
    return STOP_POCKET_AT + q6 + (-SHUTTLE_PLAY if q6 > 0 else SHUTTLE_PLAY if q6 < 0 else 0)


def j6_stop_screw():
    """The part of the M3 x 6 set screw that stands proud of J6's front face (fixed to J6's body; z = 0 at that face)."""
    return Rot(0, 0, STOP_HOLE) * _hole(F.M3.d / 2, 0.0, STOP_SCREW_PROUD, E.STATOR_FRONT_MOUNT_RADIUS, 0)


def _pad(sign):
    """One tongue: a block out to the mounting face, less the ring's own cylinder and, past the
    ring, less the gripper motor's barrel and its air gap."""
    block = Pos(sign * P.PAD_FACE_X / 2, 0, (Z_RING_LOW + PAD_Z1) / 2) * Box(P.PAD_FACE_X, 2 * P.PAD_HALF_W, PAD_Z1 - Z_RING_LOW)
    block = fillet(block.edges().filter_by(Axis.Z), PAD_EDGE_R)
    block = block - K._cyl_z(R_OUT - 0.5, Z_RING_LOW - 1, Z_TOP)  # 0.5 mm into the ring, so the two fuse
    return block - K._cyl_z(R_OUT + P.PAD_BARREL_AIR, Z_TOP, PAD_Z1 + 1)


def insert_bore(sign, y, z):
    """Bore for one heat-set insert, in from the mounting face along X, with its lead-in."""
    return _pad_mouth(sign, y, z) * F.insert_bore(PAD_INSERT_L)


def ring():
    """On the gripper motor's rear cap: a donut that slips over the disc, with the two accessory pads."""
    part = K._cyl_z(R_OUT, Z_RING_LOW, Z_TOP) + _pad(1) + _pad(-1)
    part = part - K._cyl_z(R_RING_IN, Z_RING_LOW - 1, Z_TOP + 1)
    for st in _ring_rear_seats():  # 4 x M3 up through the wall into the gripper motor's rear cap, heads sunk underneath
        part = part - st * F.clearance(F.M3, Z_TOP + 1 - Z_RING_LOW - RING_REAR_SINK) - st * F.counterbore(F.M3, sink=RING_REAR_SINK)
    for st in _ring_side_seats():  # side screws through the wall, heads sunk; at 0 deg the head bore runs out through the +X pad
        part = part - st * F.clearance(F.M3, R_OUT - F.M3.sink - R_RING_IN + 1) - st * F.counterbore(F.M3, above=P.PAD_FACE_X + 1 - R_OUT)
    for mouth in pad_insert_mouths():
        part = part - mouth * F.insert_bore(PAD_INSERT_L)
    return part


def j6_parts() -> list:
    """In the J6 output frame (z = 0 at the J6 rotor face, +Z along the tool axis)."""
    return [("grip_j6_disc", j6_disc(), "Tomato"), ("grip_ring", ring(), "Goldenrod"), ("j6_shuttle", Rot(0, 0, STOP_POCKET_AT) * j6_shuttle(), "Peru")]  # the shuttle: loose, drawn in the middle of its pocket


def j6_joints() -> list:
    """Every screw of j6_parts(), in its frame. The pads' twelve inserts take other parts' screws (parts/d405_mount.py uses four)."""
    side = _ring_side_seats()
    nut_grip = math.hypot(side[0].position.X, side[0].position.Y) - (NUT_R + NUT_T)  # head's seat to the nut, held against the outer face of its slot
    return [
        F.Joint(name="j6_disc_rotor", size=F.M4, length=6, seats=tuple(_disc_rotor_seats()), into="thread:el05 rotor", head_part="grip_j6_disc"),
        F.Joint(name="ring_rear", size=F.M3, length=8, seats=tuple(_ring_rear_seats()), into="thread:el05 stator_rear", head_part="grip_ring"),
        F.Joint(name="ring_side", size=F.M3, length=16, seats=tuple(side), into="nut", head_part="grip_ring", grip=nut_grip, gap=P.GRIP_FIT, nut_part="grip_j6_disc"),  # the screw crosses the ring-to-disc fit
    ]
