"""J6 output to the gripper motor, after the reBot-DevArm gripper connector
(research/rebot_devarm: "Gripper Connector A" on the J6 rotor, "Gripper Connector B" on the
gripper motor's stator): a disc on J6, a ring on the gripper motor that slips over the disc,
and screws driven in from the side through the ring into the disc.

Assembly order:
1. grip_j6_disc -> J6 output face: 3 x M4 into the rotor (heads sunk in the disc's top), the
   three 4 mm pins in their holes. Drop an M3 hex nut into each of the three slots near its centre.
2. grip_ring (a plain donut, as tall as the disc) -> gripper motor's rear cap: 4 x M3 up
   through the ring's wall from its underside, heads sunk.
3. Slip the ring over the disc and drive 3 x M3 in from the side, into the nuts.
No heat-set inserts in the joint itself (owner: they cost wall thickness in a printed part). The
side screws are at mid height of both parts.

Accessory pads (owner, 2026-11-22): grip_ring carries two tongues, on +X and -X, that run forward
along the gripper motor's barrel. Each has a flat face with six M3 heat-set inserts (owner: inserts
here, the one exception to the rule above), pressed in from the face. The side screw at 0 deg lies
under the +X tongue: its head bore runs out through the tongue's face. parts/d405_mount.py bolts on.
"""

import math

from build123d import Axis, Box, Cone, Cylinder, Pos, Rot, fillet

import fasteners as F
from parts import links as K
import params as P
import lib.robstride_el05 as E

M4_CLEAR_R = 2.25
M4_HEAD_R = 3.6  # recess for an M4 cap head (7 mm dia, 4 mm tall)
M4_UNDER_HEAD = 5.5  # plastic under the M4 heads: an M4x8 then goes 2.5 mm into the 2.7 mm threads
M4_USED = (1, 3, 5)  # 3 of the rotor's 6 M4 holes (owner: 3 is enough): 90, 210, 330 deg
M3_HEAD_R, M3_HEAD_SINK = 3.0, 3.2
NUT_W, NUT_T, NUT_HALF_H = 5.7, 2.7, 3.3  # slot for an M3 hex nut: 5.5 across flats, 2.4 thick, 6.35 across corners
NUT_R = 1.8  # inner face of the nut slots, from the axis (owner: as close to the centre as they go; the three nuts would touch at 1.6)
HEAD_STEP = 0.4  # the disc's scallops are this much bigger in radius than the ring's head recesses
PIN_R, PIN_DEPTH = E.ROTOR_DOWEL_SLIP_BORE_D / 2, 3.6  # the pins stand 3.0 mm proud
SIDE_ANGLES = (0.0, 120.0, 240.0)  # side screws: clear of the M4 screws and the pins
REAR_ANGLES = (45.0, 135.0, 225.0, 315.0)  # gripper motor's 4 rear-cap screws, with the motor clocked by P.GRIP_MOTOR_CLOCK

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
Z_RING_LOW = Z_BOSS + 0.5  # ring stops 1.5 mm above J6's fixed front face
Z_SIDE = (Z_RING_LOW + Z_TOP) / 2  # side screws at the ring's mid height

# Accessory pads
PAD_Z1 = Z_RING_LOW + P.PAD_LEN  # 31.5: forward end of the tongues
PAD_EDGE_R = 1.0  # rounding of each tongue's two outer edges along the tool axis; no more, so 1.9 mm of plastic stays round the insert bores next to them
INSERT_R, INSERT_DEPTH, INSERT_LEAD = 2.025, 6.2, 0.5  # bore for an M3 heat-set insert 5.7 mm long, 0.5 mm x 45 deg lead-in
PAD_INSERTS = [(s, y, z) for s in (1, -1) for z in P.PAD_INSERT_Z for y in (-P.PAD_INSERT_Y, P.PAD_INSERT_Y)]  # (side, y, z)


def _hole(r, z0, z1, x, y):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, z1 - z0)


def _radial(r, r0, r1, angle, z):
    """Cylinder of radius r along the radial direction at `angle`, from radius r0 to r1."""
    return Rot(0, 0, angle) * (Pos((r0 + r1) / 2, 0, z) * Rot(0, 90, 0) * Cylinder(r, r1 - r0))


def j6_disc():
    """On the J6 rotor. A boss the size of the rotor keeps the disc clear of J6's fixed front face."""
    part = K._cyl_z(E.ROTOR_FLANGE_RADIUS, 0.0, Z_BOSS) + K._cyl_z(R_DISC, Z_BOSS, Z_DISC)
    for x, y in REAR_XY:  # scallops in the rim, full height, so the ring's four screw heads clear the disc
        part = part - _hole(M3_HEAD_R + HEAD_STEP, Z_BOSS, Z_DISC + 1, x, y)
    for k in M4_USED:  # 3 x M4 into the rotor (threads only 2.7 mm deep), heads sunk
        x, y = E.ROTOR_MOUNT_HOLES_XY[k]
        part = part - _hole(M4_CLEAR_R, -1, Z_DISC + 1, x, y)
        part = part - _hole(M4_HEAD_R, M4_UNDER_HEAD, Z_DISC + 1, x, y)
    for x, y in E.ROTOR_DOWEL_PINS_XY:  # the rotor's three fixed 4 mm pins
        part = part - _hole(PIN_R, -1, PIN_DEPTH, x, y)
    for a in SIDE_ANGLES:  # side screws: a clearance hole in from the rim to a hex nut in a slot near the centre
        part = part - _radial(F.M3.clear_d / 2, NUT_R - 0.5, R_DISC + 1, a, Z_SIDE)
        z0 = Z_SIDE - NUT_HALF_H  # the nut rests on its lower corner at the screw's height
        slot = Pos(NUT_R + NUT_T / 2, 0, (z0 + Z_DISC + 1) / 2) * Box(NUT_T, NUT_W, Z_DISC + 1 - z0)
        part = part - Rot(0, 0, a) * slot
    return part


def _pad(sign):
    """One tongue: a block out to the mounting face, less the ring's own cylinder and, past the
    ring, less the gripper motor's barrel and its air gap."""
    block = Pos(sign * P.PAD_FACE_X / 2, 0, (Z_RING_LOW + PAD_Z1) / 2) * Box(P.PAD_FACE_X, 2 * P.PAD_HALF_W, PAD_Z1 - Z_RING_LOW)
    block = fillet(block.edges().filter_by(Axis.Z), PAD_EDGE_R)
    block = block - K._cyl_z(R_OUT - 0.5, Z_RING_LOW - 1, Z_TOP)  # 0.5 mm into the ring, so the two fuse
    return block - K._cyl_z(R_OUT + P.PAD_BARREL_AIR, Z_TOP, PAD_Z1 + 1)


def insert_bore(sign, y, z):
    """Bore for one heat-set insert, in from the mounting face along X, with its lead-in."""
    tool = Pos(0, 0, -INSERT_DEPTH / 2) * Cylinder(INSERT_R, INSERT_DEPTH)
    tool = tool + Pos(0, 0, -INSERT_LEAD / 2) * Cone(INSERT_R, INSERT_R + INSERT_LEAD, INSERT_LEAD)
    tool = tool + Pos(0, 0, 0.5) * Cylinder(INSERT_R + INSERT_LEAD, 1.0)
    return Pos(sign * P.PAD_FACE_X, y, z) * Rot(0, sign * 90, 0) * tool


def ring():
    """On the gripper motor's rear cap: a donut that slips over the disc, with the two accessory pads."""
    part = K._cyl_z(R_OUT, Z_RING_LOW, Z_TOP) + _pad(1) + _pad(-1)
    part = part - K._cyl_z(R_RING_IN, Z_RING_LOW - 1, Z_TOP + 1)
    for x, y in REAR_XY:  # 4 x M3 up through the wall into the gripper motor's rear cap, heads sunk underneath
        part = part - _hole(F.M3.clear_d / 2, Z_RING_LOW - 1, Z_TOP + 1, x, y)
        part = part - _hole(M3_HEAD_R, Z_RING_LOW - 1, Z_RING_LOW + M3_HEAD_SINK, x, y)
    for a in SIDE_ANGLES:  # side screws through the wall, heads sunk; at 0 deg the head bore runs out through the +X pad
        part = part - _radial(F.M3.clear_d / 2, R_RING_IN - 1, R_OUT + 1, a, Z_SIDE)
        part = part - _radial(M3_HEAD_R, R_OUT - M3_HEAD_SINK, P.PAD_FACE_X + 1, a, Z_SIDE)
    for sign, y, z in PAD_INSERTS:
        part = part - insert_bore(sign, y, z)
    return part


def j6_parts() -> list:
    """In the J6 output frame (z = 0 at the J6 rotor face, +Z along the tool axis)."""
    return [("grip_j6_disc", j6_disc(), "Tomato"), ("grip_ring", ring(), "Goldenrod")]
