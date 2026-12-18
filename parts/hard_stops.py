"""EXPLORATION, NOT FOR MERGING (branch explore/wrist-stops, on main 7454aa1). The drafts behind the hard stops, kept as a record.
What the owner chose was rewritten into the real parts and is on main: J1, J3, J4 in f2b10c6 (links.py, shoulder.py), J5 and J6 in
f0a9817 (wrist.py, gripper.py). Main's versions are the ones to read; this file is not kept in step with them.
Turned down or superseded, and only here: J6 A (grub screw in a groove / open step, +/-90), J6 B (plate and tooth), J6 P (two steel
pins, +/-173.8), J6 S (ball in two half-grooves, +/-180), J5 ribs and ears at +/-90. J6 T (printed shuttle) and the J5 tabs at
+/-120 are the drafts of what landed. checks/hard_stop_check.py takes j1 j3 j4 j5 j6a j6b j6p j6s j6t; views/hard_stop_*.py render them.

PROTOTYPES (2026-12-15 .. 17): hard end stops for J1, J3, J4, J5 and concepts for J6.
Nothing here is sized for load and none of it is the owner's decision; every figure is the agent's.
Each builder wraps the part on main and adds or cuts the stop, so the parts on main are untouched.

Owner's ranges (sim/build_model.py; CAD angles): J1 -210..210, J3 q3 180..-90, J4, J5, J6 -90..90.

J4  one dog on the thrust spacer (the print shared with J1) in an arc pocket in the elbow housing's plate.
J1  the same spacer; the pocket is a full ring with one fixed block low in it and a loose shuttle between
    dog and block. The dog passes over the block, so the travel is 720 - dog - block - 2 x shuttle = 420.
J3  pads inside the elbow housing that the upper arm's J3 plates land on, as J2's pads on the fork.
    Stops at q3 = 180 (folded) and q3 = J3_OPEN = 0 (straight): the owner's J3 0 .. 180 of 2026-12-16.
J5  stop blocks under the J6 carrier's bridge, over the J5 bracket's two walls only, cut to the bracket's sweep.
J6  A: one M3 grub screw in a front stator hole of J6, in an arc step (open to the outside) under a flange added to the disc.
    B: a printed plate on J6's eight front stator holes with two ears; one tooth under the ring's +X pad.
    Both move everything on the J6 rotor J6_RAISE further out.
"""

import math

from build123d import Box, Cone, Cylinder, Polygon, Pos, Rot, Sphere, extrude

import params as P
import lib.robstride_el05 as E
import fasteners as F
from parts import gripper as G
from parts import links as K
from parts import shoulder as S
from parts import wrist as W


def _wedge(a0, a1, za, zb, r=70.0):
    """Prism over the angles a0 .. a1 (deg, a0 < a1 < a0 + 360) about Z, from za to zb."""
    n = max(2, int(math.ceil((a1 - a0) / 10.0)) + 1)
    pts = [(0.0, 0.0)] + [(r * math.cos(math.radians(a0 + (a1 - a0) * k / (n - 1))), r * math.sin(math.radians(a0 + (a1 - a0) * k / (n - 1)))) for k in range(n)]
    return Pos(0, 0, za) * extrude(Polygon(*pts, align=None), zb - za)


def _sector(r0, r1, a0, a1, za, zb):
    """Piece of a ring: radii r0 .. r1, angles a0 .. a1, z za .. zb. Its two ends are flat, on planes through the axis."""
    return (K._cyl_z(r1, za, zb) - K._cyl_z(r0, za - 1, zb + 1)) & _wedge(a0, a1, za, zb)


# --- J4 and J1: dog on the thrust spacer. z below is from the rotor's face (the spacer's frame).
# The plate the motor hangs from is z -1.0 .. 4.0 (stator face to bearing seat) at both joints; its bore is r 18.5.
DOG_R = 20.0  # the spacer is r 17.0
DOG_HALF = 15.0  # deg each side of its middle, where it leaves the spacer (r 17.0): 8.8 mm across there
DOG_TIP_HALF_W = 3.6  # owner, 2026-12-16: the dog tapers inwards, long side on the spacer. 7.2 mm across at its tip (3.6 is not the owner's figure)
# Where the dog's middle is on the spacer (deg from the spacer's +X; the rotor's six screws are at 30 + 60 k). Owner, 2026-12-16:
# J1's fixed block goes on +Y of the base sleeve, where the wall is 6.35 mm and the rib stands (on +X it is 1.35 mm over a plug
# window), and the dog turns to match. It is one print, so J4's pocket is about +Y of the elbow housing too.
DOG_AT = 90.0
DOG_Z = (1.6, 3.6)  # upper half of the plate; 0.4 under the lower washer
POCKET_R = 20.5  # 1.6 mm of plate left to the stator screws' counterbores (r 22.1)
PLATE_Z = (-1.0, 4.0)
J4_HALF_RANGE = 90.0
J1_BLOCK_HALF = 35.0  # fixed block in the base sleeve, about +X
J1_BLOCK_Z = (PLATE_Z[0], 1.2)  # lower half of the plate; the dog passes 0.4 above it
J1_SHUTTLE_ARC = 100.0
J1_TRAVEL = 720.0 - 2 * DOG_HALF - 2 * J1_BLOCK_HALF - 2 * J1_SHUTTLE_ARC  # 420
SHUTTLE_R = (18.8, 20.2)  # in the ring r 18.5 .. 20.5
SHUTTLE_IN_R = 17.3  # its upper part reaches in over the rotor to r 17.3, so the dog meets 2.7 mm of it


def _dog(r0, r1, za, zb):
    """The dog's plan about +X, cut to the radii r0 .. r1 and z za .. zb: the strip between its two flanks, which run
    straight from the spacer (DOG_HALF at r 17.0) to the tip (DOG_TIP_HALF_W at DOG_R) and on. Every face that meets a
    flank (pocket ends, shuttle ends, block ends) is cut with this same strip, so the two lie flat on each other."""
    x0, y0 = K.THRUST_SPACER_R * math.cos(math.radians(DOG_HALF)), K.THRUST_SPACER_R * math.sin(math.radians(DOG_HALF))
    x1, y1 = math.sqrt(DOG_R**2 - DOG_TIP_HALF_W**2), DOG_TIP_HALF_W
    y = lambda x: y0 + (y1 - y0) / (x1 - x0) * (x - x0)  # noqa: E731
    xa, xb = 12.0, 24.0
    strip = Pos(0, 0, za) * extrude(Polygon((xa, -y(xa)), (xb, -y(xb)), (xb, y(xb)), (xa, y(xa)), align=None), zb - za)
    return (K._cyl_z(r1, za, zb) - K._cyl_z(r0, za - 1, zb + 1)) & strip


def thrust_spacer_dog():
    """links.rs00_thrust_spacer with the dog, middle at DOG_AT. One print for J1 and J4, as on main (owner, 2026-12-16: the same print, with the 2 mm dog)."""
    return K.rs00_thrust_spacer() + Rot(0, 0, DOG_AT) * _dog(K.THRUST_SPACER_R - 0.2, DOG_R, *DOG_Z)


def _j4_pocket():
    """What the dog sweeps from -90 to +90, out to POCKET_R: a piece of ring, and at each end the dog's own strip."""
    r0, za, zb = K.CAP_BORE_R - 0.5, PLATE_Z[0] - 0.5, PLATE_Z[1] + 0.5
    cut = _sector(r0, POCKET_R, -J4_HALF_RANGE, J4_HALF_RANGE, za, zb)
    for q in (-J4_HALF_RANGE, J4_HALF_RANGE):
        cut = cut + Rot(0, 0, q) * _dog(r0, POCKET_R, za, zb)
    return Pos(0, 0, P.J4_ROTOR_Z) * Rot(0, 0, DOG_AT) * cut


def j1_block():
    """The base sleeve's fixed block about DOG_AT (+Y), in the spacer's frame. Its two ends are flanks of the dog's strip, so the shuttle's ends fit dog and block alike."""
    r0, r1, inner = S.ROTOR_BORE_R, POCKET_R + 0.5, J1_BLOCK_HALF - DOG_HALF
    part = _sector(r0, r1, -inner, inner, *J1_BLOCK_Z)
    for q in (-inner, inner):
        part = part + Rot(0, 0, q) * _dog(r0, r1, *J1_BLOCK_Z)
    return Rot(0, 0, DOG_AT) * part


def j1_base_sleeve():
    """shoulder.base_sleeve with the bore opened to POCKET_R all round, less the fixed block about +X."""
    ring = K._cyl_z(POCKET_R, PLATE_Z[0] - 0.5, PLATE_Z[1] + 0.5) - K._cyl_z(S.ROTOR_BORE_R - 0.5, PLATE_Z[0] - 1, PLATE_Z[1] + 1)
    at = Pos(0, 0, P.J1_ROTOR_Z)
    return S.base_sleeve() - at * ring + at * j1_block()


def j1_shuttle():
    """Loose piece in the base sleeve's ring, drawn about +X in the spacer's frame. It lies on J1's stator face.
    Each end is the dog's flank: the dog's strip cut out of it where the dog (or the block's end) stands in contact."""
    reach = DOG_HALF + J1_SHUTTLE_ARC / 2
    low = _sector(SHUTTLE_R[0], SHUTTLE_R[1], -reach, reach, PLATE_Z[0] + 0.1, DOG_Z[1])
    part = low + _sector(SHUTTLE_IN_R, SHUTTLE_R[0] + 0.2, -reach, reach, 0.3, DOG_Z[1])
    for q in (-reach, reach):
        part = part - Rot(0, 0, q) * _dog(10.0, 30.0, PLATE_Z[0] - 1, DOG_Z[1] + 1)
    return part


def j1_shuttle_angle(q1):
    """Where the shuttle's middle sits (deg, base frame) when the dog has pushed it; opposite the block when the dog is not on it."""
    reach = DOG_HALF + J1_SHUTTLE_ARC / 2  # dog's middle to shuttle's middle, in contact
    if q1 + reach > 180.0:
        return DOG_AT + q1 + reach
    if q1 - reach < -180.0:
        return DOG_AT + q1 - reach
    return DOG_AT + 180.0


# --- J3: pads in the elbow housing (forearm_parts' frame: J3 axis along Y through x = ELBOW_OFFSET, z = 0).
J3_FOLD = 180.0
J3_OPEN = 0.0  # sim 180: the arm straight (owner, 2026-12-16: J3 0 .. 180, no need to go beyond; -10 before, the owner's first range was to q3 = -90)
J3_PAD_Y = (K.UA_SEAT + 1.0, K.ELBOW_IN + 0.5)  # 28.5 .. 37.5: 1 mm off the upper arm's body, fused into the cheek (37.0)
J3_SWEEP_R = K.R_LOBE + P.RUN_CLEAR  # 34.0: nothing of a pad inside this, round the plates' lobes and the J3 motor
J3_PAD_REACH = 11.0  # pads end this far off the block's face (x = HOUSING_HX): no feather edge along the keep-out circle
J3_SIDE_AIR = 2.0  # a pad is also cut where a plate's outside face passes, this far out in y: it never runs beside a plate
J3_STEPS = (0, 0.5, 1, 1.5, 2, 3, 4, 5, 7, 9, 12, 15, 20, 25, 30, 40, 50, 60, 75, 90)  # deg short of a limit at which the plates are cut out of the pads


_CACHE = {}


def _ua_j3_plates(q3):
    """The upper arm's two J3 plates in the forearm's frame at q3."""
    if "plates" not in _CACHE:
        _CACHE["plates"] = [s for label, s, _ in K.upper_arm_parts() if label.startswith("upper_arm_plate_j3")]
    at = Pos(P.ELBOW_OFFSET, 0, 0) * Rot(0, -q3, 0) * Pos(0, 0, -P.UPPER_ARM_L)
    return [at * s for s in _CACHE["plates"]]


def _j3_pads():
    if "pads" in _CACHE:
        return _CACHE["pads"]
    hx, e = K.HOUSING_HX, P.ELBOW_OFFSET
    silhouette = K._prism(K._housing_outline(), -60, 60)  # pads stay inside the cheeks' outline, seen from the side
    keep_out = K._cyl_y(J3_SWEEP_R, -60, 60, e, 0.0)
    out = None
    for limit, away, z0, z1 in ((J3_FOLD, -1, 6.0, P.J4_CUP_H), (J3_OPEN, 1, -45.0, -4.0)):
        angles = [limit + away * d for d in J3_STEPS]
        plates = [pl for q in angles for pl in _ua_j3_plates(q)]
        for s in (-1, 1):
            ya, yb = sorted((s * J3_PAD_Y[0], s * J3_PAD_Y[1]))
            pad = Pos(hx - 0.5 + (J3_PAD_REACH + 0.5) / 2, (ya + yb) / 2, (z0 + z1) / 2) * Box(J3_PAD_REACH + 0.5, yb - ya, z1 - z0)
            pad = (pad & silhouette) - keep_out
            for pl in plates:
                pad = pad - pl - Pos(0, s * J3_SIDE_AIR, 0) * pl
            out = pad if out is None else out + pad
    _CACHE["pads"] = out
    return out


def elbow_housing_stops(j3=True, j4=True):
    part = K._elbow_housing()
    if j4:
        part = part - _j4_pocket()
    if j3:
        part = part + _j3_pads()
    return part


# --- J5: stop blocks under the J6 carrier's bridge (J5 output frame: J5 axis along Y through the origin, tool axis +Z).
# Owner, 2026-12-16: only on the thickness of the J5 bracket's two walls (nothing between them, where J5's upper plug is),
# and on the wrist of branch rest-stops (ccb8d0b): walls' round end 32.5, bridge 12 mm off the J5 barrel.
# That bracket's sides are not square to the forearm (they run from the 57 mm floor out to the 65 mm round end) and its
# +X side carries the rest blocks, so a stop block is drawn as J3's pads are: a block under the bridge over each wall,
# less the bracket at every J5_STEPS angle over the range. What is left lands on the bracket at +/-90 and nowhere before.
J5_HALF_RANGE = 120.0
# Nothing of a stop block inside this: RUN_CLEAR outside the far corners of the bracket's rest blocks (face 34.0 from the
# axis, 8 each way along the forearm: 34.9), which are what swings furthest out under the bridge. The walls' round end is 32.5.
J5_SWEEP_R = math.hypot(P.ELBOW_OFFSET - K.R_LOBE, W.BLOCK_HALF) + P.RUN_CLEAR  # 36.4
J5_BLOCK_Z0 = 25.0  # the raw block starts this far from the J5 axis; the bracket's sweep decides the rest
J5_EAR_X = 31.0  # half width of the raw block: 9 mm past the carrier each side
J5_SIDE_AIR = 2.5  # more than the 1.5 mm between a wall and the leg, and the 0.5 mm the raw block runs into the leg
J5_STEPS = (0, 0.5, 1, 1.5, 2, 3, 4, 5, 7, 9, 12, 15, 20, 25, 30, 40, 50, 60, 75, 90)  # deg short of each limit


def _j5_bracket_at(q5, bracket=None):
    """wrist.j5_bracket seen from the carrier at q5."""
    if "bracket" not in _CACHE:
        _CACHE["bracket"] = W.j5_bracket()
    return Rot(0, -q5, 0) * Pos(0, 0, -P.J4_TO_J5) * _CACHE["bracket"]


def _j5_fat_bracket():
    """wrist.j5_bracket and two copies of it J5_SIDE_AIR either way along the J5 axis: what is cut out of the stop blocks, so that
    the part of a block beside a wall (between the wall and the carrier's leg) has the wall's own outline and never runs along its face."""
    if "fat_bracket" not in _CACHE:
        b = W.j5_bracket()
        _CACHE["fat_bracket"] = b + Pos(0, J5_SIDE_AIR, 0) * b + Pos(0, -J5_SIDE_AIR, 0) * b
    return _CACHE["fat_bracket"]


def _j5_blocks():
    if "j5_blocks" in _CACHE:
        return _CACHE["j5_blocks"]
    zb0 = P.J6_FACE_Z - P.EL05_BODY_L - P.J6_BRIDGE_T
    angles = sorted({s * (J5_HALF_RANGE - d) for s in (-1, 1) for d in J5_STEPS})
    keep_out = K._cyl_y(J5_SWEEP_R, -60, 60, 0.0, 0.0)
    # Owner, 2026-12-16: each block runs on from the wall's outside face to the carrier's leg (1.5 mm more), so no slot is left between them.
    # Owner, 2026-12-17: the stops are for seeking the ends gently (calibration), at a clean +/-120, which is as far as J5 turns
    # on main before the bridge glances on the bracket's shoulder; so the tabs go inside the carrier's U, under the bridge, over
    # each of the bracket's two walls and on to the leg (no ears outside the carrier).
    walls = ((W.CA_Y_NEG - 0.5, W.Y_NEG), (W.Y_POS, W.CA_Y_POS + 0.5))
    raw = None
    for ya, yb in walls:
        box = Pos(0, (ya + yb) / 2, (J5_BLOCK_Z0 + zb0 + 0.5) / 2) * Box(2 * W.CA_X, yb - ya, zb0 + 0.5 - J5_BLOCK_Z0)
        raw = box if raw is None else raw + box
    raw = raw - keep_out
    fat = _j5_fat_bracket()
    for q in angles:
        raw = raw - Rot(0, -q, 0) * Pos(0, 0, -P.J4_TO_J5) * fat
    _CACHE["j5_blocks"] = raw
    return raw


def j6_carrier_stops():
    """wrist.j6_carrier with the tabs; the bracket at each limit is also cut out of the carrier itself (a sliver off the bridge's
    lower edges, where it glanced on the bracket just short of 120), so the tabs' faces are what lands."""
    part = W.j6_carrier() + _j5_blocks()
    for q in (-J5_HALF_RANGE, J5_HALF_RANGE):
        part = part - _j5_bracket_at(q)
    return part


# --- J6 (J6 output frame: z = 0 at J6's front face, which is the rotor's face too).
J6_RAISE = 3.0  # both concepts: disc, ring and everything on them sit this much further out
J6_HALF_RANGE = 90.0
# A: pin in a groove
J6_PIN_ANGLE = E.STATOR_FRONT_MOUNT_ANGLES_DEG[0]  # 22.5: the front stator hole the grub screw is in
J6_PIN_R, J6_PIN_PROUD = 1.5, 2.5
J6_FLANGE_R, J6_FLANGE_Z = P.EL05_R, (0.5, 4.0)  # under the ring, flush with the motors' barrel (owner, 2026-12-16; 24.0 with a 1.5 mm wall outside the groove before)
J6_GROOVE_R = (E.STATOR_FRONT_MOUNT_RADIUS - 1.75, J6_FLANGE_R + 2.0)  # from 19.0 out through the rim: a step open to the outside, no outer wall
J6_GROOVE_TOP = 3.0
# B: plate and tooth
J6_PLATE_T = 3.0
J6_PLATE_BORE_R = 16.5
J6_EAR_R = P.PAD_FACE_X  # 29.0
J6_TOOTH_HALF = 8.0
J6_EAR_ARC = 20.0
J6_TOOTH_R0 = P.EL05_R + 0.6


def _raised_disc(up=None):
    """gripper.j6_disc moved out by J6_RAISE on a taller boss; the M4 heads and the pin holes stay where they are on the rotor."""
    up = J6_RAISE if up is None else up
    part = Pos(0, 0, up) * G.j6_disc() + K._cyl_z(E.ROTOR_FLANGE_RADIUS, 0.0, up + 0.5)
    for st in G._disc_rotor_seats():
        x, y = st.position.X, st.position.Y
        part = part - G._hole(F.M4.clear_d / 2, -1, G.M4_UNDER_HEAD + 1, x, y) - G._hole(F.M4.cbore_d / 2, G.M4_UNDER_HEAD, G.Z_DISC + up + 1, x, y)
    for x, y in E.ROTOR_DOWEL_PINS_XY:
        part = part - Rot(0, 0, G.DISC_CLOCK) * G._hole(G.PIN_R, -1, G.PIN_DEPTH, x, y)
    return part


def j6a_disc():
    part = _raised_disc() + (K._cyl_z(J6_FLANGE_R, *J6_FLANGE_Z) - K._cyl_z(E.ROTOR_FLANGE_RADIUS - 0.5, J6_FLANGE_Z[0] - 1, J6_FLANGE_Z[1] + 1))
    a0, a1 = J6_PIN_ANGLE - J6_HALF_RANGE, J6_PIN_ANGLE + J6_HALF_RANGE
    part = part - _sector(*J6_GROOVE_R, a0, a1, J6_FLANGE_Z[0] - 1, J6_GROOVE_TOP)
    for a in (a0, a1):  # each end is the pin's own round, so the pin lies in it all the way round its half
        part = part - Rot(0, 0, a) * G._hole(J6_PIN_R, J6_FLANGE_Z[0] - 1, J6_GROOVE_TOP, E.STATOR_FRONT_MOUNT_RADIUS, 0)
    return part


def j6a_pin():
    """M3 grub screw in J6's front stator hole at J6_PIN_ANGLE, standing J6_PIN_PROUD proud. Fixed to J6's body."""
    return Rot(0, 0, J6_PIN_ANGLE) * G._hole(J6_PIN_R, -4.5, J6_PIN_PROUD, E.STATOR_FRONT_MOUNT_RADIUS, 0)


def j6_ring_raised():
    return Pos(0, 0, J6_RAISE) * G.ring()


def j6b_disc():
    return _raised_disc()


def j6b_plate():
    """Printed plate on J6's front face (fixed): 8 x M3 countersunk into the front stator holes, an ear each side."""
    part = K._cyl_z(P.EL05_R, 0.0, J6_PLATE_T) - K._cyl_z(J6_PLATE_BORE_R, -1, J6_PLATE_T + 1)
    edge = J6_HALF_RANGE + J6_TOOTH_HALF
    for a0 in (edge, -edge - J6_EAR_ARC):
        part = part + _sector(P.EL05_R - 0.5, J6_EAR_R, a0, a0 + J6_EAR_ARC, 0.0, J6_PLATE_T)
    for x, y in E.STATOR_FRONT_MOUNT_HOLES_XY:
        part = part - G._hole(1.7, -1, J6_PLATE_T + 1, x, y) - Pos(x, y, J6_PLATE_T - 0.85) * Cone(1.7, 3.4, 1.7)
    return part


def j6b_ring():
    """gripper.ring moved out by J6_RAISE, with one tooth hanging from the +X pad down beside J6's barrel."""
    low = G.Z_RING_LOW + J6_RAISE
    return j6_ring_raised() + _sector(J6_TOOTH_R0, J6_EAR_R, -J6_TOOTH_HALF, J6_TOOTH_HALF, 0.5, low + 0.5)


# --- J6 to +/-180 (owner, 2026-12-17: "i kinda want 180 on J6"; two drafts to compare). Both flush with the motors' barrel.
J6_STOP_HOLE = E.STATOR_FRONT_MOUNT_ANGLES_DEG[1]  # 67.5: clear of the disc's three M4 heads (75.4 / 195.4 / 315.4 at q6 = 0 are above it, not in its way; the dowel opposite is 52 deg from the nearest)
_J6_R = E.STATOR_FRONT_MOUNT_RADIUS  # 20.75

# P: two steel pins, no moving part. Fixed: an M3 grub screw in the stator hole at J6_STOP_HOLE. Turning: a 1.5 mm dowel pressed
# radially into the disc's flange, opposite it at q6 = 0, across an open step all round the flange's underside.
J6P_RAISE = 3.0
J6P_DOWEL_R, J6P_DOWEL_Z = 0.75, 1.75
J6P_DOWEL_AT = J6_STOP_HOLE + 180.0
J6P_DOWEL_IN = 13.0  # its inner end: 6 mm of it in the flange and the boss
J6P_STEP_R0, J6P_STEP_TOP = 19.0, 3.0
J6P_LIMIT = 180.0 - math.degrees(math.asin((J6_PIN_R + J6P_DOWEL_R) / _J6_R))  # 173.78: the two pins' axes 2.25 mm apart


def j6p_grub():
    return Rot(0, 0, J6_STOP_HOLE) * G._hole(J6_PIN_R, -4.5, J6_PIN_PROUD, _J6_R, 0)


def j6p_dowel():
    return G._radial(J6P_DOWEL_R, J6P_DOWEL_IN, J6_FLANGE_R - 0.5, J6P_DOWEL_AT, J6P_DOWEL_Z)


def j6p_disc():
    part = _raised_disc(J6P_RAISE) + (K._cyl_z(J6_FLANGE_R, *J6_FLANGE_Z) - K._cyl_z(E.ROTOR_FLANGE_RADIUS - 0.5, J6_FLANGE_Z[0] - 1, J6_FLANGE_Z[1] + 1))
    part = part - (K._cyl_z(J6_FLANGE_R + 2, J6_FLANGE_Z[0] - 1, J6P_STEP_TOP) - K._cyl_z(J6P_STEP_R0, J6_FLANGE_Z[0] - 2, J6P_STEP_TOP + 1))
    return part - G._radial(J6P_DOWEL_R, J6P_DOWEL_IN, J6_FLANGE_R + 2, J6P_DOWEL_AT, J6P_DOWEL_Z)


# S: one 3 mm steel ball in two half-grooves. A plate on J6's front face (4 of its 8 stator holes, countersunk) has a groove in
# its top; the disc's flange has one in its underside; the ball sits half in each. Each groove lets the ball's centre go 180 deg,
# so the joint turns 360: +/-180. Longer grooves would give more.
J6S_RAISE = 4.5
J6S_PLATE_T, J6S_GAP, J6S_FLANGE_T = 2.5, 0.3, 2.5
J6S_BALL_R = 1.5
J6S_TRACK_R = 19.5  # groove r 17.85 .. 21.15: 1.85 mm of wall outside it, 1.35 inside
J6S_CHANNEL_HALF = 1.65
J6S_DEPTH = 1.4  # in each part
J6S_GROOVE_AT = 180.0  # middle of both grooves at q6 = 0; the plate's four screws are opposite, at 22.5 / 67.5 / 292.5 / 337.5
J6S_BALL_Z = J6S_PLATE_T + J6S_GAP / 2
J6S_SCREWS = (22.5, 67.5, 292.5, 337.5)


def _j6s_track(za, zb):
    """Groove about +X: the ball's centre goes -90 .. +90 along it. Each end is the ball's own round."""
    cut = _sector(J6S_TRACK_R - J6S_CHANNEL_HALF, J6S_TRACK_R + J6S_CHANNEL_HALF, -90, 90, za, zb)
    for a in (-90, 90):
        cut = cut + Rot(0, 0, a) * G._hole(J6S_BALL_R, za, zb, J6S_TRACK_R, 0)
    return Rot(0, 0, J6S_GROOVE_AT) * cut


def j6s_plate():
    t = J6S_PLATE_T
    part = K._cyl_z(P.EL05_R, 0.0, t) - K._cyl_z(J6_PLATE_BORE_R, -1, t + 1) - _j6s_track(t - J6S_DEPTH, t + 1)
    for a in J6S_SCREWS:  # M3 countersunk (6 mm head): the heads break through the rim by 0.75 mm
        part = part - Rot(0, 0, a) * (G._hole(1.7, -1, t + 1, _J6_R, 0) + Pos(_J6_R, 0, t - 0.65) * Cone(1.7, 3.0, 1.3))
    return part


def j6s_disc():
    z0 = J6S_PLATE_T + J6S_GAP
    part = _raised_disc(J6S_RAISE) + (K._cyl_z(J6_FLANGE_R, z0, z0 + J6S_FLANGE_T) - K._cyl_z(E.ROTOR_FLANGE_RADIUS - 0.5, z0 - 1, z0 + J6S_FLANGE_T + 1))
    return part - _j6s_track(z0 - 1, z0 + J6S_DEPTH)


def j6s_ball(angle):
    return Rot(0, 0, angle) * Pos(J6S_TRACK_R, 0, J6S_BALL_Z) * Sphere(J6S_BALL_R)


def j6s_ball_angle(q6):
    """Where the ball is once the disc's groove end has pushed it (fixed frame); the groove's middle at q6 = 0."""
    return J6S_GROOVE_AT + (q6 - 90 if q6 > 0 else q6 + 90 if q6 < 0 else 0)


def j6_ring_at(up):
    return Pos(0, 0, up) * G.ring()


# T: a small printed shuttle, no plate and no ball (owner, 2026-12-17: "replace the ball with a very small (3mm thick?) shuttle",
# less bought hardware). Fixed: one M3 screw in the stator hole at J6_STOP_HOLE, J6T_PIN_PROUD proud. The shuttle is an L-section
# block on J6's face: its foot (lower level) runs all round an open step under the disc's flange and meets the screw; its tongue
# (upper level) sits in a short pocket in the flange, which carries it round. The disc passes over the screw.
# Travel = (360 - foot - screw) + (pocket - tongue) = 360: +/-180.
J6T_RAISE = 3.0
J6T_PIN_PROUD = 1.5
J6T_R_IN = 17.85  # inner wall of the step and of the pocket
J6T_STEP_TOP = 1.7
J6T_POCKET_R1, J6T_POCKET_TOP = 21.15, 3.1  # 1.85 mm of flange outside the pocket, 0.9 over it
J6T_HALF = 10.0  # deg: the shuttle's half length, foot and tongue alike (about 7 mm long)
J6T_FOOT_R, J6T_FOOT_Z = (18.0, 22.4), (0.15, 1.55)
J6T_TONGUE_R, J6T_TONGUE_Z = (18.0, 21.0), (1.55, 2.95)
J6T_PIN_HALF = math.degrees(math.asin(J6_PIN_R / _J6_R))  # 4.145: the screw's centre from a flat radial end that touches it
J6T_PLAY = (360.0 - (360.0 - 2 * J6T_HALF - 2 * J6T_PIN_HALF)) / 2  # 14.145: the tongue's travel each way in the pocket
J6T_POCKET_AT = J6_STOP_HOLE + 180.0  # middle of the pocket at q6 = 0


def j6t_pin():
    return Rot(0, 0, J6_STOP_HOLE) * G._hole(J6_PIN_R, -4.5, J6T_PIN_PROUD, _J6_R, 0)


def j6t_shuttle():
    """About +X. Printed; 4.4 x 7 x 2.8 mm."""
    return _sector(*J6T_FOOT_R, -J6T_HALF, J6T_HALF, *J6T_FOOT_Z) + _sector(*J6T_TONGUE_R, -J6T_HALF, J6T_HALF, J6T_TONGUE_Z[0] - 0.01, J6T_TONGUE_Z[1])


def j6t_disc():
    part = _raised_disc(J6T_RAISE) + (K._cyl_z(J6_FLANGE_R, *J6_FLANGE_Z) - K._cyl_z(E.ROTOR_FLANGE_RADIUS - 0.5, J6_FLANGE_Z[0] - 1, J6_FLANGE_Z[1] + 1))
    part = part - (K._cyl_z(J6_FLANGE_R + 2, J6_FLANGE_Z[0] - 1, J6T_STEP_TOP) - K._cyl_z(J6T_R_IN, J6_FLANGE_Z[0] - 2, J6T_STEP_TOP + 1))
    half = J6T_HALF + J6T_PLAY
    return part - Rot(0, 0, J6T_POCKET_AT) * _sector(J6T_R_IN, J6T_POCKET_R1, -half, half, J6T_STEP_TOP - 0.5, J6T_POCKET_TOP)


def j6t_shuttle_angle(q6):
    """The shuttle's middle (fixed frame) once the pocket's end has pushed it; the pocket's middle at q6 = 0."""
    return J6T_POCKET_AT + q6 + (-J6T_PLAY if q6 > 0 else J6T_PLAY if q6 < 0 else 0)
