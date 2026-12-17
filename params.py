"""Skeleton parameters and joint frames for robstride_piper_arm_v2.

World frame: Z up, arm reaches along +X, J2/J3/J5 pitch axes along Y.
Every link frame has its long direction along local +Z.
All lengths in mm, angles in degrees.

Every spacing below is derived from what has to fit in it. Nothing is carried from v1.
"""

from build123d import Location, Pos, Rot

# --- Actuator envelopes (from lib/ models; origin = stator front face, +Z = output side)
RS00_R, RS00_BODY_L, RS00_ROTOR_H = 28.5, 51.1, 1.0
RS10P_R, RS10P_BODY_L, RS10P_ROTOR_H = 28.5, 59.1, 1.5
EL05_R, EL05_BODY_L = 23.0, 44.0  # rotor face flush with stator face

# --- Printed-part allowances the spacings are built from
WALL = 4.0  # structural wall between two motors (10 perimeters at 0.4 mm)
SADDLE = 3.0  # thin cradle wall under a motor barrel
RUN_CLEAR = 1.5  # air gap between parts that move past each other
RS_HUB_WEB = 6.0  # printed web bolted to an RS00 / RS10P rotor
EL05_HUB_WEB = 7.0  # printed web bolted to an EL05 rotor (declared screws there now: M4x8 through 5.5 mm, parts/gripper.py and gripper_mech.py; tip limit 2.7 mm, thread 2.8 / 3.0)
EL05_REAR_CLEAR = 1.0  # air behind an EL05 rear cap

# --- Link lengths (owner-specified)
UPPER_ARM_L = 220.0  # J2 axis -> J3 axis
FOREARM_L = UPPER_ARM_L  # J3 axis -> J5 axis; equal to the upper arm so J5 sits directly over J2 at rest

# --- Needle thrust bearing AXK3552 between two AS3552 washers (owner, 2026-11-21: the same
# bearing at J1 and in the J4 experiment, so one size to buy). Catalogue sizes, not measured.
AXK3552_ID, AXK3552_OD, AXK3552_T = 35.0, 52.0, 2.0  # needle cage; its track runs from 39 to 51 mm diameter
AS3552_T = 1.0  # washer, same bore and outside diameter as the cage
THRUST_STACK = AXK3552_T + 2 * AS3552_T  # 4.0
THRUST_POCKET_D = 52.1  # owner: 52.0 or 52.1, a printed pocket comes out tight; 52.2 would let the washer slide

# --- J1: RS00, vertical, rotor up, on a thrust bearing (owner, 2026-11-21 / 22; print-and-try, nothing sized).
# The motor goes into the base sleeve from underneath and hangs from its front face, screwed
# to the sleeve's top flange; its rear cap touches nothing, so the motor's length (51 +/- 1)
# does not matter. The flange's top is the pocket for the thrust bearing.
BASE_FOOT_T = 8.0  # foot plate on the profile (owner, 2026-12-06: 8, was 6)
BASE_REAR_AIR = 3.0  # board to J1's rear cap
J1_STATOR_Z = BASE_REAR_AIR + RS00_BODY_L  # 54.1, underside of the sleeve's flange
J1_ROTOR_Z = J1_STATOR_Z + RS00_ROTOR_H  # 55.1
J1_SEAT_T = 5.0  # flange between J1's front face and the lower washer (owner, 2026-11-24: cap screws, no countersinks): 3.2 mm counterbores + 1.8 under the M3 heads, as J4_CAP_T; M3x6 goes 4.2 mm into the stator (was 3.5, countersunk)
J1_SEAT_Z = J1_STATOR_Z + J1_SEAT_T  # 59.1, floor of the bearing pocket
# On the J1 rotor: a spacer up through the flange and the bearing, then the turret fork's floor,
# which rests on the upper washer.
J1_SPACER_T = J1_SEAT_T + THRUST_STACK - RS00_ROTOR_H  # 8.0: the stack on the rotor at J1 and at J4; the spacer is drawn 0.1 short of it (links.THRUST_SPACER_SHORT)
# 9 mm (was 6). Chosen when the trough for J2's plug still cut into this floor; the trough is gone
# (below), so the 3 mm could come back out. Kept: M3x18 rotor screws sit sunk in it.
TURRET_FLOOR_T = 9.0
# The J2 motor rides on the upper arm (owner, 2026-11-21): its rotor is bolted to the fork.
# J2's plug that faces away from the arm swings past the fork's floor. Owner, 2026-11-21: no trough
# in the floor; raise J2 until the bent XT30 (2+2) plug clears it, assuming the plug and cable
# stand 15 mm off the motor barrel, plus some leeway (RUN_CLEAR).
L_PLUG_H = 15.0  # ASSUMED by the owner, not measured (was a 10 mm estimate)
PLUG_HALF_W = 8.0  # half the plug's width across the barrel
J2_PLUG_SWEEP_R = ((RS10P_R + L_PLUG_H) ** 2 + PLUG_HALF_W**2) ** 0.5 + RUN_CLEAR  # 45.7, far corners of the plug, plus air
# Fork floor to the J2 axis: whichever swings lower, the plug or the round ends of the upper arm's plates (34.0).
ARM_SWING_R = max(RS10P_R + WALL + RUN_CLEAR, J2_PLUG_SWEEP_R)  # 45.7
J2_AXIS_Z = J1_ROTOR_Z + J1_SPACER_T + TURRET_FLOOR_T + ARM_SWING_R  # 117.8 (116.3 before the cap-screw flange, 99.1 before the bearing and the plug clearance)

# --- J2 / J3: RS10P across the link, 59.1 mm body centred on Y = 0 (owner, 2026-11-26; was overall 60.6 centred, -28.8), rotor on -Y
RS10P_STATOR_Y = -RS10P_BODY_L / 2.0  # -29.55

# --- J4: RS00 forearm roll, at the ELBOW end of the forearm (owner, 2026-11-21, EXPERIMENT on
# branch explore/j4-elbow-thrust-bearing; replaces "J4 at the wrist end", 2026-11-20).
# Fixed to the elbow: a cup round the J4 motor's body (owner, 2026-11-22: the dovetailed part wraps
# the actuator). The two elbow plates slide onto dovetail seats on the cup's sides (4 screws each),
# and J4's rear cap is bolted to the cup's floor. On J4's front face: a printed cap held by the
# six stator screws; an AXK3552 needle thrust bearing (35 x 52 x 2, two 1 mm washers) sits on the
# cap. The whole forearm beyond turns on J4's rotor and leans on that bearing.
# Wrist end (owner, 2026-11-22): the J5 bracket and the turning body's upper end piece are one part.
# Its floor sits straight on the body's end; the frame L4 is the floor's underside. J5 is turned a
# quarter turn about its own axis, so one of its two plugs points down into a slot through the floor:
# a bent XT30 head sits in the slot and its cable drops through the middle into the forearm body.
# The floor is as thick as that plug needs: J5_PLUG_H less the SADDLE gap under the barrel, plus 2.5 mm,
# so the plug's head stops short of the body's end.
J5_CLOCK = 90.0  # deg about J5's own axis: its -X plug points down (-Z of the wrist frame), its +X plug up
J5_PLUG_H = 10.0  # owner, 2026-11-22: the bent plug under J5 stands 10 mm off the barrel (J2's swing clearance keeps L_PLUG_H = 15)
WRIST_FLOOR_T = J5_PLUG_H - SADDLE + 2.5  # 9.5 (owner, 2026-12-11; 8.0 before: + 1.0). The plug's head stops 2.5 mm short of the body's end
J4_TO_J5 = WRIST_FLOOR_T + SADDLE + RS00_R  # 41.0, wrist frame L4 (the body's end) -> J5 axis
WRIST_BASE_Z = FOREARM_L - J4_TO_J5  # 179.0 along the forearm from J3: origin of L4, and the turning body's upper end
# Owner, 2026-12-02: the housing's top (the rim round the bearing) is level with the cheeks' round ends about the J3 axis,
# so the face that looks along the forearm is flat from the rim to the round ends, square to the forearm.
# Owner, 2026-12-17: those round ends are 55 mm across, 10 less than the upper arm's J3 plates (links.R_LOBE = 32.5, as the
# housing's were): the plates stand 5 mm proud of the housing (intended), the top and J4 are 5 mm nearer the J3 axis, and the
# 5 mm is in the turning body's J4 end piece (links.J4_JOINT_T), so the body and J3 to J5 are as they were.
# Before 2026-12-02 the top was at 36.0, the face leaning 5 deg.
ELBOW_LOBE_R = 27.5  # round end of the elbow housing's two cheeks, on the J3 axis (links.HOUSING_LOBE_R)
J4_CUP_H = ELBOW_LOBE_R  # 27.5 (32.5 before 2026-12-17): top of the housing above the J3 axis
J4_CUP_FLOOR = 6.0  # cup floor under J4's rear cap, below z = 0
J4_CUP_WALL, J4_CUP_FIT = 3.0, 0.15  # wall round the barrel, air round it
J4_CAP_T = 5.0  # plate on the stator face (was a separate printed cap): 3.2 mm counterbores for the M3 cap heads + 1.8 mm under them
J4_RIM_H = 2.5  # rim round the thrust bearing's lower washer, above the plate
# PROTOTYPE (owner, 2026-12-01, branch explore/elbow-housing): J4 hangs from its FRONT face. The elbow housing's top is
# the plate on the stator face and the bearing's seat; the motor goes in from underneath and its rear end, with both
# plugs, sticks out below the housing. J4 is therefore 22.6 mm further back than on main (rear cap was level with the
# J3 axis, J4_STATOR_Z = RS00_BODY_L = 51.1); the turning forearm body is that much longer, J3 to J5 unchanged.
J4_STATOR_Z = J4_CUP_H - J4_RIM_H - J4_CAP_T  # 20.0
J4_ROTOR_Z = J4_STATOR_Z + RS00_ROTOR_H  # 21.0
AXK_BORE_R, AXK_OUT_R, AXK_STACK = AXK3552_ID / 2, AXK3552_OD / 2, THRUST_STACK  # the same bearing as at J1
AXK_TRACK_R = 22.5  # middle of the needle track (39 .. 51 mm)
J4_HUB_Z = J4_STATOR_Z + J4_CAP_T + AXK_STACK  # 29.0: underside of the part that rides on the bearing

# --- Elbow offset (owner decision: in-plane, PiPER-style, so the arm can fold).
# The forearm axis is shifted perpendicular to itself, in the plane of motion, so that at
# q3 = 180 the forearm lies flat on the front of the upper arm. Sized for a flat fold:
# room for a motor-sized lobe on each link (J5 lies over J2 when folded) plus air.
ELBOW_OFFSET = (RS10P_R + WALL) + RUN_CLEAR + (RS00_R + WALL)  # 66.5

# --- J5: RS00 wrist pitch, across the forearm, 51.1 mm body centred on Y = 0 as J2 / J3 (owner, 2026-12-09; was overall length with the rotor centred, -25.05), rotor on -Y
J5_STATOR_Y = -RS00_BODY_L / 2.0  # -25.55
WRIST_BRACKET_HX = RS00_R  # 28.5 (historic: the wrist bracket was 57 mm wide, walls and floor alike; since 2026-12-16 its walls' round end is 32.5 and its floor the body's 48)

# --- J6: EL05 tool roll, in line, right after the J5 barrel.
# Between the J5 barrel and J6's rear cap: 12 mm of air (owner's figure, 2026-12-13: for a bent XT30 (2+2) plug on J5's
# upper port, J5_PLUG_H = 10 off the barrel; 3.5 before, and nothing could be plugged there) and the 6 mm bridge of the
# carrier that J6's rear cap bolts to. The plug's far corners pass 1.2 mm under the bridge, not RUN_CLEAR:
# accepted by the owner, 2026-12-15 (12.3 would give 1.5); checks/j5_sweep_check.py holds it to 1.15.
J6_BRIDGE_T = 6.0
J6_GAP_TO_J5 = 12.0 + J6_BRIDGE_T  # 18.0 (9.5 before)
J6_FACE_Z = RS00_R + J6_GAP_TO_J5 + EL05_BODY_L  # 90.5 along the tool axis from J5 (82.0 before)

# --- Gripper: EL05 in line with the tool axis, right behind the J6 output
# Between them (owner decision, after the reBot-DevArm gripper connector): a disc on the J6 rotor
# and a plain ring on the gripper motor's rear cap that slips over the disc; screws go in from
# the side through the ring into hex nuts held near the disc's centre.
GRIP_BOSS_H = 4.0  # boss on the J6 rotor (1.0 before 2026-12-17: 3 mm more for J6's hard stop, the flange with the shuttle's step and pocket under the disc, parts/gripper.py)
GRIP_DISC_R = 16.5  # disc radius; the ring's wall (16.65 .. 23) then carries the gripper motor's rear screws
GRIP_FIT = 0.15  # air between the disc and the ring
GRIP_GAP_TO_J6 = 12.0  # 9.0 before 2026-12-17 (+ 3 for J6's hard stop, as GRIP_BOSS_H). J6 output face to the gripper motor's rear cap = top of the ring. Owner, 2026-12-07: joint thinned ("maybe about 8.5 mm thick down from the current 11": the disc is 8.5, was 11; this was 11.5)
GRIP_MOTOR_CLOCK = 0.0  # deg (owner, 2026-12-09; was 8.0, which put the motor's rear screws at 45/135/225/315 in the ring): the motor's eight front holes (22.5 + 45k) now sit symmetric about the rail, so the carrier's screws are level in pairs; its rear screws are at 37/127/217/307 in the ring
GRIP_FACE_Z = GRIP_GAP_TO_J6 + EL05_BODY_L  # 56.0 (53.0 before 2026-12-17) from the J6 output face (55.5 before 2026-12-07)
# Accessory pads on the gripper motor's ring (owner, 2026-11-22): one tongue on +X and one on -X of
# grip_ring, running forward along the gripper motor's barrel, each with six M3 heat-set inserts.
PAD_HALF_W = 17.0  # 34 mm wide, as the arm's plate tongues
PAD_FACE_X = 29.0  # mounting face, from the tool axis: 6 mm outside the motors' barrel (leaves 2.5 mm under the 5.5 mm insert bores, at their edge nearest the barrel; 1.7 under the 6.2 mm bores before 2026-12-04)
PAD_LEN = 30.0  # along the tool axis, from the ring's lower edge
PAD_BARREL_AIR = 0.3  # between a tongue and the gripper motor's barrel
PAD_INSERT_Y = 12.0  # inserts at y = +/-12 ...
PAD_INSERT_Z = (9.5, 19.5, 29.5)  # ... and these heights above the J6 output face (24 x 10 mm pattern)
# Gripper mechanism (gripper_rack.py, rack and pinion; owner, 2026-12-06) sits on the gripper motor's output face: the L6 frame moved
# out by GRIP_FACE_Z and turned by GRIP_RAIL_CLOCK about the tool axis.
GRIP_RAIL_CLOCK = 90.0  # deg (owner): at q6 = 0 the rail lies along L6's Y, parallel to the J5 axis (was X)
GRIP_DEFAULT_OPEN = 0.0  # mm between the gripping faces in the default views and in arm.py (owner: closed)
GRIP_RAIL_SEAT = 12.4  # gripper motor's face to the rail's underside: 0.8 mm over the pinion's top (gripper_rack.Z_GEAR1 = 11.6). The crank-slider gripper (gripper_mech.py, tag gripper/slider-crank) had 14.1
RAIL_PLANE_Z = GRIP_FACE_Z + GRIP_RAIL_SEAT  # 67.9 from the J6 output face
JAW_L = 70.0  # owner: finger length, jaw block to tip (Maker Arm is 80)
JAW_OPEN_MM = 105.0  # owner: at least 105 (Maker Arm opens 104.8)

J5_AXIS_TO_RAIL = J6_FACE_Z + RAIL_PLANE_Z  # 155.9 (147.4 before)

POSES = {
    # q2 = 0 is upper arm straight up; q3 = 0 is forearm in line with the upper arm.
    "home": dict(q1=0, q2=0, q3=90, q4=0, q5=0, q6=0),
    "reach": dict(q1=0, q2=90, q3=0, q4=0, q5=0, q6=0),
    "work": dict(q1=30, q2=30, q3=80, q4=0, q5=40, q6=0),
    "wrist_up": dict(q1=0, q2=0, q3=90, q4=0, q5=-90, q6=0),
    "wrist_down": dict(q1=0, q2=0, q3=90, q4=0, q5=90, q6=0),
    "rolled": dict(q1=0, q2=0, q3=90, q4=90, q5=60, q6=90),
    # 'folded' (q2 = 0, q3 = 180: forearm hanging in front of the base) was dropped by the owner on 2026-12-06:
    # the gripper there is inside the 80 mm base sleeve.
    # Upper arm laid back horizontal, forearm folded flat on top of it, pointing forward.
    "rest": dict(q1=0, q2=-90, q3=180, q4=0, q5=0, q6=0),
}


def frames(q1=0.0, q2=0.0, q3=0.0, q4=0.0, q5=0.0, q6=0.0) -> dict[str, Location]:
    """Link frames. Lk is the frame that moves with joint k's output."""
    l1 = Rot(0, 0, q1)
    l2 = l1 * Pos(0, 0, J2_AXIS_Z) * Rot(0, q2, 0)
    l3 = l2 * Pos(0, 0, UPPER_ARM_L) * Rot(0, q3, 0)
    l3f = l3 * Pos(-ELBOW_OFFSET, 0, 0)  # forearm axis, offset from the J3 axis
    l4 = l3f * Pos(0, 0, WRIST_BASE_Z) * Rot(0, 0, q4)  # wrist frame; J4 itself sits back at J4_ROTOR_Z
    l5 = l4 * Pos(0, 0, J4_TO_J5) * Rot(0, q5, 0)
    l6 = l5 * Pos(0, 0, J6_FACE_Z) * Rot(0, 0, q6)
    return {"L0": Location(), "L1": l1, "L2": l2, "L3": l3, "L3F": l3f, "L4": l4, "L5": l5, "L6": l6}


def j5_motor_at(z: float = None) -> Location:
    """J5 motor in the wrist frame: across the forearm, rotor on -Y, turned J5_CLOCK about its own axis."""
    return Pos(0, J5_STATOR_Y, J4_TO_J5 if z is None else z) * Rot(90, 0, 0) * Rot(0, 0, J5_CLOCK)


def motor_mounts(f: dict[str, Location]) -> dict[str, Location]:
    """Placement of each actuator's own origin (stator front face, +Z out)."""
    to_neg_y = Rot(90, 0, 0)  # motor +Z -> link -Y
    return {
        "rs00_j1": f["L0"] * Pos(0, 0, J1_STATOR_Z),
        "rs10p_j2": f["L2"] * Pos(0, RS10P_STATOR_Y, 0) * to_neg_y,  # body on the upper arm, rotor on the fork
        "rs10p_j3": f["L2"] * Pos(0, RS10P_STATOR_Y, UPPER_ARM_L) * to_neg_y,
        "rs00_j4": f["L3F"] * Pos(0, 0, J4_STATOR_Z),
        "rs00_j5": f["L4"] * j5_motor_at(),
        "el05_j6": f["L5"] * Pos(0, 0, J6_FACE_Z),
        "el05_grip": f["L6"] * Pos(0, 0, GRIP_FACE_Z) * Rot(0, 0, GRIP_MOTOR_CLOCK),
    }
