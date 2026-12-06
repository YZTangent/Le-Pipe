"""Mount for an Intel RealSense D405 on grip_ring's -X accessory pad (owner, 2026-11-22). PROTOTYPE:
nothing here is sized for load or tried in print.

d405_mount is one printed part: a plate that bolts to the pad, a wedge on the plate, and on the
wedge a cup round the camera. Owner (second round): the cup must not hang so far past the pad, sits
a little above it and looks a little downwards, towards the tool axis. So the cup is tipped by TILT,
its lowest corner is ELEV above the plate, and it stands as far back as the plate's screws allow:
the mount uses the pad's two rear rows of inserts (four screws), both left open behind the cup for a
straight driver; the pad's forward row is under the plate, unused.

The cup is a copy of the owner's reference mesh (research/d405_mount/rebotD405_camera.001.stl),
measured from it: 45.5 x 45.5 x 25 mm outside, 1.5 mm walls and floor, 8.43 / 7.0 mm corner radii
outside / inside, the floor's edge rounded 3.43 mm outside and 2.0 mm inside, two 3.2 mm holes 20 mm
apart on the floor's centre line. Like the reference it has NO opening for the camera's cable.

The camera drawn here is a stand-in block (42 x 42 x 23 mm, the datasheet's outside sizes), not a
model of the D405: its screw holes, lenses and plug are not drawn and have not been checked.

Frame: the J6 output frame of parts/gripper.py (z = 0 at the J6 rotor face, +Z along the tool
axis). The cup's own frame is the reference mesh's: opening on +Z, the two holes on its X axis.
In this file's side view, z runs along the tool axis and u is the distance from it on the pad's side.

Assembly order:
1. d405_mount -> the ring's -X pad: 4 x M3x10 cap screws through the plate into the pad's two rear
   rows of inserts.
2. Camera into the cup from the front, back against the floor.
3. 2 x M3 from behind, through the floor into the camera's two rear threads (length to suit the
   camera's thread depth: not measured).
"""

import math

from build123d import Axis, Cylinder, Plane, Polygon, Pos, RectangleRounded, Rot, extrude, fillet

import fasteners as F
import params as P
from parts import gripper as G

# --- Cup, as measured from the reference mesh (its frame)
CUP_W, CUP_H = 45.5, 25.0
CUP_WALL, CUP_FLOOR = 1.5, 1.5
CUP_R_OUT, CUP_R_IN = 8.43, 7.0  # plan corner radii
CUP_EDGE_OUT, CUP_EDGE_IN = 3.43, 2.0  # rounding of the floor's edge
CUP_Z0 = -13.25  # underside of the floor; the rim is at +11.75
CUP_HOLE_X, CUP_HOLE_R = 10.0, 1.6
# --- Camera stand-in
CAM_W, CAM_D = 42.0, 23.0
CAM_R = CUP_R_IN - (CUP_W - 2 * CUP_WALL - CAM_W) / 2  # 6.75: the cavity's corner, less the 0.25 mm of air all round
# --- Plate on the pad, and how the cup stands on it
SIDE = -1  # which pad: -X, the upper side of the wrist in the home pose
TILT = 15.0  # deg (agent's reading of "slightly angled downwards"): the camera axis tips towards the tool axis
ELEV = 4.0  # (agent's reading of "slightly elevated"): the cup's lowest corner above the plate
PLATE_T = 6.0  # owner (third round): thicker than the first 4 mm
PLATE_EDGE_R = 3.0  # plan corners at the plate's rear
SIDE_FILLET_R = 3.0  # owner (third round): the plate's front lower corner, and the corner where the wedge rises from the plate
DRIVER_R, DRIVER_AIR = 3.0, 1.0  # room for a driver over a cap head, and air between it and the cup
SCREW_ROWS = P.PAD_INSERT_Z[:2]  # the pad's two rear rows; the forward row is not used
SCREWS = [(y, z) for s, y, z in G.PAD_INSERTS if s == SIDE and z in SCREW_ROWS]
X_PLATE0 = P.PAD_FACE_X  # 29: on the pad's face
X_PLATE1 = X_PLATE0 + PLATE_T  # 35
_C, _S = math.cos(math.radians(TILT)), math.sin(math.radians(TILT))
_HALF, _FRONT, _BACK = CUP_W / 2, CUP_Z0 + CUP_H, CUP_Z0  # in the cup's frame: half its side, its rim, its floor's underside
# Nothing stands closer to the two rear rows of screws than a driver over their heads plus DRIVER_AIR: neither the
# cup's rearmost low corner (at Z_OPEN) nor the fillet at the foot of the wedge's rear face. That face is square to
# the cup's wall, so it leans forward by TILT and the fillet at its foot turns through 90 - TILT.
_RT = _BACK + CUP_EDGE_OUT + 0.5  # in the cup's frame: where the wedge's top ends, short of the floor's rounded edge
_RISE = ELEV + (_FRONT - _RT) * _S + (CUP_WALL / 2) * _C  # 10.2: that point above the plate
_AHEAD = (_RT - _BACK) * _C + (CUP_WALL / 2) * _S - _RISE * _S / _C  # 1.3: the rear face's foot, forward of Z_OPEN
_FOOT = SIDE_FILLET_R * math.tan(math.radians(90.0 - TILT) / 2)  # 2.3: the foot fillet's reach back along the plate
Z_OPEN = max(SCREW_ROWS) + DRIVER_R + DRIVER_AIR + max(0.0, _FOOT - _AHEAD)  # 21.5
# Cup centre: its lowest corner (rim, pad side) ELEV above the plate; its rearmost low corner at Z_OPEN.
CUP_U = X_PLATE1 + ELEV + _FRONT * _S + _HALF * _C  # 64.0 from the tool axis
CUP_Z = Z_OPEN - _BACK * _C + _HALF * _S  # 40.2


def _side(zc, up):
    """A point of the cup (zc along its axis, `up` away from the pad) as (z, u) in the side view."""
    return (CUP_Z + zc * _C + up * _S, CUP_U - zc * _S + up * _C)


# Owner (fourth round): the mount's front face is parallel to the camera's back, so it lies in the plane of the
# cup's rim and leans forward by TILT. The plate's underside therefore ends short of the cup's lowest corner.
_RIM_LOW = _side(_FRONT, -_HALF + CUP_WALL / 2)  # on the rim, half way through the cup's lower wall
Z_PLATE0, Z_PLATE1 = G.Z_RING_LOW, _RIM_LOW[0] - (_RIM_LOW[1] - X_PLATE0) * _S / _C  # 1.5 .. 43.0: the plate's underside
AT_CUP = Pos(SIDE * CUP_U, 0, CUP_Z) * Rot(0, -SIDE * TILT, 0) * Rot(0, 0, 90)  # cup frame -> J6 output frame; the cup's X lies along Y


def cup_outer():
    body = Pos(0, 0, CUP_Z0) * extrude(RectangleRounded(CUP_W, CUP_W, CUP_R_OUT), CUP_H)
    return fillet(body.edges().group_by(Axis.Z)[0], CUP_EDGE_OUT)


def cup_cavity():
    """The cavity, run 1 mm out past the rim."""
    inner = CUP_W - 2 * CUP_WALL
    body = Pos(0, 0, CUP_Z0 + CUP_FLOOR) * extrude(RectangleRounded(inner, inner, CUP_R_IN), CUP_H - CUP_FLOOR + 1)
    return fillet(body.edges().group_by(Axis.Z)[0], CUP_EDGE_IN)


def _camera_seats():
    """The two camera screws, from behind: heads on the underside of the cup's floor (the cup's frame)."""
    return [F.seat((sx * CUP_HOLE_X, 0, CUP_Z0), (0, 0, -1)) for sx in (-1, 1)]


def _plate_seats():
    """The plate's four M3 screws into the pad's inserts: heads on the plate's outer face."""
    return [F.seat((SIDE * X_PLATE1, y, z), (SIDE, 0, 0)) for y, z in SCREWS]


def cup_holes():
    return [Pos(st.position.X, st.position.Y, CUP_Z0 + CUP_FLOOR / 2) * Cylinder(CUP_HOLE_R, CUP_FLOOR + 2) for st in _camera_seats()]


def cup():
    """The cup alone, in the reference mesh's frame (checks/d405_check.py compares the two)."""
    part = cup_outer() - cup_cavity()
    for h in cup_holes():
        part = part - h
    return part


def _base():
    """Plate and wedge as one side profile, 34 mm wide. The wedge's top lies 0.75 mm inside the cup's tipped
    wall and stops short of the floor's rounded edge; its rear face is square to that wall and its front
    face lies in the plane of the cup's rim (both parallel to the camera's back)."""
    rear_top = _side(_RT, -_HALF + CUP_WALL / 2)
    foot = (Z_OPEN + _AHEAD, X_PLATE1)  # where the rear face meets the plate
    front_low = (Z_PLATE1, X_PLATE0)
    pts = [(Z_PLATE0, X_PLATE0), front_low, _RIM_LOW, rear_top, foot, (Z_PLATE0, X_PLATE1)]
    profile = Polygon(*[(SIDE * u, z) for z, u in pts], align=None)
    corners = [profile.vertices().sort_by_distance((SIDE * u, z, 0))[0] for z, u in (front_low, foot)]
    profile = fillet(corners, SIDE_FILLET_R)
    body = extrude(Plane.XZ * profile, P.PAD_HALF_W, both=True)
    return fillet(body.edges().filter_by(Axis.X).sort_by(Axis.Z)[:2], PLATE_EDGE_R)  # the plate's two rear plan corners


def mount():
    part = _base() + AT_CUP * cup_outer()
    part = part - AT_CUP * cup_cavity()
    for h in cup_holes():
        part = part - AT_CUP * h
    for st in _plate_seats():  # 4 x M3 into the pad's inserts: through the plate, 1 mm past each face
        part = part - st * F.clearance(F.M3, PLATE_T + 1)
    return part


def camera_stand_in():
    """42 x 42 x 23 mm block where the camera sits: back on the cup's floor, 0.5 mm below the rim."""
    body = Pos(0, 0, CUP_Z0 + CUP_FLOOR) * extrude(RectangleRounded(CAM_W, CAM_W, CAM_R), CAM_D)
    return AT_CUP * fillet(body.edges().group_by(Axis.Z)[0], CUP_EDGE_IN)


def parts() -> list:
    """In the J6 output frame."""
    return [("d405_mount", mount(), "MediumSeaGreen"), ("d405_camera_stand_in", camera_stand_in(), "Gainsboro")]


def joints() -> list:
    """Every screw of parts(), in its frame."""
    return [
        F.Joint(name="d405_to_pad", size=F.M3, length=10, seats=tuple(_plate_seats()), into=f"insert:{G.PAD_INSERT_L}", head_part="d405_mount", grip=PLATE_T, counted=False),  # owner, 2026-12-06: the mount's screws are not counted
        F.Joint(name="d405_camera", size=F.M3, length=None, seats=tuple(AT_CUP * st for st in _camera_seats()), into="free:camera's two rear threads (depth not measured; the code says length to suit)", head_part="d405_mount", counted=False),
    ]
