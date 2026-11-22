"""Mount for an Intel RealSense D405 on grip_ring's -X accessory pad (owner, 2026-11-22). PROTOTYPE:
nothing here is sized for load or tried in print.

d405_mount is one printed part: a plate that bolts to the pad's six inserts, and on the plate's
forward half a cup round the camera. The cup is a copy of the owner's reference mesh
(research/d405_mount/rebotD405_camera.001.stl), measured from it: 45.5 x 45.5 x 25 mm outside, 1.5 mm
walls and floor, 8.43 / 7.0 mm corner radii outside / inside, the floor's edge rounded 3.43 mm
outside and 2.0 mm inside, two 3.2 mm holes 20 mm apart on the floor's centre line. The cup is open
towards the fingertips. Like the reference it has NO opening for the camera's cable.

The camera drawn here is a stand-in block (42 x 42 x 23 mm, the datasheet's outside sizes), not a
model of the D405: its screw holes, lenses and plug are not drawn and have not been checked.

Frame: the J6 output frame of parts/gripper.py (z = 0 at the J6 rotor face, +Z along the tool
axis). The cup's own frame is the reference mesh's: opening on +Z, the two holes on its X axis.

Assembly order:
1. d405_mount -> the ring's -X pad: 6 x M3x8 cap screws through the plate into the pad's inserts.
   All six heads are on the plate's open half, behind the cup.
2. Camera into the cup from the front, back against the floor.
3. 2 x M3 from behind, through the floor into the camera's two rear threads (length to suit the
   camera's thread depth: not measured).
"""

from build123d import Axis, Box, Cylinder, Pos, RectangleRounded, Rot, extrude, fillet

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
# --- Plate on the pad
SIDE = -1  # which pad: -X, the upper side of the wrist in the home pose
PLATE_T = 4.0
PLATE_EDGE_R = 3.0
SCREW_CLEAR_R = 1.7
X_PLATE0 = P.PAD_FACE_X  # 29: on the pad's face
X_PLATE1 = X_PLATE0 + PLATE_T  # 33: the cup's cavity starts here
CUP_AXIS_X = X_PLATE1 - CUP_WALL + CUP_W / 2  # 54.25: camera axis from the tool axis (the cup's near wall is sunk in the plate)
CUP_FLOOR_Z = G.PAD_Z1  # 31.5: underside of the cup's floor, level with the end of the pad
Z_PLATE0, Z_PLATE1 = G.Z_RING_LOW, CUP_FLOOR_Z + CUP_H  # 1.5 .. 56.5
SCREWS = [(y, z) for s, y, z in G.PAD_INSERTS if s == SIDE]

AT_CUP = Pos(SIDE * CUP_AXIS_X, 0, CUP_FLOOR_Z - CUP_Z0) * Rot(0, 0, 90)  # cup frame -> J6 output frame; the cup's X lies along Y


def cup_outer():
    body = Pos(0, 0, CUP_Z0) * extrude(RectangleRounded(CUP_W, CUP_W, CUP_R_OUT), CUP_H)
    return fillet(body.edges().group_by(Axis.Z)[0], CUP_EDGE_OUT)


def cup_cavity():
    """The cavity, run 1 mm out past the rim."""
    inner = CUP_W - 2 * CUP_WALL
    body = Pos(0, 0, CUP_Z0 + CUP_FLOOR) * extrude(RectangleRounded(inner, inner, CUP_R_IN), CUP_H - CUP_FLOOR + 1)
    return fillet(body.edges().group_by(Axis.Z)[0], CUP_EDGE_IN)


def cup_holes():
    return [Pos(sx * CUP_HOLE_X, 0, CUP_Z0 + CUP_FLOOR / 2) * Cylinder(CUP_HOLE_R, CUP_FLOOR + 2) for sx in (-1, 1)]


def cup():
    """The cup alone, in the reference mesh's frame (checks/d405_check.py compares the two)."""
    part = cup_outer() - cup_cavity()
    for h in cup_holes():
        part = part - h
    return part


def mount():
    plate = Pos(SIDE * (X_PLATE0 + X_PLATE1) / 2, 0, (Z_PLATE0 + Z_PLATE1) / 2) * Box(PLATE_T, 2 * P.PAD_HALF_W, Z_PLATE1 - Z_PLATE0)
    plate = fillet(plate.edges().filter_by(Axis.X), PLATE_EDGE_R)
    part = plate + AT_CUP * cup_outer()
    part = part - AT_CUP * cup_cavity()
    for h in cup_holes():
        part = part - AT_CUP * h
    for y, z in SCREWS:  # 6 x M3 into the pad's inserts
        part = part - Pos(SIDE * (X_PLATE0 + X_PLATE1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(SCREW_CLEAR_R, PLATE_T + 2)
    return part


def camera_stand_in():
    """42 x 42 x 23 mm block where the camera sits: back on the cup's floor, 0.5 mm below the rim."""
    body = Pos(0, 0, CUP_Z0 + CUP_FLOOR) * extrude(RectangleRounded(CAM_W, CAM_W, CAM_R), CAM_D)
    return AT_CUP * fillet(body.edges().group_by(Axis.Z)[0], CUP_EDGE_IN)


def parts() -> list:
    """In the J6 output frame."""
    return [("d405_mount", mount(), "MediumSeaGreen"), ("d405_camera_stand_in", camera_stand_in(), "Gainsboro")]
