"""Joint conventions of the simulation model and its rest stops, shared by build_model.py, verify.py and showcase.py.

Light: imports params and gripper_rack only (no part is built).

The model's joint values s are zero in the CAD pose 'rest' (docs/adr/0001):
    q1 = s1, q2 = s2 - 90, q3 = 180 - s3, q4 = s4, q5 = s5, q6 = s6      (q as in params.frames)
"""

import math
import os
import sys

import numpy as np

SIM = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(SIM)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from build123d import Location, Pos  # noqa: E402

import params as P  # noqa: E402
from parts import gripper_rack as GM  # noqa: E402  (the gripper arm.py builds)

DEG = math.pi / 180.0
MM = 1e-3

# --- Owner: joint ranges in the model's joint values, deg
RANGE_DEG = {1: (-210, 210), 2: (0, 180), 3: (0, 270), 4: (-90, 90), 5: (-90, 90), 6: (-90, 90)}
# Joint axis in the child link's frame. J3 is -Y: the model's J3 opens the fold (q3 = 180 - s3).
AXIS = {1: (0, 0, 1), 2: (0, 1, 0), 3: (0, -1, 0), 4: (0, 0, 1), 5: (0, 1, 0), 6: (0, 0, 1)}
FRAME = {0: "L0", 1: "L1", 2: "L2", 3: "L3", 4: "L4", 5: "L5", 6: "L6"}
JOINT_MOTOR = {1: "rs00", 2: "rs10p", 3: "rs10p", 4: "rs00", 5: "rs00", 6: "el05"}  # as checks/loads.py
JAW_STROKE = GM.STROKE * MM  # 0.0525 m per jaw


# --- Rest stops (owner, 2026-12-13 .. 16). With all joints at 0 (the rest pose) these pairs of parts meet by design
# (0 mm in the CAD; in the model they touch or stand just clear, and press together once gravity acts): the J5 bracket's
# two rest blocks land on the J2 plates' round ends, the J6 carrier's tab on the J2 motor's barrel. Each pair is written in
# alphabetical order, which is_rest_stop relies on. The same parts can also meet where they should not, so a contact
# counts as a rest stop only with J3, J4 and J5 within REST_STOP_JOINT of 0 and no deeper than REST_STOP_PRESS.
REST_STOPS = (("upper_arm_plate_j2_motor", "wrist_j5_bracket"), ("upper_arm_plate_j2_pivot", "wrist_j5_bracket"), ("rs10p_j2", "wrist_j6_carrier"))
# What each stopped part lands on is round about the J2 axis: its radius, mm (build_model.py cuts the part's convex pieces back to it).
REST_STOP_RADIUS = {"wrist_j5_bracket": P.RS10P_R + P.WALL, "wrist_j6_carrier": P.RS10P_R}  # the plates' round end (links.R_LOBE), the motor's barrel
REST_STOP_GAP = 0.1 * MM  # with the joints placed at exactly 0, each stop is within this of its barrel, in or out
REST_STOP_JOINT = 1.0 * DEG
REST_STOP_PRESS = 0.5 * MM  # (the tab sits 0.1 mm in with the motors off)


def is_rest_stop(model, data, contact) -> bool:
    """True if the contact is a pair of REST_STOPS (collision pieces are named <part>_c<k>) resting as designed."""
    parts = []
    for g in (contact.geom1, contact.geom2):
        mesh = model.geom_dataid[g]
        parts.append(model.mesh(mesh).name.rsplit("_c", 1)[0] if mesh >= 0 else "")
    near_zero = all(abs(data.qpos[model.joint(f"joint{k}").qposadr[0]]) < REST_STOP_JOINT for k in (3, 4, 5))
    return tuple(sorted(parts)) in REST_STOPS and near_zero and contact.dist > -REST_STOP_PRESS


def loads_masses():
    """(moving mass, base mass) in g as checks/loads.txt states them."""
    import re

    text = open(os.path.join(ROOT, "checks", "loads.txt")).read()
    return float(re.search(r"moving \(link 1 and beyond\):\s*([\d.]+)", text).group(1)), float(re.search(r"link 0:\s*([\d.]+)", text).group(1))


def cad_angles(s):
    """Model joint values (deg, J1..J6) -> keyword arguments of params.frames."""
    return dict(q1=s[0], q2=s[1] - 90.0, q3=180.0 - s[2], q4=s[3], q5=s[4], q6=s[5])


def sim_angles(q1=0.0, q2=0.0, q3=0.0, q4=0.0, q5=0.0, q6=0.0):
    """params.frames angles (deg) -> model joint values (deg, J1..J6)."""
    return [q1, q2 + 90.0, 180.0 - q3, q4, q5, q6]


def mat(loc: Location) -> np.ndarray:
    """4x4 of a build123d Location, translation in metres."""
    o = loc.position
    cols = [(loc * Pos(*e)).position - o for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    m = np.eye(4)
    for k, c in enumerate(cols):
        m[:3, k] = (c.X, c.Y, c.Z)
    m[:3, 3] = (o.X * MM, o.Y * MM, o.Z * MM)
    return m


# ---------------------------------------------------------------------------------------------
# Gripper: rack and pinion (parts/gripper_rack.py). One pinion on the motor, a rack on each jaw.
# ---------------------------------------------------------------------------------------------
PINION_M_PER_RAD = GM.R_PITCH * MM  # jaw travel per radian of pinion turn: the pitch radius, 7.2 mm
PINION_MAX = GM.STROKE / GM.R_PITCH  # rad, closed -> fully open (7.29 rad = 418 deg)


def pinion_turn(stroke_mm: float) -> float:
    """Pinion turn (rad, from closed, about +Z of the gripper frame; positive opens) for one jaw's travel
    from closed. The same as gripper_rack.pinion_angle_deg(2 * stroke)."""
    return stroke_mm / GM.R_PITCH
