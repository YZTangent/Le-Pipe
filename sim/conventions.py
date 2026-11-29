"""Joint conventions of the simulation model, shared by build_model.py, verify.py and pick_place.py.

Light: imports params and gripper_mech only (no part is built).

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
from parts import gripper_mech as GM  # noqa: E402

DEG = math.pi / 180.0
MM = 1e-3

# --- Owner: joint ranges in the model's joint values, deg
RANGE_DEG = {1: (-210, 210), 2: (0, 180), 3: (0, 270), 4: (-90, 90), 5: (-90, 90), 6: (-90, 90)}
# Joint axis in the child link's frame. J3 is -Y: the model's J3 opens the fold (q3 = 180 - s3).
AXIS = {1: (0, 0, 1), 2: (0, 1, 0), 3: (0, -1, 0), 4: (0, 0, 1), 5: (0, 1, 0), 6: (0, 0, 1)}
FRAME = {0: "L0", 1: "L1", 2: "L2", 3: "L3", 4: "L4", 5: "L5", 6: "L6"}
JOINT_MOTOR = {1: "rs00", 2: "rs10p", 3: "rs10p", 4: "rs00", 5: "rs00", 6: "el05"}  # as checks/loads.py
JAW_STROKE = GM.STROKE * MM  # 0.0525 m per jaw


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
# Gripper linkage
# ---------------------------------------------------------------------------------------------
def grip_state(stroke_mm: float):
    """For one jaw's travel from closed: crank turn c (rad, from closed, about +Z of the gripper
    frame) and rod turn r relative to the crank (rad, from closed)."""
    phi = GM.phi_at(2.0 * stroke_mm)
    return math.radians(GM.PHI_CLOSED - phi), _rod_angle(phi) - _rod_angle(GM.PHI_CLOSED) - math.radians(GM.PHI_CLOSED - phi)


def _rod_angle(phi: float) -> float:
    """Rod direction in the gripper frame, as gripper_mech.parts() places rod A."""
    p = math.radians(phi)
    pin = (GM.CRANK_R * math.cos(p), -GM.CRANK_R * math.sin(p))
    jaw_pin = (GM.CAR_X0 + GM.stroke_at(phi), -GM.PIN_Y)
    return math.atan2(jaw_pin[1] - pin[1], jaw_pin[0] - pin[0])


def grip_fits():
    """Quartics through zero in the crank turn c: jaw travel (m) and rod turn (rad). MuJoCo's joint
    equality takes exactly this form. Also the straight lines the URDF's mimic joints use, in the
    jaw travel. Returns the coefficients and the worst errors."""
    cs = np.linspace(0.0, math.radians(GM.PHI_CLOSED - GM.PHI_OPEN), 600)
    phis = GM.PHI_CLOSED - np.degrees(cs)
    s = np.array([GM.stroke_at(p) for p in phis]) * MM
    r = np.array([_rod_angle(p) - _rod_angle(GM.PHI_CLOSED) for p in phis]) - cs
    a = np.vstack([cs**k for k in range(1, 5)]).T
    jaw_c = np.linalg.lstsq(a, s, rcond=None)[0]
    rod_c = np.linalg.lstsq(a, r, rcond=None)[0]
    lin_crank = float(np.linalg.lstsq(s[:, None], cs, rcond=None)[0][0])  # crank turn per metre of jaw travel
    lin_rod = float(np.linalg.lstsq(s[:, None], r, rcond=None)[0][0])
    return dict(
        jaw=jaw_c, rod=rod_c, crank_max=float(cs[-1]), rod_min=float(r.min()), rod_max=float(r.max()),
        jaw_err_mm=float(np.abs(a @ jaw_c - s).max() / MM), rod_err_deg=float(np.abs(a @ rod_c - r).max() / DEG),
        lin_crank=lin_crank, lin_rod=lin_rod,
        lin_crank_err_deg=float(np.abs(lin_crank * s - cs).max() / DEG), lin_rod_err_deg=float(np.abs(lin_rod * s - r).max() / DEG),
    )
