"""Render helper: J4's hard stop. Elbow housing, J4 and the thrust spacer at q4 = -90, 0, +90; bearing and roll end taken off."""
from build123d import Color, Compound, Pos, Rot

import params as P
from parts import links as K
import lib.robstride_rs10p  # noqa: F401
import lib.robstride_el05  # noqa: F401
from lib.robstride_rs00 import robstride_rs00

PITCH = 165.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


housing, spacer, motor, out = K._elbow_housing(), K.rs00_thrust_spacer(), robstride_rs00(), []
for k, q in enumerate((-90, 0, 90)):
    at = Pos(k * PITCH, 0, 0)
    out += [
        _c(at * housing, f"forearm_elbow_housing_q{q}", "DarkOrange"),
        _c(at * Pos(0, 0, P.J4_STATOR_Z) * motor, f"rs00_j4_q{q}", "DimGray"),
        _c(at * Pos(0, 0, P.J4_ROTOR_Z) * Rot(0, 0, q) * spacer, f"forearm_roll_spacer_q{q}", "DeepSkyBlue"),
    ]
assembly = Compound(children=out)
assembly.label = "joint_stop_j4"
