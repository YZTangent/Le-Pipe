"""Render helper: J1's hard stop. Base sleeve, J1, the thrust spacer and the loose shuttle at q1 = -210, 0, +210; bearing and fork
taken off. The sleeve's fixed block is drawn again in its own colour."""
from build123d import Color, Compound, Pos, Rot

import params as P
from parts import shoulder as S
from parts import links as K
import lib.robstride_rs10p  # noqa: F401
import lib.robstride_el05  # noqa: F401
from lib.robstride_rs00 import robstride_rs00

PITCH = 120.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


sleeve, shuttle, block, spacer, motor, out = S.base_sleeve(), S.j1_shuttle(), S._j1_block(), K.rs00_thrust_spacer(), robstride_rs00(), []
for k, q in enumerate((-210, 0, 210)):
    at = Pos(k * PITCH, 0, 0)
    up = at * Pos(0, 0, P.J1_ROTOR_Z)
    out += [
        _c(at * sleeve, f"base_sleeve_q{q}", "LightSlateGray"),
        _c(up * block, f"fixed_block_q{q}", "OrangeRed"),
        _c(at * Pos(0, 0, P.J1_STATOR_Z) * motor, f"rs00_j1_q{q}", "DimGray"),
        _c(up * Rot(0, 0, q) * spacer, f"j1_spacer_q{q}", "DeepSkyBlue"),
        _c(up * Rot(0, 0, S.j1_shuttle_angle(q)) * shuttle, f"j1_shuttle_q{q}", "Lime"),
    ]
assembly = Compound(children=out)
assembly.label = "joint_stop_j1"
