"""Render helper: J5's hard stops. The two J5 plates, J5, the J6 carrier (its +Y leg cut away) and J6 at q5 = -120, 0, +120.
The tabs are drawn again in their own colour."""
from build123d import Box, Color, Compound, Pos, Rot

import params as P
from parts import wrist as W
import lib.robstride_rs10p  # noqa: F401
from lib.robstride_el05 import robstride_el05
from lib.robstride_rs00 import robstride_rs00

PITCH = 200.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


away = Pos(0, W.CA_Y_POS - 1.0 + 50, 0) * Box(400, 100, 400)
carrier, tabs, bracket = W.j6_carrier() - away, W._j5_tabs() - away, W.j5_plates_at(0.0)
j5, j6, out = P.j5_motor_at() * robstride_rs00(), Pos(0, 0, P.J6_FACE_Z) * robstride_el05(), []
for k, q in enumerate((-W.J5_HALF_RANGE, 0, W.J5_HALF_RANGE)):
    at = Pos(k * PITCH, 0, 0)
    turn = at * Pos(0, 0, P.J4_TO_J5) * Rot(0, q, 0)
    out += [
        _c(at * Pos(0, 0, P.J4_TO_J5) * bracket, f"wrist_j5_plates_q{q:g}", "DarkOrange"), _c(at * j5, f"rs00_j5_q{q:g}", "DimGray"),
        _c(turn * carrier, f"wrist_j6_carrier_q{q:g}", "Goldenrod"), _c(turn * tabs, f"j5_tabs_q{q:g}", "Lime"), _c(turn * j6, f"el05_j6_q{q:g}", "SlateGray"),
    ]
assembly = Compound(children=out)
assembly.label = "joint_stop_j5"
