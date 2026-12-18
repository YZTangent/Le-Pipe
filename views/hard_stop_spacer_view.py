"""Render helper (PROTOTYPE): J4 and J1 stops on the thrust spacer, seen with the bearing and the part above taken off.
ROW = "j4": the elbow housing, J4 and the spacer at q4 = -90, 0, +90.
ROW = "j1": the base sleeve, J1, the spacer and the loose shuttle at q1 = -210, 0, +210."""
from build123d import Color, Compound, Pos, Rot

import params as P
from parts import hard_stops as H
import lib.robstride_rs10p  # noqa: F401
import lib.robstride_el05  # noqa: F401
from lib.robstride_rs00 import robstride_rs00

ROW = "j4"
PITCH = 165.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


def build(row=ROW):
    spacer, motor, out = H.thrust_spacer_dog(), robstride_rs00(), []
    if row == "j4":
        housing = H.elbow_housing_stops(j3=False)
        for k, q in enumerate((-90, 0, 90)):
            at = Pos(k * PITCH, 0, 0)
            out += [
                _c(at * housing, f"forearm_elbow_housing_q{q}", "DarkOrange"),
                _c(at * Pos(0, 0, P.J4_STATOR_Z) * motor, f"rs00_j4_q{q}", "DimGray"),
                _c(at * Pos(0, 0, P.J4_ROTOR_Z) * Rot(0, 0, q) * spacer, f"spacer_q{q}", "DeepSkyBlue"),
            ]
    else:
        sleeve, shuttle = H.j1_base_sleeve(), H.j1_shuttle()
        block = H.j1_block()  # the sleeve's fixed block again, in its own colour
        for k, q in enumerate((-210, 0, 210)):
            at = Pos(k * PITCH, 0, 0)
            out += [
                _c(at * sleeve, f"base_sleeve_q{q}", "LightSlateGray"),
                _c(at * Pos(0, 0, P.J1_ROTOR_Z) * block, f"fixed_block_q{q}", "OrangeRed"),
                _c(at * Pos(0, 0, P.J1_STATOR_Z) * motor, f"rs00_j1_q{q}", "DimGray"),
                _c(at * Pos(0, 0, P.J1_ROTOR_Z) * Rot(0, 0, q) * spacer, f"spacer_q{q}", "DeepSkyBlue"),
                _c(at * Pos(0, 0, P.J1_ROTOR_Z) * Rot(0, 0, H.j1_shuttle_angle(q)) * shuttle, f"shuttle_q{q}", "Lime"),
            ]
    asm = Compound(children=out)
    asm.label = f"hard_stop_{row}"
    return asm


assembly = build()
