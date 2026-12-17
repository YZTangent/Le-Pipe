"""Render helper: J3's hard stops. Elbow housing with its +Y cheek cut away, the upper arm's two J3 plates and the J3 motor on each
stop: q3 = 180 (folded) and q3 = 0 (straight). The pads are drawn again in their own colour."""
from build123d import Box, Color, Compound, Pos, Rot

import params as P
from parts import links as K
import lib.robstride_rs00  # noqa: F401
import lib.robstride_el05  # noqa: F401
from lib.robstride_rs10p import robstride_rs10p

PITCH = 190.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


away = Pos(0, K.ELBOW_IN + 50, 0) * Box(400, 100, 400)
housing, pads = K._elbow_housing() - away, K.j3_pads() - away
motor = Pos(0, P.RS10P_STATOR_Y, P.UPPER_ARM_L) * Rot(90, 0, 0) * robstride_rs10p()
out = []
for k, q in enumerate((K.J3_FOLD, K.J3_OPEN)):
    at = Pos(k * PITCH, 0, 0)
    place = at * Pos(P.ELBOW_OFFSET, 0, 0) * Rot(0, -q, 0) * Pos(0, 0, -P.UPPER_ARM_L)
    out += [_c(at * housing, f"forearm_elbow_housing_q{q:g}", "DarkOrange"), _c(at * pads, f"j3_pads_q{q:g}", "Lime"), _c(place * motor, f"rs10p_j3_q{q:g}", "DarkSlateGray")]
    out += [_c(at * pl, f"{n}_q{q:g}", "SteelBlue") for n, pl in zip(("upper_arm_plate_j3_motor", "upper_arm_plate_j3_pivot"), K.ua_j3_plates(q))]
assembly = Compound(children=out)
assembly.label = "joint_stop_j3"
