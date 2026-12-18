"""Render helper (PROTOTYPE): J3 pads in the elbow housing, with the +Y cheek cut away, the upper arm's two J3 plates
and the J3 motor on each stop: q3 = 180 (folded) and q3 = J3_OPEN."""
from build123d import Box, Color, Compound, Pos, Rot

import params as P
from parts import hard_stops as H
from parts import links as K
import lib.robstride_rs00  # noqa: F401
import lib.robstride_el05  # noqa: F401
from lib.robstride_rs10p import robstride_rs10p

PITCH = 190.0
CUT = True  # False: the whole housing


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


def build(cut=CUT):
    housing = H.elbow_housing_stops(j4=False)
    pads = H._j3_pads()
    if cut:
        away = Pos(0, K.ELBOW_IN + 50, 0) * Box(400, 100, 400)  # everything beyond the cheek's inside face
        housing, pads = housing - away, pads - away
    motor = Pos(0, P.RS10P_STATOR_Y, P.UPPER_ARM_L) * Rot(90, 0, 0) * robstride_rs10p()
    ua = [(label, s) for label, s, _ in K.upper_arm_parts() if label.startswith("upper_arm_plate_j3")] + [("rs10p_j3", motor)]
    out = []
    for k, q in enumerate((H.J3_FOLD, H.J3_OPEN)):
        at = Pos(k * PITCH, 0, 0)
        out.append(_c(at * housing, f"forearm_elbow_housing_q{q:g}", "DarkOrange"))
        out.append(_c(at * pads, f"j3_pads_q{q:g}", "Lime"))  # drawn again in their own colour, on top of the housing they are part of
        place = at * Pos(P.ELBOW_OFFSET, 0, 0) * Rot(0, -q, 0) * Pos(0, 0, -P.UPPER_ARM_L)
        for label, s in ua:
            out.append(_c(place * s, f"{label}_q{q:g}", "DarkSlateGray" if label.startswith("rs10p") else "SteelBlue"))
    asm = Compound(children=out)
    asm.label = "hard_stop_j3"
    return asm


assembly = build()
