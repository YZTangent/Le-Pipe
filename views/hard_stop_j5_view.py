"""Render helper (PROTOTYPE): J5 ribs under the J6 carrier's bridge. The carrier's +Y leg is cut away; J5 bracket,
J5 and J6 at q5 = -90, 0, +90."""
from build123d import Box, Color, Compound, Pos, Rot

import params as P
from parts import hard_stops as H
from parts import wrist as W
import lib.robstride_rs10p  # noqa: F401
from lib.robstride_el05 import robstride_el05
from lib.robstride_rs00 import robstride_rs00

PITCH = 200.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


def build():
    away = Pos(0, W.CA_Y_POS - 1.0 + 50, 0) * Box(400, 100, 400)  # the +Y leg, and 1 mm more, cut away  # the +Y leg, and 1 mm more, cut away
    whole = H.j6_carrier_stops()
    carrier = whole - away
    ribs = H._j5_blocks() - away  # the stop blocks again, in their own colour, on top of the carrier they are part of
    bracket = W.j5_bracket()
    j5, j6 = P.j5_motor_at() * robstride_rs00(), Pos(0, 0, P.J6_FACE_Z) * robstride_el05()
    out = []
    for k, q in enumerate((-H.J5_HALF_RANGE, 0, H.J5_HALF_RANGE)):
        at = Pos(k * PITCH, 0, 0)
        turn = at * Pos(0, 0, P.J4_TO_J5) * Rot(0, q, 0)
        out += [
            _c(at * bracket, f"wrist_j5_bracket_q{q:g}", "DarkOrange"),
            _c(at * j5, f"rs00_j5_q{q:g}", "DimGray"),
            _c(turn * carrier, f"wrist_j6_carrier_q{q:g}", "Goldenrod"),
            _c(turn * ribs, f"j5_ribs_q{q:g}", "Lime"),
            _c(turn * j6, f"el05_j6_q{q:g}", "SlateGray"),
        ]
    asm = Compound(children=out)
    asm.label = "hard_stop_j5"
    return asm


assembly = build()
