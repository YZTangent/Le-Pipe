"""Render helper (PROTOTYPE): the two J6 concepts.
CONCEPT = "a": grub screw in a front stator hole, groove under a flange on the disc. Left: J6 with the screw. Middle:
the disc turned over, groove up. Right: assembled at q6 = +90 with a wedge cut out of disc and ring over the screw.
CONCEPT = "b": plate with two ears on J6's front face, tooth under the ring's +X pad, at q6 = -90, 0, +90."""
from build123d import Color, Compound, Pos, Rot

import params as P
from parts import hard_stops as H
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401
from lib.robstride_el05 import robstride_el05

CONCEPT = "a"
PITCH = 68.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


def build(concept=CONCEPT):
    motor = Pos(0, 0, 0) * robstride_el05()
    out = []
    if concept == "a":
        disc, ring, pin = H.j6a_disc(), H.j6_ring_raised(), H.j6a_pin()
        out += [_c(motor, "el05_j6_bare", "SlateGray"), _c(Pos(0, 0, 0) * pin, "grub_screw_bare", "Red")]
        out.append(_c(Pos(PITCH, 0, 12) * Rot(180, 0, 0) * disc, "grip_j6_disc_turned_over", "Tomato"))
        at, q = Pos(2 * PITCH, 0, 0), 90.0
        window = H._wedge(H.J6_PIN_ANGLE - 35, H.J6_PIN_ANGLE + 35, -5, 40)
        out += [
            _c(at * motor, "el05_j6", "SlateGray"),
            _c(at * pin, "grub_screw", "Red"),
            _c(at * (Rot(0, 0, q) * disc - window), "grip_j6_disc", "Tomato"),
            _c(at * (Rot(0, 0, q) * ring - window), "grip_ring", "Goldenrod"),
        ]
    else:
        disc, ring, plate = H.j6b_disc(), H.j6b_ring(), H.j6b_plate()
        for k, q in enumerate((-90, 0, 90)):
            at = Pos(k * PITCH * 1.45, 0, 0)
            out += [
                _c(at * motor, f"el05_j6_q{q}", "SlateGray"),
                _c(at * plate, f"j6_stop_plate_q{q}", "DeepSkyBlue"),
                _c(at * Rot(0, 0, q) * disc, f"grip_j6_disc_q{q}", "Tomato"),
                _c(at * Rot(0, 0, q) * ring, f"grip_ring_q{q}", "Goldenrod"),
            ]
    asm = Compound(children=out)
    asm.label = f"hard_stop_j6{concept}"
    return asm


assembly = build()
