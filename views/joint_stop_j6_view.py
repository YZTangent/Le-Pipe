"""Render helper: J6's hard stop. Back left: J6, its set screw, the shuttle against the screw as at q6 = +180 (disc off).
Middle: the disc turned over, the shuttle at the end of its pocket. Front: the shuttle alone, four times its size. Right: assembled."""
from build123d import Color, Compound, Pos, Rot, scale

from parts import gripper as G
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401
from lib.robstride_el05 import robstride_el05

PITCH = 68.0


def _c(s, label, color):
    s.label, s.color = label, Color(color)
    return s


motor, disc, ring, screw, shuttle, q = robstride_el05(), G.j6_disc(), G.ring(), G.j6_stop_screw(), G.j6_shuttle(), 180.0
a, at, flip = G.j6_shuttle_angle(q), Pos(2 * PITCH, 0, 0), Pos(PITCH, 0, 13) * Rot(180, 0, 0)
out = [
    _c(Pos(0, 0, 0) * motor, "el05_j6_bare", "SlateGray"), _c(Pos(0, 0, 0) * screw, "j6_stop_screw_bare", "Red"), _c(Rot(0, 0, a) * shuttle, "j6_shuttle_on_screw", "Lime"),
    _c(flip * disc, "grip_j6_disc_turned_over", "Tomato"), _c(flip * Rot(0, 0, G.STOP_POCKET_AT - G.SHUTTLE_PLAY) * shuttle, "j6_shuttle_in_pocket", "Lime"),
    _c(Pos(PITCH, -55, 0) * scale(Pos(-20.2, 0, 0) * shuttle, 4), "j6_shuttle_x4", "Lime"),
    _c(at * motor, "el05_j6", "SlateGray"), _c(at * screw, "j6_stop_screw", "Red"), _c(at * Rot(0, 0, a) * shuttle, "j6_shuttle", "Lime"),
    _c(at * Rot(0, 0, q) * disc, "grip_j6_disc", "Tomato"), _c(at * Rot(0, 0, q) * ring, "grip_ring", "Goldenrod"),
]
assembly = Compound(children=out)
assembly.label = "joint_stop_j6"
