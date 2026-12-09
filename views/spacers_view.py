"""Render helper: the five rotor spacers side by side, rotor side up (as printed): J1, J2, J3, J4, J5."""
from build123d import Color, Compound, Pos, Rot

from parts import links, shoulder, wrist
import lib.robstride_rs00  # noqa: F401  (makes the sandbox ship lib/)
import lib.robstride_rs10p  # noqa: F401

PITCH = 45.0
j3 = next(s for n, s, _ in links.forearm_parts() if n == "forearm_j3_spacer")
j4 = next(s for n, s, _ in links.forearm_roll_parts() if n == "forearm_roll_spacer")
# (label, solid, turn that brings its rotor side to +Z): as export/export_arm.py and export/export_wrist.py
ROW = (
    ("j1_spacer", shoulder.j1_spacer(), Rot(180, 0, 0)),
    ("j2_spacer", shoulder.j2_spacer(), Rot(90, 0, 0)),
    ("forearm_j3_spacer", j3, Rot(90, 0, 0)),
    ("forearm_roll_spacer", j4, Rot(180, 0, 0)),
    ("wrist_j5_spacer", wrist.j5_spacer(), Rot(90, 0, 0)),
)
parts = []
for k, (label, solid, turn) in enumerate(ROW):
    s = turn * solid
    bb = s.bounding_box()
    s = Pos(k * PITCH - (bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s
    s.label, s.color = label, Color("Peru")
    parts.append(s)
assembly = Compound(children=parts)
assembly.label = "rotor_spacers"
