"""Render helper: the three different rotor spacers side by side, rotor side up (as printed): J1 = J4, J2 = J3, J5."""
from build123d import Color, Compound, Pos, Rot

from parts import links, wrist
import lib.robstride_rs00  # noqa: F401  (makes the sandbox ship lib/)
import lib.robstride_rs10p  # noqa: F401

PITCH = 45.0
# (label, solid, turn that brings its rotor side to +Z): as export/export_arm.py and export/export_wrist.py
ROW = (
    ("rs00_thrust_spacer", links.rs00_thrust_spacer(), Rot(180, 0, 0)),  # J1 and J4
    ("rs10p_spacer", links.rs10p_spacer(), Rot(90, 0, 0)),  # J2 and J3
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
