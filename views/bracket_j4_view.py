"""Render helper: wrist_j5_bracket + wrist_j4_spacer on the J4 motor."""
from build123d import Color, Compound, Pos

from parts import wrist
from lib.robstride_rs00 import robstride_rs00

parts = []
for label, solid, color in wrist.j5_bracket_parts():
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
m4 = Pos(0, 0, -1.0) * robstride_rs00()  # rotor face at z = 0
m4.label, m4.color = "rs00_j4", Color("DimGray")
assembly = Compound(children=parts + [m4])
assembly.label = "bracket_on_j4"
