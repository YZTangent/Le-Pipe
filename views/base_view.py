"""Render helper: base cup alone with the J1 motor."""
from build123d import Color, Compound, Pos

import params as P
from parts import shoulder
from lib.robstride_rs00 import robstride_rs00

parts = []
for label, solid, color in shoulder.base_parts():
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
m1 = Pos(0, 0, P.J1_STATOR_Z) * robstride_rs00()
m1.label, m1.color = "rs00_j1", Color("DimGray")
assembly = Compound(children=parts + [m1])
assembly.label = "base"
