"""Render helper: wrist alone (J5 bracket, J6 carrier, spacer) with the J5 and J6 motors."""
from build123d import Color, Compound, Pos, Rot

import params as P
from parts import wrist
from lib.robstride_el05 import robstride_el05
from lib.robstride_rs00 import robstride_rs00

l5 = Pos(0, 0, P.J4_TO_J5)
parts = []
for group, loc in ((wrist.j5_bracket_parts(), Pos(0, 0, 0)), (wrist.j6_carrier_parts(), l5)):
    for label, solid, color in group:
        s = loc * solid
        s.label, s.color = label, Color(color)
        parts.append(s)
m5 = Pos(0, P.J5_STATOR_Y, P.J4_TO_J5) * Rot(90, 0, 0) * robstride_rs00()
m5.label, m5.color = "rs00_j5", Color("DimGray")
m6 = l5 * Pos(0, 0, P.J6_FACE_Z) * robstride_el05()
m6.label, m6.color = "el05_j6", Color("SlateGray")
assembly = Compound(children=parts + [m5, m6])
assembly.label = "wrist"
