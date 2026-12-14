"""Render helper: exploded blowup of the wrist assembly."""
from build123d import Color, Compound, Cylinder, Pos, Rot

import params as P
from parts import wrist
from lib.robstride_el05 import robstride_el05
from lib.robstride_rs00 import robstride_rs00

l5 = Pos(0, 0, P.J4_TO_J5)

offsets = {
    "wrist_j5_bracket": Pos(0, 0, -45),
    "wrist_j5_rest_ring": Pos(0, 0, 0),  # stays on the J5 motor's barrel
    "wrist_j6_carrier": Pos(0, 0, 52),
    "wrist_j5_spacer": Pos(0, -35, 0),
    "wrist_j5_pivot_sleeve": Pos(0, -28, 52),  # with the lifted carrier, inside its +Y leg: it goes into the 608 from inside
}

parts = []
for group, loc in ((wrist.j5_bracket_parts(), Pos(0, 0, 0)), (wrist.j6_carrier_parts(), l5)):
    for label, solid, color in group:
        s = offsets[label] * loc * solid
        s.label, s.color = label, Color(color)
        parts.append(s)

m5 = P.j5_motor_at() * robstride_rs00()
m5.label, m5.color = "rs00_j5", Color("DimGray")

b608 = Pos(0, wrist.CA_Y_POS + 3.5 - 12, P.J4_TO_J5 + 52) * Rot(90, 0, 0) * (Cylinder(11.0, 7.0) - Cylinder(4.0, 9.0))
b608.label, b608.color = "ref_bearing_608", Color("Silver")  # with the lifted carrier, between the sleeve and the leg it is pressed into from inside

m6 = l5 * Pos(0, 0, P.J6_FACE_Z + 72) * robstride_el05()
m6.label, m6.color = "el05_j6", Color("SlateGray")

assembly = Compound(children=parts + [m5, b608, m6])
assembly.label = "wrist_exploded"
