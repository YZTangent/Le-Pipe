"""Render helper: the forearm with J4 at the elbow, both halves and the J4 motor, in the forearm's frame."""
from build123d import Color, Compound, Pos

import params as P
from lib.robstride_rs00 import robstride_rs00
from parts import links

children = []
for label, solid, color in links.forearm_parts() + links.forearm_roll_parts():
    solid.label, solid.color = label, Color(color)
    children.append(solid)
motor = Pos(0, 0, P.J4_STATOR_Z) * robstride_rs00()
motor.label, motor.color = "rs00_j4", Color("DimGray")
assembly = Compound(children=children + [motor])
assembly.label = "forearm_j4_elbow"
