"""Render helper: the forearm with J4 at the elbow: fixed half, turning half, the J5 bracket on its
upper end, and the J4 and J5 motors, in the forearm's frame."""
from build123d import Color, Compound, Pos

import params as P
from lib.robstride_rs00 import robstride_rs00
from parts import links, wrist

children = []
at_wrist = Pos(0, 0, P.WRIST_BASE_Z)
for label, solid, color in links.forearm_parts() + links.forearm_roll_parts() + [(n, at_wrist * s, c) for n, s, c in wrist.j5_bracket_parts()]:
    solid.label, solid.color = label, Color(color)
    children.append(solid)
motor = Pos(0, 0, P.J4_STATOR_Z) * robstride_rs00()
motor.label, motor.color = "rs00_j4", Color("DimGray")
motor_j5 = at_wrist * P.j5_motor_at() * robstride_rs00()
motor_j5.label, motor_j5.color = "rs00_j5", Color("DimGray")
motors = [motor, motor_j5]
assembly = Compound(children=children + motors)
assembly.label = "forearm_j4_elbow"
