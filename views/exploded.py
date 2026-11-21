"""Render helper: upper arm with its four side plates slid off their dovetails along the link,
each pair with its motor between them."""
from build123d import Color, Compound, Pos, Rot

from parts import links
import params as P
from lib.robstride_rs10p import robstride_rs10p

parts = []
OFF = 60.0
for label, solid, color in links.upper_arm_parts(explode=OFF):
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
for name, z in (("rs10p_j2", -OFF), ("rs10p_j3", P.UPPER_ARM_L + OFF)):
    motor = Pos(0, P.RS10P_STATOR_Y, z) * Rot(90, 0, 0) * robstride_rs10p()
    motor.label, motor.color = name, Color("DarkSlateGray")
    parts.append(motor)

assembly = Rot(0, 90, 0) * Compound(children=parts)  # laid along X so the render frames it
assembly.label = "upper_arm_exploded"
