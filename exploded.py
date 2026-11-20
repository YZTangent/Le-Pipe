"""Render helper: upper arm with its four side plates pulled outward, J3 motor in place."""
from build123d import Color, Compound, Pos, Rot

import links
import params as P
from lib.robstride_rs10p import robstride_rs10p

parts = []
for label, solid, color in links.upper_arm_parts(explode=40.0):
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
motor = Pos(0, P.RS10P_STATOR_Y, P.UPPER_ARM_L) * Rot(90, 0, 0) * robstride_rs10p()
motor.label, motor.color = "rs10p_j3", Color("DarkSlateGray")
parts.append(motor)

assembly = Rot(0, 90, 0) * Compound(children=parts)  # laid along X so the render frames it
assembly.label = "upper_arm_exploded"
