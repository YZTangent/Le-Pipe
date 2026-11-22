"""Render helper: J4 end of the forearm (body, lid, J4 joint piece) with the J4 motor."""
from build123d import Color, Compound, Pos

from parts import links
import params as P
from lib.robstride_rs00 import robstride_rs00

parts = []
for label, solid, color in links.forearm_parts():
    if "plate_j3" in label:
        continue
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
motor = Pos(0, 0, P.J4_STATOR_Z) * robstride_rs00()
motor.label, motor.color = "rs00_j4", Color("DimGray")
parts.append(motor)
assembly = Compound(children=parts)
assembly.label = "forearm_j4_end"
