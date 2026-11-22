"""Render helper: J4 end of the forearm (body, lid, rear joint, front piece), J4 motor, wrist bracket + spacer."""
from build123d import Color, Compound, Pos

from parts import links
import params as P
from parts import wrist
from lib.robstride_rs00 import robstride_rs00

parts = []
for label, solid, color in links.forearm_parts():
    if "plate_j3" in label:
        continue
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
for label, solid, color in wrist.j5_bracket_parts():
    s = Pos(0, 0, P.J4_ROTOR_Z) * solid
    s.label, s.color = label, Color("Peru" if "spacer" in label else "Tomato")
    parts.append(s)
motor = Pos(0, 0, P.J4_STATOR_Z) * robstride_rs00()
motor.label, motor.color = "rs00_j4", Color("DimGray")
parts.append(motor)
assembly = Compound(children=parts)
assembly.label = "j4_end"
