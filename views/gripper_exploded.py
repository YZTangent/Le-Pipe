"""Render helper: blowup of J6 motor, face plate, rear plate, gripper motor."""
from build123d import Color, Compound, Pos, Rot

from parts import gripper
import params as P
from lib.robstride_el05 import robstride_el05

GAP = 24.0
m6 = Rot(0, 0, gripper.DISC_CLOCK) * robstride_el05()  # J6: rotor face at z = 0; turned by the disc's clock so its pins and holes sit under the disc's (the model does not turn its rotor)
m6.label, m6.color = "el05_j6", Color("SlateGray")
parts = [m6]
lift = {"grip_j6_disc": 1.0, "grip_ring": 2.0}
for label, solid, color in gripper.j6_parts():
    s = Pos(0, 0, GAP * lift[label]) * solid
    s.label, s.color = label, Color(color)
    parts.append(s)
mg = Pos(0, 0, P.GRIP_FACE_Z + 3.0 * GAP) * Rot(0, 0, P.GRIP_MOTOR_CLOCK) * robstride_el05()
mg.label, mg.color = "el05_grip", Color("DimGray")
parts.append(mg)
assembly = Compound(children=parts)
assembly.label = "j6_to_gripper_exploded"
