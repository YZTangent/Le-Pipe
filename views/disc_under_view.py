"""Render helper: grip_j6_disc turned upside down, to show the face that sits on the J6 output."""
from build123d import Color, Compound, Rot

from parts import gripper

d = Rot(180, 0, 0) * gripper.j6_disc()
d.label, d.color = "grip_j6_disc_underside_up", Color("Tomato")
assembly = Compound(children=[d])
assembly.label = "disc_underside"
