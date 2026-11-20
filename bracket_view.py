"""Render helper: wrist_j5_bracket alone."""
from build123d import Color, Compound

import wrist

b = wrist.j5_bracket()
b.label, b.color = "wrist_j5_bracket", Color("DarkOrange")
assembly = Compound(children=[b])
assembly.label = "wrist_j5_bracket_only"
