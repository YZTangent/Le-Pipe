"""Render helper: wrist_j5_bracket alone, for a straight-on view along the J5 axis."""
from build123d import Color, Compound

import wrist

b = wrist.j5_bracket()
b.label, b.color = "wrist_j5_bracket", Color("Silver")
assembly = Compound(children=[b])
assembly.label = "bracket_along_j5"
