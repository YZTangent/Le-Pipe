"""Render helper: wrist_j5_bracket alone."""
from build123d import Color, Compound

import lib.robstride_rs00  # noqa: F401  (makes the sandbox ship lib/)
from parts import wrist

b = wrist.j5_bracket()
b.label, b.color = "wrist_j5_bracket", Color("DarkOrange")
assembly = Compound(children=[b])
assembly.label = "wrist_j5_bracket_only"
