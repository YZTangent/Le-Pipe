"""Render helper (branch explore/plate-inserts): the insert test piece cut through its end row of plate screws."""
from build123d import Box, Color, Compound, Pos

from parts import links
from views.insert_test_view import test_parts

z_cut = links.MOTOR_GAP + links.SCREW_END
parts = []
for label, solid, color in test_parts():
    cut = solid & (Pos(0, 0, z_cut + 100) * Box(300, 300, 200))
    cut.label, cut.color = label + "_cut", Color(color)
    parts.append(cut)
assembly = Compound(children=parts)
assembly.label = "insert_test_section"
