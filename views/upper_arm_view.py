"""Render helper: the upper arm (body, lid, four plates) alone."""
from build123d import Color, Compound

from parts import links

parts = []
for label, solid, color in links.upper_arm_parts():
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
assembly = Compound(children=parts)
assembly.label = "upper_arm"
