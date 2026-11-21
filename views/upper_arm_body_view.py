"""Render helper: upper arm body + lid only (no plates, no sleeves), to show its two end faces."""
from build123d import Color, Compound

from parts import links

parts = []
for label, solid, color in links.upper_arm_parts():
    if "body" not in label and "lid" not in label:
        continue
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
assembly = Compound(children=parts)
assembly.label = "upper_arm_body_only"
