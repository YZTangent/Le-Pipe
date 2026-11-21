"""Render helper: upper arm body + lid only (no plates), to show its two end faces."""
from build123d import Color, Compound

import links

parts = []
for label, solid, color in links.upper_arm_parts():
    if "plate" in label:
        continue
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
assembly = Compound(children=parts)
assembly.label = "upper_arm_body_only"
