"""Render helper: the two J5 plates alone, as they stand on the forearm body (one wrist_j5_bracket until 2026-12-19)."""
from build123d import Color, Compound

import lib.robstride_rs00  # noqa: F401  (makes the sandbox ship lib/)
from parts import wrist

parts = []
for label, solid, color in wrist.j5_plate_parts():
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
assembly = Compound(children=parts)
assembly.label = "wrist_j5_plates_only"
