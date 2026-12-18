"""Render helper (prototype, branch explore/s-curve-proto): views/dovetail_view.py's scene (J2 end of the upper arm, plates
drawn 40 mm off, one motor plate groove side up) with the n = 2.2 S flank and the one-arc plate outline."""
from build123d import Box, Color, Compound, Pos, Rot

from parts import links

links.DT_FLANK, links.PLATE_NECK = 2.2, "arc"
ua = {label: (solid, color) for label, solid, color in links.upper_arm_parts(explode=40.0)}
body = ua["upper_arm_body"][0] & (Pos(0, 0, 65) * Box(100, 100, 70))  # first 70 mm of the body
body.label, body.color = "upper_arm_body_j2_end", Color(ua["upper_arm_body"][1])
parts = [body]
for label in ("upper_arm_plate_j2_motor", "upper_arm_plate_j2_pivot"):
    solid, color = ua[label]
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
seated = {label: solid for label, solid, _ in links.upper_arm_parts()}["upper_arm_plate_j2_motor"]
loose = Pos(110, 0, 0) * Rot(0, 0, -90) * seated  # turned so its seat face (and groove) points to +X
loose.label, loose.color = "motor_plate_groove_side", Color("DarkOrange")
parts.append(loose)
links.DT_FLANK, links.PLATE_NECK = 2.2, "arc"
assembly = Compound(children=parts)
assembly.label = "s_curve_upper_arm_j2"
