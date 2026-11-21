"""Render helper: the sliding dovetails. J2 end of the upper arm body with its two plates drawn
40 mm off along the link, and a third copy of the motor plate laid beside it, groove side up."""
from build123d import Box, Color, Compound, Pos, Rot

from parts import links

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
assembly = Compound(children=parts)
assembly.label = "dovetail_upper_arm_j2"
