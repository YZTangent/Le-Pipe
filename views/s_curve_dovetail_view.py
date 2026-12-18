"""Render helper (prototype, branch explore/s-curve-proto): the dovetail's flank, four ways, in section. Left to right:
straight (main), half-cosine S, S with n = 2.2, S with n = 3. Each is a 10 mm slice through the upper arm's J2 seat on
the +Y side: body wall below, pivot plate above. Looked at along the link (top view)."""
from build123d import Box, Color, Compound, Pos

from parts import links

FLANKS = [("straight", None), ("cos", "cos"), ("n2p2", 2.2), ("n3", 3.0)]
PITCH = 40.0
z_mid = links.MOTOR_GAP + links.SEAT_L / 2
window = Pos(0, 27.5, z_mid) * Box(34, 20, 10)  # x +/-17, y 17.5..37.5: wall, socket, pin, plate

parts = []
for k, (name, flank) in enumerate(FLANKS):
    links.DT_FLANK = flank
    ua = {label: (solid, color) for label, solid, color in links.upper_arm_parts()}
    for label in ("upper_arm_body", "upper_arm_plate_j2_pivot"):
        solid, color = ua[label]
        piece = Pos(k * PITCH, 0, 0) * (solid & window)
        piece.label, piece.color = f"{label}_{name}", Color(color)
        parts.append(piece)
links.DT_FLANK = 2.2
assembly = Compound(children=parts)
assembly.label = "s_curve_dovetail_sections"
