"""Render helper (branch explore/s-curve-proto): every printed part this branch changed, in a row, each as drawn (the
link along Z) and centred on its place. Left to right: link body (lid off; one print for the upper arm and forearm),
upper-arm motor plate, upper-arm pivot plate, forearm roll end, the two J5 plates (one J5 bracket until 2026-12-19). S-flanked dovetail on all, the
one-arc outline on the two plates, the support-free inside in the body."""
from build123d import Color, Compound, Pos

from parts import links, wrist

ua = {label: (solid, color) for label, solid, color in links.upper_arm_parts()}
fr = {label: (solid, color) for label, solid, color in links.forearm_roll_parts()}
w4 = {label: (solid, color) for label, solid, color in wrist.j5_plate_parts()}
ROW = [
    ("link_body", ua["upper_arm_body"]),
    ("upper_arm_plate_motor", ua["upper_arm_plate_j2_motor"]),
    ("upper_arm_plate_pivot", ua["upper_arm_plate_j2_pivot"]),
    ("forearm_roll_end_j4", fr["forearm_roll_end_j4"]),
    ("wrist_j5_plate_motor", w4["wrist_j5_plate_motor"]),
    ("wrist_j5_plate_pivot", w4["wrist_j5_plate_pivot"]),
]
PITCH = 95.0
parts = []
for k, (name, (solid, color)) in enumerate(ROW):
    c = solid.bounding_box().center()
    piece = Pos(k * PITCH - c.X, -c.Y, -c.Z) * solid
    piece.label, piece.color = name, Color(color)
    parts.append(piece)
assembly = Compound(children=parts)
assembly.label = "s_curve_branch_parts"
