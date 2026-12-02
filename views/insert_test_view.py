"""Render helper (branch explore/plate-inserts): the heat-set insert test piece, one end of the upper-arm body with the
tongue of a pivot plate seated on it. export/export_insert_test.py writes the same two parts as STLs."""
from build123d import Box, Color, Compound, Pos

from parts import links

BODY_LEN = links.SEAT_L + links.BEVEL + 2.0  # the seat, the fade of the rounded edges, 2 mm of the plain section
NECK_LEN = 10.0  # of the plate's neck, below its tongue: something to hold


def test_parts():
    """[(label, solid, colour)] in the upper arm's frame: body end z = MOTOR_GAP .. + BODY_LEN, plate from NECK_LEN below it to the tongue's end."""
    ua = {label: solid for label, solid, _ in links.upper_arm_parts()}
    z0 = links.MOTOR_GAP
    body = ua["upper_arm_body"] & (Pos(0, 0, z0 + BODY_LEN / 2) * Box(200, 200, BODY_LEN))
    z_lo, z_hi = z0 - NECK_LEN, z0 + links.SEAT_L + 1.0
    plate = ua["upper_arm_plate_j2_pivot"] & (Pos(0, 0, (z_lo + z_hi) / 2) * Box(200, 200, z_hi - z_lo))
    return [("test_insert_body_end", body, "LightSteelBlue"), ("test_insert_plate", plate, "Goldenrod")]


parts = []
for label, solid, color in test_parts():
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
assembly = Compound(children=parts)
assembly.label = "insert_test_piece"
