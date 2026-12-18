"""Render helper (branch explore/s-curve-proto): the link body's inside as it prints, lid side up (the picture's up).
Three pieces of the upper arm's body, cut across the link and looked at along it: left, the seat cut through a row
of nuts (z 41 .. 48.5); middle, the seat from between the nut rows to its end (z 61 .. 81); right, between the seats
(z 81 .. 106). Shows the nut pockets' gables, the lid bosses and the cavity's lid-side corners."""
from build123d import Box, Color, Compound, Pos, Rot

from parts import links

body = {label: solid for label, solid, _ in links.upper_arm_parts()}["upper_arm_body"]
TURN = Rot(0, 0, 90)  # +X (lid side) to the picture's up in a view along Z
parts = []
for k, (name, za, zb) in enumerate((("nut_row", 41.0, 48.5), ("seat", 61.0, 81.0), ("between_seats", 81.0, 106.0))):
    piece = Pos(k * 70, 0, -zb) * TURN * (body & (Pos(0, 0, (za + zb) / 2) * Box(100, 100, zb - za)))
    piece.label, piece.color = f"body_{name}", Color("LightSteelBlue")
    parts.append(piece)
assembly = Compound(children=parts)
assembly.label = "body_overhangs"
