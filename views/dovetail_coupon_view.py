"""Render helper (prototype, branch explore/s-curve-proto): the four dovetail test prints of export/export_dovetail_coupons.py.
Front row: the full pair, plate piece drawn 25 mm off along the slide. Back row: the short pair, likewise."""
from build123d import Color, Compound, Pos

from export import export_dovetail_coupons as C

parts = []
for row, size in enumerate(("full", "short")):
    for name, color, off in ((f"body_{size}", "LightSteelBlue", 0.0), (f"plate_{size}", "Goldenrod", -25.0)):
        piece = Pos(row * 70, 0, off) * C.cuts[name][0]
        piece.label, piece.color = f"dovetail_test_{name}", Color(color)
        parts.append(piece)
assembly = Compound(children=parts)
assembly.label = "dovetail_test_prints"
