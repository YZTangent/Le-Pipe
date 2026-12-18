"""Render helper (prototype, branch explore/s-curve-proto): the upper arm's motor plate with four outlines between lobe
and tongue, outside face up. Left to right: straight taper + R15 fillet (main), one arc ending at the body's end
(R70.6), R35 arc, spline."""
from build123d import Color, Compound, Pos, Rot

from parts import links

NECKS = [("taper", "taper"), ("arc", "arc"), ("r35", 35.0), ("spline", "spline")]
PITCH = 80.0

parts = []
for k, (name, neck) in enumerate(NECKS):
    links.PLATE_NECK = neck
    plate = {label: solid for label, solid, _ in links.upper_arm_parts()}["upper_arm_plate_j2_motor"]
    plate = Pos(k * PITCH, 0, 0) * Rot(-90, 0, 0) * plate  # outside face to +Z, tongue to +Y
    plate.label, plate.color = f"motor_plate_{name}", Color("DarkOrange")
    parts.append(plate)
links.PLATE_NECK = "arc"
assembly = Compound(children=parts)
assembly.label = "s_curve_plate_outlines"
