"""Render helper: the elbow only. The upper arm's J3 end (its two J3 plates and the J3 motor), the elbow housing, the J4
motor, the thrust spacer and the turning body's J4 end piece, in the forearm's frame at q3 = 90 (the home pose's elbow)."""
from build123d import Color, Compound, Pos, Rot

import params as P
from lib.robstride_rs00 import robstride_rs00
from lib.robstride_rs10p import robstride_rs10p
from parts import links

Q3 = 90.0
ua_at = Pos(P.ELBOW_OFFSET, 0, 0) * Rot(0, -Q3, 0) * Pos(0, 0, -P.UPPER_ARM_L)  # as links.ua_j3_plates

children = []
for label, solid, color in links.upper_arm_parts():
    if label.startswith("upper_arm_plate_j3"):
        children.append((label, ua_at * solid, color))
for label, solid, color in links.forearm_parts() + links.forearm_roll_parts():
    if label not in ("forearm_body", "forearm_lid"):
        children.append((label, solid, color))
j3 = ua_at * Pos(0, P.RS10P_STATOR_Y, P.UPPER_ARM_L) * Rot(90, 0, 0) * robstride_rs10p()
children.append(("rs10p_j3", j3, "DimGray"))
children.append(("rs00_j4", Pos(0, 0, P.J4_STATOR_Z) * robstride_rs00(), "DimGray"))

parts = []
for label, solid, color in children:
    solid.label, solid.color = label, Color(color)
    parts.append(solid)
assembly = Compound(children=parts)
assembly.label = "elbow_j3_j4"
