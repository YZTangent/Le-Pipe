"""Render helper: exploded view of the base, turret and J2 coupling."""
from build123d import Color, Compound, Cylinder, Pos, Rot

from parts import links
import params as P
from parts import shoulder
from lib.robstride_rs00 import robstride_rs00
from lib.robstride_rs10p import robstride_rs10p

l2 = Pos(0, 0, P.J2_AXIS_Z)
offsets = {
    "base_sleeve": Pos(0, 0, 0),
    "as3552_j1_lower": Pos(0, 0, 12),
    "axk3552_j1": Pos(0, 0, 22),
    "j1_spacer": Pos(0, 0, 32),
    "as3552_j1_upper": Pos(0, 0, 44),
    "turret_fork": Pos(0, 0, 60),
    "j2_spacer": Pos(0, -62, 130),
    "upper_arm_sleeve_j2": Pos(0, -20, 60),  # inside the fork: it goes into the 608 from inside
}
arm_up = Pos(0, 0, 130)
parts = []
groups = ((shoulder.base_parts(), Pos(0, 0, 0)), (shoulder.turret_parts(), l2), (links.upper_arm_parts(), l2))
for group, loc in groups:
    for label, solid, color in group:
        if "j3" in label:
            continue
        s = offsets.get(label, arm_up) * loc * solid
        s.label, s.color = label, Color(color)
        parts.append(s)
m1 = Pos(0, 0, -75) * Pos(0, 0, P.J1_STATOR_Z) * robstride_rs00()
m1.label, m1.color = "rs00_j1", Color("DimGray")
m2 = arm_up * l2 * Pos(0, P.RS10P_STATOR_Y, 0) * Rot(90, 0, 0) * robstride_rs10p()
m2.label, m2.color = "rs10p_j2", Color("DarkSlateGray")
b608 = Pos(0, -8, 60) * l2 * Pos(0, links.PIVOT_IN + 3.5, 0) * Rot(90, 0, 0) * (Cylinder(11.0, 7.0) - Cylinder(4.0, 9.0))
b608.label, b608.color = "ref_bearing_608", Color("Silver")  # drawn inside the fork, between the sleeve and the wall: it is pressed in from inside
assembly = Compound(children=parts + [m1, m2, b608])
assembly.label = "shoulder_exploded"
