"""Render helper: the shoulder with the upper arm on its J2 stop. POSE_Q2 = +90 (sim 180, arm level, forward)."""
from build123d import Color, Compound, Cylinder, Pos, Rot

from parts import links
import params as P
from parts import shoulder
from lib.robstride_rs00 import robstride_rs00
from lib.robstride_rs10p import robstride_rs10p

POSE_Q2 = 90.0


def build(q2: float = POSE_Q2) -> Compound:
    l1 = Pos(0, 0, P.J2_AXIS_Z)
    l2 = l1 * Rot(0, q2, 0)
    parts = []
    groups = ((shoulder.base_parts(), Pos(0, 0, 0)), (shoulder.turret_parts(), l1), (links.upper_arm_parts(), l2))
    for group, loc in groups:
        for label, solid, color in group:
            if "j3" in label:
                continue
            s = loc * solid
            s.label, s.color = label, Color(color)
            parts.append(s)
    m1 = Pos(0, 0, P.J1_STATOR_Z) * robstride_rs00()
    m1.label, m1.color = "rs00_j1", Color("DimGray")
    m2 = l2 * Pos(0, P.RS10P_STATOR_Y, 0) * Rot(90, 0, 0) * robstride_rs10p()
    m2.label, m2.color = "rs10p_j2", Color("DarkSlateGray")
    b608 = l1 * Pos(0, links.PIVOT_IN + 3.5, 0) * Rot(90, 0, 0) * (Cylinder(11.0, 7.0) - Cylinder(4.0, 9.0))
    b608.label, b608.color = "ref_bearing_608", Color("Silver")
    asm = Compound(children=parts + [m1, m2, b608])
    asm.label = "shoulder_on_j2_stop"
    return asm


assembly = build()
