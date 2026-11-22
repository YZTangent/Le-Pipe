"""Render helper: the J1 stack alone: base sleeve, J1 motor, thrust bearing, spacer and turret fork."""
from build123d import Color, Compound, Pos

import params as P
from parts import shoulder
from lib.robstride_rs00 import robstride_rs00


def build(offsets=None, motor_drop=0.0):
    offsets = offsets or {}
    parts = []
    for group, loc in ((shoulder.base_parts(), Pos(0, 0, 0)), (shoulder.turret_parts(), Pos(0, 0, P.J2_AXIS_Z))):
        for label, solid, color in group:
            if label == "j2_spacer":
                continue
            s = Pos(0, 0, offsets.get(label, 0.0)) * loc * solid
            s.label, s.color = label, Color(color)
            parts.append(s)
    m1 = Pos(0, 0, P.J1_STATOR_Z - motor_drop) * robstride_rs00()
    m1.label, m1.color = "rs00_j1", Color("DimGray")
    asm = Compound(children=parts + [m1])
    asm.label = "j1_stack"
    return asm


assembly = build()
