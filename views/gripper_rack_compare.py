"""Render helper: side-by-side height comparison (crank-slider vs rack-and-pinion at 52.5 mm)."""
from build123d import Color, Compound, Pos, Rot

from parts import gripper_mech as OLD
from parts import gripper_rack as NEW
import lib.mgn7c_linear_guide  # noqa: F401
from lib.robstride_el05 import robstride_el05

OPENING = 52.5


def _pack(mod, y_off: float, prefix: str) -> Compound:
    motor = Pos(0, y_off, 0) * Rot(0, 0, mod.MOTOR_ANGLE) * robstride_el05()
    motor.label, motor.color = f"{prefix}_el05", Color("DimGray")
    kids = [motor]
    for label, solid, color in mod.parts(OPENING):
        s = Pos(0, y_off, 0) * solid
        s.label, s.color = f"{prefix}_{label}", Color(color)
        kids.append(s)
    grp = Compound(children=kids)
    grp.label = prefix
    return grp


assembly = Compound(children=[_pack(OLD, 45.0, "old_crank"), _pack(NEW, -45.0, "new_rack")])
assembly.label = "gripper_comparison"
