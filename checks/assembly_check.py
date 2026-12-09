"""Assembly-path check: can each wrist part actually travel to its seat? Writes assembly_check.txt."""
import os

from build123d import Pos, Rot

import params as P
from parts import wrist
from lib.robstride_rs00 import robstride_rs00

out = []


def ov(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


bracket = wrist.j5_bracket()
motor = P.j5_motor_at() * robstride_rs00()
mb = motor.bounding_box()
out.append(f"J5 motor Y extent {mb.min.Y:.2f} .. {mb.max.Y:.2f}; bracket inner faces {wrist.Y_NEG - 0:.2f} .. {wrist.Y_POS:.2f}")
out.append("-- J5 motor lowered along Z into wrist_j5_bracket (dz = height above seat)")
for dz in (0, 2, 5, 10, 20, 30, 40, 50, 60):
    v = ov(bracket, Pos(0, 0, dz) * motor)
    out.append(f"dz={dz:5.1f}  overlap={v:8.2f} mm3")

l5i = Pos(0, 0, -P.J4_TO_J5)
fixed = [("bracket", l5i * bracket), ("motor", l5i * motor), ("spacer", wrist.j5_spacer())]
carrier = wrist.j6_carrier()
out.append("-- wrist_j6_carrier lowered along Z over bracket + motor + spacer")
for dz in (0, 2, 5, 10, 20, 30, 40, 50, 60):
    row = "  ".join(f"{n}={ov(s, Pos(0, 0, dz) * carrier):8.2f}" for n, s in fixed)
    out.append(f"dz={dz:5.1f}  {row}")

sleeve = wrist.j5_pivot_sleeve()  # pressed into the carrier's 608 from inside before the carrier goes on: it travels with it
out.append("-- the pivot sleeve, in the carrier's 608, lowered with it past bracket + motor (its collar fills the gap to the +Y wall: 0 wanted)")
for dz in (0, 2, 5, 10, 20, 30, 40, 50, 60):
    row = "  ".join(f"{n}={ov(s, Pos(0, 0, dz) * sleeve):8.2f}" for n, s in fixed[:2])
    out.append(f"dz={dz:5.1f}  {row}")

path = "checks/assembly_check.txt"
open(path, "w").write("\n".join(out) + "\n")
