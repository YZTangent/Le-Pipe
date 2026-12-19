"""Assembly-path check: can each wrist part actually travel to its seat? Writes assembly_check.txt."""
import os
import sys

from build123d import Pos, Rot, Vector

import params as P
from parts import wrist
from lib.robstride_rs00 import robstride_rs00

out = []


def ov(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


# Two J5 plates since 2026-12-19 (one bracket before, the motor lowered into it along Z: those rows are gone). Each plate cups
# an end of the motor, so the motor cannot be lowered between plates that are already on the body: a plate comes onto its end
# along the J5 axis, and plates and motor then slide onto the body as one (dovetail_check.py draws the plates along the body).
plate_m, plate_p = wrist.j5_plate_motor(), wrist.j5_plate_pivot()
bracket = plate_m + plate_p  # the two as one shape, for the rows below
motor = P.j5_motor_at() * robstride_rs00()
mb = motor.bounding_box()
out.append(f"J5 motor Y extent {mb.min.Y:.2f} .. {mb.max.Y:.2f}; cup floors {wrist.Y_NEG - 0:.2f} .. {wrist.Y_POS:.2f}; rims {-wrist.RIM_Y:.2f} .. {wrist.RIM_Y:.2f} (cups {wrist.CUP_DEPTH:.2f} deep, r {wrist.CUP_R:.1f})")
out.append("-- each J5 plate drawn off the J5 motor's end along Y (dy = distance from its seat; 0 wanted in every row)")
for dy in (0, 1, 2, 2.35, 3, 5, 10, 20):
    out.append(f"dy={dy:5.2f}  wrist_j5_plate_motor={ov(Pos(0, -dy, 0) * plate_m, motor):8.2f}  wrist_j5_plate_pivot={ov(Pos(0, dy, 0) * plate_p, motor):8.2f} mm3")
out.append("-- J5 motor lowered along Z between the two plates in place (dz = height above seat; not a way in: the cups' rims are in its way)")
for dz in (0, 2, 5, 10, 20, 30, 40, 50, 60):
    v = ov(bracket, Pos(0, 0, dz) * motor)
    out.append(f"dz={dz:5.1f}  overlap={v:8.2f} mm3")

l5i = Pos(0, 0, -P.J4_TO_J5)
fixed = [("bracket", l5i * bracket), ("motor", l5i * motor), ("spacer", wrist.j5_spacer())]
carrier = wrist.j6_carrier()
out.append("-- wrist_j6_carrier lowered along Z over the J5 plates (the rows' bracket) + motor + spacer")
for dz in (0, 2, 5, 10, 20, 30, 40, 50, 60):
    row = "  ".join(f"{n}={ov(s, Pos(0, 0, dz) * carrier):8.2f}" for n, s in fixed)
    out.append(f"dz={dz:5.1f}  {row}")

sleeve = wrist.j5_pivot_sleeve()  # pressed into the carrier's 608 from inside before the carrier goes on: it travels with it
out.append("-- the pivot sleeve, in the carrier's 608, lowered with it past the J5 plates (the rows' bracket) + motor (its collar fills the gap to the +Y wall: 0 wanted)")
for dz in (0, 2, 5, 10, 20, 30, 40, 50, 60):
    row = "  ".join(f"{n}={ov(s, Pos(0, 0, dz) * sleeve):8.2f}" for n, s in fixed[:2])
    out.append(f"dz={dz:5.1f}  {row}")

# Legs and walls level (owner, 2026-12-09): over the legs' width each J5 plate's outer skin is one plane at |y| = BR_LEG_OUT
# from the legs up into the walls: no step or chamfer at z = 0, no pocket at the legs' top corners.
# Since 2026-12-16 a 1 mm bevel runs round the whole outline (owner), so the outermost 1 mm of the legs' width (|x| 23 .. 24)
# is bevel, not plane: the corner probes stand 0.1 mm inside the bevel's inner edge (|x| = 22.9; 23.9 before).
# 2026-12-19: the bevel is wrist.BR_EDGE_BEVEL (2 mm, as the J2 / J3 plates' chamfer), so the probes stand at |x| = 21.9.
EDGE_X = wrist.K.J4_JOINT_X - wrist.BR_EDGE_BEVEL - 0.1
fails = 0
out.append("-- J5 plates' outer skin over the legs' width, wanted |y| = %.3f" % wrist.BR_LEG_OUT)
for s, side in ((-1, "-Y"), (1, "+Y")):
    for x, z in ((0.0, -2.0), (0.0, 0.25), (0.0, 0.75), (20.0, 0.75), (EDGE_X, 1.15), (-EDGE_X, 1.15), (EDGE_X, 3.0), (0.0, 6.0)):
        inside = bracket.is_inside(Vector(x, s * (wrist.BR_LEG_OUT - 0.02), z))
        outside = not bracket.is_inside(Vector(x, s * (wrist.BR_LEG_OUT + 0.02), z))
        ok = inside and outside
        fails += 0 if ok else 1
        out.append(f"{'ok  ' if ok else 'FAIL'} {side} x={x:6.1f} z={z:5.2f}: solid 0.02 inside the plane={inside}, air 0.02 outside it={outside}")
out.append(f"FAILURES (outer skin probe only; the overlap rows above are not judged): {fails}")

path = "checks/assembly_check.txt"
open(path, "w").write("\n".join(out) + "\n")
sys.exit(1 if fails else 0)
