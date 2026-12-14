"""Where does the J6 motor model meet the face plate when J6 is rolled? Writes roll_check.txt."""
import math

from build123d import Rot

from parts import gripper
import params as P
from lib.robstride_el05 import robstride_el05

m = robstride_el05()
plate = Rot(0, 0, -gripper.DISC_CLOCK) * gripper.j6_disc()  # the motor model's rotor is at its own zero; the disc's rotor pattern is clocked against the ring by DISC_CLOCK, so the disc is turned back onto the rotor
out = []
for q in (0, P.POSES["rolled"]["q6"]):
    r = m & (Rot(0, 0, q) * plate)
    if r is None or r.volume < 1e-6:
        out.append(f"q6={q}: no overlap")
        continue
    bb = r.bounding_box()
    out.append(f"q6={q}: overlap {r.volume:.1f} mm3, z {bb.min.Z:.2f}..{bb.max.Z:.2f}, solids {len(r.solids())}")
    for s in r.solids():
        c = s.center()
        out.append(f"   piece {s.volume:.1f} mm3 at radius {math.hypot(c.X, c.Y):.2f}, z {c.Z:.2f}")
open("checks/roll_check.txt", "w").write("\n".join(out) + "\n")
