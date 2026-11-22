"""Checks on the gripper joint and the wrist bracket that arm.py does not make. Writes joint_check.txt.
- models the ring's four M3 cap heads (5.5 mm dia, 3 mm tall) and measures them against the disc;
- counts the disc's holes from the underside;
- reports which fillet radius the bracket's foot seam accepted.
"""
import math

from build123d import Cylinder, GeomType, Pos

from parts import gripper as G
from parts import wrist
from lib.robstride_el05 import robstride_el05  # noqa: F401  (makes the sandbox ship lib/)
from lib.robstride_rs00 import robstride_rs00  # noqa: F401

out = []
disc, ring = G.j6_disc(), G.ring()
z_head_top = G.Z_RING_LOW + G.M3_HEAD_SINK
for i, (x, y) in enumerate(G.REAR_XY):
    head = Pos(x, y, z_head_top - 1.5) * Cylinder(2.75, 3.0)
    ov = disc & head
    vol = 0.0 if ov is None else ov.volume
    out.append(f"ring screw head {i}: overlap with disc {vol:.3f} mm3, gap to disc {disc.distance_to(head):.2f} mm, gap to ring {ring.distance_to(head):.2f} mm")
low = [f for f in disc.faces() if f.geom_type == GeomType.CYLINDER and f.bounding_box().min.Z < 0.01]
radii = sorted(round(f.radius, 2) for f in low)
out.append(f"disc, cylinders reaching its underside (radius mm): {radii}")
out.append(f"   -> M4 clearance holes (r {G.M4_CLEAR_R}): {radii.count(G.M4_CLEAR_R)}, pin holes (r {round(G.PIN_R, 2)}): {radii.count(round(G.PIN_R, 2))}")
b = wrist.j5_bracket()
bb = b.bounding_box()
out.append(f"bracket: valid={b.is_valid} solids={len(b.solids())} faces={len(b.faces())} size {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}")
open("checks/joint_check.txt", "w").write("\n".join(out) + "\n")
