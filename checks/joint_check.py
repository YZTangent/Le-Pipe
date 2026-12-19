"""Checks on the gripper joint, its accessory pads and the wrist bracket that arm.py does not make. Writes joint_check.txt.
- models the ring's four M3 cap heads (5.5 mm dia, 3 mm tall) and measures them against the disc;
- counts the disc's holes from the underside;
- reports which fillet radius the bracket's foot seam accepted;
- accessory pads: counts the insert bores, tests that a shell of plastic of the required thickness
  surrounds every bore, and measures the side screw's head bore against the +X pad's bores.
"""
import math

from build123d import Cylinder, GeomType, Pos, Rot

import fasteners as F
import params as P

from parts import gripper as G
from parts import wrist
from lib.robstride_el05 import robstride_el05  # noqa: F401  (makes the sandbox ship lib/)
from lib.robstride_rs00 import robstride_rs00  # noqa: F401

out = []
disc, ring = G.j6_disc(), G.ring()
z_head_top = G.Z_RING_LOW + G.RING_REAR_SINK
for i, (x, y) in enumerate(G.REAR_XY):
    head = Pos(x, y, z_head_top - F.M3.head_h / 2) * Cylinder(F.M3.head_d / 2, F.M3.head_h)
    ov = disc & head
    vol = 0.0 if ov is None else ov.volume
    out.append(f"ring screw head {i}: overlap with disc {vol:.3f} mm3, gap to disc {disc.distance_to(head):.2f} mm, gap to ring {ring.distance_to(head):.2f} mm")
low = [f for f in disc.faces() if f.geom_type == GeomType.CYLINDER and f.bounding_box().min.Z < 0.01]
radii = sorted(round(f.radius, 2) for f in low)
out.append(f"disc, cylinders reaching its underside (radius mm): {radii}")
out.append(f"   -> M4 clearance holes (r {round(F.M4.clear_d / 2, 2)}): {radii.count(round(F.M4.clear_d / 2, 2))}, pin holes (r {round(G.PIN_R, 2)}): {radii.count(round(G.PIN_R, 2))}")
# --- accessory pads
rb = ring.bounding_box()
out.append(f"ring: valid={ring.is_valid} solids={len(ring.solids())} size {rb.size.X:.1f} x {rb.size.Y:.1f} x {rb.size.Z:.1f} volume {ring.volume / 1000:.1f} cm3")
bores = [f for f in ring.faces() if f.geom_type == GeomType.CYLINDER and f.radius is not None and abs(f.radius - F.INSERT_M3_BORE_D / 2) < 1e-3]
out.append(f"pads: insert bores (cylinders of radius {F.INSERT_M3_BORE_D / 2}) in the ring: {len(bores)} (want {len(G.PAD_INSERTS)})")


def missing_shell(sign, y, z, wall, floor):
    """Volume of a shell `wall` thick round one insert bore, and `floor` thick under it, that is NOT plastic."""
    length = G.PAD_INSERT_L + F.INSERT_EXTRA + floor
    grown = Pos(sign * (P.PAD_FACE_X - length / 2), y, z) * Rot(0, 90, 0) * Cylinder(F.INSERT_M3_BORE_D / 2 + wall, length)
    shell = grown - G.insert_bore(sign, y, z)
    kept = shell & ring
    return shell.volume - (0.0 if kept is None else kept.volume)


worst = max(missing_shell(s, y, z, 1.9, 0.0) for s, y, z in G.PAD_INSERTS)
out.append(f"pads: shell of 1.9 mm all round every insert bore: largest volume missing from the ring {worst:.3f} mm3 (0 = the wall is there)")
# The bores are G.PAD_INSERT_L + F.INSERT_EXTRA deep; under the eight over the gripper motor's barrel the pad is 2.5 mm thick at
# the bore's edge nearest the barrel (probed 2026-12-04). The three floors bracket that figure: 2.4 and 2.5 must be there, 2.6 not.
PAD_FLOOR = 2.5
for floor in (PAD_FLOOR - 0.1, PAD_FLOOR, PAD_FLOOR + 0.1):
    worst = max(missing_shell(s, y, z, 0.0, floor) for s, y, z in G.PAD_INSERTS)
    out.append(f"pads: {floor:.1f} mm straight under every insert bore ({G.PAD_INSERT_L + F.INSERT_EXTRA} deep): largest volume missing {worst:.3f} mm3 (floor expected: {PAD_FLOOR} mm, so 0 up to {PAD_FLOOR} and more than 0 beyond)")
barrel_air = G.K._cyl_z(G.R_OUT + P.PAD_BARREL_AIR, G.Z_TOP, G.PAD_Z1 + 1)  # the space cut out of the tongues for the gripper motor
thin = min(barrel_air.distance_to(G.insert_bore(s, y, z)) for s, y, z in G.PAD_INSERTS if z > G.Z_TOP)
out.append(f"pads: thinnest plastic between an insert bore and the space round the gripper motor's barrel: {thin:.2f} mm (want 1.5)")
head_bore = G._radial(F.M3.cbore_d / 2, G.R_OUT - F.M3.sink, P.PAD_FACE_X + 1, 0.0, G.Z_SIDE)
gap = min(head_bore.distance_to(G.insert_bore(s, y, z)) for s, y, z in G.PAD_INSERTS if s == 1)
out.append(f"pads: side screw's head bore (0 deg, through the +X pad) to the nearest insert bore: {gap:.2f} mm")
motor = Pos(0, 0, P.GRIP_FACE_Z) * Rot(0, 0, P.GRIP_MOTOR_CLOCK) * robstride_el05()
ov = ring & motor
out.append(f"pads: ring against the gripper motor: overlap {0.0 if ov is None else ov.volume:.3f} mm3")
for label, b, _ in wrist.j5_plate_parts():  # one bracket until 2026-12-19
    bb = b.bounding_box()
    out.append(f"{label}: valid={b.is_valid} solids={len(b.solids())} faces={len(b.faces())} size {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}")
open("checks/joint_check.txt", "w").write("\n".join(out) + "\n")
