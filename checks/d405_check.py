"""Checks on the D405 mount. Writes checks/d405_check.txt.
- the cup against the owner's reference mesh: sizes, volume, and how far each of the mesh's points
  lies from the cup's surface;
- the mount: one valid solid; no overlap with the ring, the gripper motor or the camera stand-in;
- every screw: a 2.8 mm pin down its axis passes through the mount and into the pad's insert bore /
  through the cup's floor without touching plastic; a 6 mm driver path to each plate screw is open.
"""
import numpy as np
import trimesh
from build123d import Cylinder, Pos, Rot, Vertex

import params as P
from parts import d405_mount as D
from parts import gripper as G
from parts import gripper_mech as M
from lib.robstride_el05 import robstride_el05

out = []
ref = trimesh.load("research/d405_mount/rebotD405_camera.001.stl")
cup = D.cup()
cb = cup.bounding_box()
out.append(f"reference mesh: size {ref.extents[0]:.2f} x {ref.extents[1]:.2f} x {ref.extents[2]:.2f}, z {ref.bounds[0][2]:.2f} .. {ref.bounds[1][2]:.2f}, volume {ref.volume / 1000:.3f} cm3")
out.append(f"cup (this model): size {cb.size.X:.2f} x {cb.size.Y:.2f} x {cb.size.Z:.2f}, z {cb.min.Z:.2f} .. {cb.max.Z:.2f}, volume {cup.volume / 1000:.3f} cm3, valid={cup.is_valid}")
shell = cup.shells()[0]
d = np.array([Vertex(*map(float, v)).distance_to(shell) for v in ref.vertices])
out.append(f"reference mesh's {len(d)} points to the cup's surface: largest {d.max():.3f} mm, mean {d.mean():.3f} mm, points further than 0.05 mm: {(d > 0.05).sum()}")

mount, cam = D.mount(), D.camera_stand_in()
mb = mount.bounding_box()
out.append(f"mount: valid={mount.is_valid} solids={len(mount.solids())} size {mb.size.X:.1f} x {mb.size.Y:.1f} x {mb.size.Z:.1f} volume {mount.volume / 1000:.1f} cm3 (about {mount.volume / 1000 * 1.27:.0f} g solid PETG)")
z_tip = P.GRIP_FACE_Z + M.Z_BLOCK1 + P.JAW_L
lens = D._side(D._FRONT, 0.0)
out.append(f"cup: tipped {D.TILT:.0f} deg towards the tool axis, lowest corner {D.ELEV:.1f} mm above the plate; centre of the rim at z = {lens[0]:.1f}, {lens[1]:.1f} mm from the tool axis")
out.append(f"mount reaches z = {mb.max.Z:.1f} (pad ends at {G.PAD_Z1:.1f}, gripper motor's face at {P.GRIP_FACE_Z:.1f}); plate ends at {D.Z_PLATE1:.1f}; furthest from the tool axis {-mb.min.X if D.SIDE < 0 else mb.max.X:.1f} mm")
out.append(f"camera axis at the fingertips (z = {z_tip:.1f}): {lens[1] - (z_tip - lens[0]) * D._S / D._C:.1f} mm from the tool axis; it meets the tool axis at z = {lens[0] + lens[1] * D._C / D._S:.1f}")
ring = G.ring()
motor = Pos(0, 0, P.GRIP_FACE_Z) * Rot(0, 0, P.GRIP_MOTOR_CLOCK) * robstride_el05()


def vol(a, b):
    c = a & b
    return 0.0 if c is None else c.volume


out.append(f"wedge: its rear face meets the plate at z = {D.Z_OPEN + D._AHEAD:.2f}; the {D.SIDE_FILLET_R:.0f} mm fillet there starts at z = {D.Z_OPEN + D._AHEAD - D._FOOT:.2f}; a driver over the nearest screw heads reaches z = {max(D.SCREW_ROWS) + D.DRIVER_R:.2f}; plate {D.PLATE_T:.0f} mm thick")
out.append(f"mount / ring: overlap {vol(mount, ring):.3f} mm3, gap {mount.distance_to(ring):.2f} mm")
out.append(f"mount / gripper motor: overlap {vol(mount, motor):.3f} mm3, gap {mount.distance_to(motor):.2f} mm")
out.append(f"mount / camera stand-in: overlap {vol(mount, cam):.3f} mm3")
out.append(f"camera stand-in / ring: gap {cam.distance_to(ring):.2f} mm; / gripper motor: gap {cam.distance_to(motor):.2f} mm")
for y, z in D.SCREWS:
    pin = Pos(D.SIDE * (P.PAD_FACE_X + (D.PLATE_T - 4.0) / 2), y, z) * Rot(0, 90, 0) * Cylinder(1.4, D.PLATE_T + 4.0 + 0.2)  # 4 mm into the insert bore
    path = Pos(D.SIDE * (D.X_PLATE1 + 40.0), y, z) * Rot(0, 90, 0) * Cylinder(3.0, 80.0)
    out.append(f"plate screw y={y:+.0f} z={z:.1f}: pin overlap with mount {vol(pin, mount):.3f}, with ring {vol(pin, ring):.3f} mm3; driver path overlap with mount {vol(path, mount):.3f} mm3")
for sx in (-1, 1):  # along the cup's own, tipped axis
    pin = D.AT_CUP * Pos(sx * D.CUP_HOLE_X, 0, D.CUP_Z0 + D.CUP_FLOOR / 2) * Cylinder(1.4, D.CUP_FLOOR + 6.0)
    path = D.AT_CUP * Pos(sx * D.CUP_HOLE_X, 0, D.CUP_Z0 - 15.0) * Cylinder(3.0, 30.0)
    out.append(f"camera screw {sx:+d}: pin overlap with mount {vol(pin, mount):.3f} mm3; 30 mm driver path behind the floor: overlap with mount {vol(path, mount):.3f}, ring {vol(path, ring):.3f}, gripper motor {vol(path, motor):.3f} mm3")
print("\n".join(out))
open("checks/d405_check.txt", "w").write("\n".join(out) + "\n")
