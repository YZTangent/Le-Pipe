"""Export the whole arm. Writes into exports/:
- step/arm_home.step: the assembly in the home pose, printed parts and motors (no axis markers, no table);
- stl/<part>.stl: one STL per different printed part that export_wrist.py does not already write, sat on z = 0
  (pivot_sleeve.stl, one print for J2, J3 and J5, is written here);
- export_arm.txt: what was written, how many of each the arm needs, and how each STL is turned (lids: lid face up; rotor spacers: rotor side up; pivot sleeve: collar down).
Bought parts (motors, rail, carriages, thrust bearing) get no STL.
"""
import os

from build123d import Pos, Rot, export_step, export_stl

import arm
from views import clean_view
import lib.mgn7c_linear_guide  # noqa: F401  (named here so the sandbox bundler ships lib/)
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STL, STEP = os.path.join(ROOT, "exports", "stl"), os.path.join(ROOT, "exports", "step")
os.makedirs(STL, exist_ok=True)
os.makedirs(STEP, exist_ok=True)

BOUGHT = ("mgn7", "axk3552", "as3552", "d405_camera")
BY_EXPORT_WRIST = ("wrist_",)
# Parts drawn twice that are one and the same print: label in the arm -> file name.
SAME = {
    "upper_arm_plate_j2_motor": "upper_arm_plate_motor",
    "upper_arm_plate_j3_motor": "upper_arm_plate_motor",
    "upper_arm_plate_j2_pivot": "upper_arm_plate_pivot",
    "upper_arm_plate_j3_pivot": "upper_arm_plate_pivot",
    "upper_arm_sleeve_j2": "pivot_sleeve",
    "upper_arm_sleeve_j3": "pivot_sleeve",
    "wrist_j5_pivot_sleeve": "pivot_sleeve",  # the same print; the wrist's other parts are export_wrist.py's
}
SAME["j2_spacer"] = SAME["forearm_j3_spacer"] = "rs10p_spacer"  # links.rs10p_spacer, placed at J2 and at J3
SAME["j1_spacer"] = SAME["forearm_roll_spacer"] = "rs00_thrust_spacer"  # links.rs00_thrust_spacer, placed at J1 and at J4
SAME["upper_arm_body"] = SAME["forearm_body"] = "link_body"  # links._body at 41 .. 179 on both links (owner, 2026-12-11)
SAME["upper_arm_lid"] = SAME["forearm_lid"] = "link_lid"
for name in ("grip_rack_block", "grip_finger", "grip_pad"):
    SAME[name + "_a"] = SAME[name + "_b"] = name
# Print orientation the owner has settled: lid face (+X) up. The pivot sleeve is written collar down (not the owner's: axis
# vertical, head recess up, as export_wrist.py wrote J5's sleeve). Everything else is written as it is drawn.
LID_UP = ("link_body", "link_lid", "forearm_roll_end_j4")
TURN_LID_UP = Rot(0, -90, 0)  # +X -> +Z
# Rotor spacers: flat face on the bed, lugs / boss and nubs up (as wrist_j5_spacer in export_wrist.py; not the owner's choice).
ROTOR_SIDE_UP = {
    "rs00_thrust_spacer": Rot(180, 0, 0),  # lugs are drawn on -Z
    "rs10p_spacer": Rot(90, 0, 0),  # boss and nubs are drawn on +Y
}
COLLAR_DOWN = ("pivot_sleeve",)
TURN_COLLAR_DOWN = Rot(90, 0, 0)  # +Y -> +Z: collar on the bed, head recess up

out = []
path = os.path.join(STEP, "arm_home.step")
ok = export_step(clean_view.assembly, path)
out.append(f"step/arm_home.step  ok={ok} bytes={os.path.getsize(path)}  ({len(clean_view.assembly.solids())} solids, home pose)")

count, shape_of = {}, {}
for group in arm._link_stock():
    for label, shape, _ in group:
        if label.startswith(BOUGHT) or (label not in SAME and label.startswith(BY_EXPORT_WRIST)):
            continue
        name = SAME.get(label, label)
        count[name] = count.get(name, 0) + 1
        shape_of.setdefault(name, shape)
for name in sorted(shape_of):
    if name in LID_UP:
        s, how = TURN_LID_UP * shape_of[name], "lid face up"
    elif name in ROTOR_SIDE_UP:
        s, how = ROTOR_SIDE_UP[name] * shape_of[name], "flat face down, rotor side up"
    elif name in COLLAR_DOWN:
        s, how = TURN_COLLAR_DOWN * shape_of[name], "collar down"
    else:
        s, how = shape_of[name], "as drawn (print orientation not chosen)"
    bb = s.bounding_box()
    s = Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s
    bb = s.bounding_box()
    path = os.path.join(STL, name + ".stl")
    ok = export_stl(s, path, tolerance=0.01, angular_tolerance=0.1)
    out.append(
        f"stl/{name + '.stl':32s} ok={ok} valid={s.is_valid} solids={len(s.solids())} x{count[name]}  "
        f"{bb.size.X:6.1f} x {bb.size.Y:6.1f} x {bb.size.Z:6.1f}  {how}  bytes={os.path.getsize(path)}"
    )
out.append(f"{len(shape_of)} STLs; the wrist's, but for the pivot sleeve, are written by export/export_wrist.py (wrist_j5_rest_ring.stl is TPU; every other print PETG)")
print("\n".join(out))
open(os.path.join(ROOT, "exports", "export_arm.txt"), "w").write("\n".join(out) + "\n")
