"""Export the wrist parts as STLs, each turned to its print orientation and sat on z = 0.

The pivot sleeve is export_arm.py's (pivot_sleeve.stl).
"""
import os

from build123d import Pos, Rot, export_stl

import lib.robstride_rs00  # noqa: F401  (makes the sandbox ship lib/)
from parts import wrist

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "exports", "stl")
os.makedirs(OUT, exist_ok=True)

# label -> (solid, rotation that puts the print face down)
jobs = {
    "wrist_j5_bracket": (wrist.j5_bracket(), Rot(0, -90, 0)),  # on its side, lid face (+X) up: legs, floor and walls all lie in the layers (owner)
    "wrist_j6_carrier": (wrist.j6_carrier(), Rot(180, 0, 0)),  # J6 bridge on the bed, legs up
    "wrist_j5_spacer": (wrist.j5_spacer(), Rot(90, 0, 0)),  # disc flat, carrier face on the bed, lugs up
    "wrist_j5_rest_ring": (wrist.j5_rest_ring(), Rot(90, 0, 0)),  # TPU; axis upright (not the owner's choice)
}

for label, (solid, rot) in jobs.items():
    s = rot * solid
    bb = s.bounding_box()
    s = Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s
    bb = s.bounding_box()
    path = os.path.join(OUT, label + ".stl")
    ok = export_stl(s, path, tolerance=0.01, angular_tolerance=0.1)
    print(
        f"{label:24s} ok={ok} valid={s.is_valid} size={bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} "
        f"zmin={bb.min.Z:.2f} bytes={os.path.getsize(path)}" + ("  (TPU)" if label == "wrist_j5_rest_ring" else "")
    )
