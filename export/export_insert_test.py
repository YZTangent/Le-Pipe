"""Export the heat-set insert test piece (views/insert_test_view.py) into exports/stl/:
test_insert_body_end.stl, lid face up like the real body; test_insert_plate.stl, outside face down."""
import os

from build123d import Pos, Rot, export_stl

from views.insert_test_view import test_parts

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STL = os.path.join(ROOT, "exports", "stl")
TURN = {"test_insert_body_end": (Rot(0, -90, 0), "lid face up"), "test_insert_plate": (Rot(-90, 0, 0), "outside face down")}  # +X -> +Z; +Y -> -Z
out = []
for label, solid, _ in test_parts():
    turn, how = TURN[label]
    s = turn * solid
    bb = s.bounding_box()
    s = Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s
    bb = s.bounding_box()
    path = os.path.join(STL, label + ".stl")
    ok = export_stl(s, path, tolerance=0.01, angular_tolerance=0.1)
    out.append(f"stl/{label + '.stl':32s} ok={ok} valid={s.is_valid} solids={len(s.solids())}  {bb.size.X:6.1f} x {bb.size.Y:6.1f} x {bb.size.Z:6.1f}  {how}  bytes={os.path.getsize(path)}")
print("\n".join(out))
open(os.path.join(ROOT, "exports", "export_insert_test.txt"), "w").write("\n".join(out) + "\n")
