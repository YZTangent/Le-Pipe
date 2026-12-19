"""Rest stops at the wrist (owner, 2026-12-13; the J5 bracket's blocks as of 2026-12-16; the J6 carrier's tab is parked, 2026-12-17).
Writes rest_stop_check.txt.

- wrist_j6_carrier and the two J5 plates are each one valid solid, and each meshes to a closed surface (a part can be a valid
  solid and still mesh open, as the carrier did with root fillets drawn against a rounded edge: sim/ then fell back to its hull);
- rest pose: the J5 plates' two rest blocks touch the J2 plates (0 mm, no overlap); at q3 = 179 they are clear, at 181 they cut in.
"""
import os
import sys
import tempfile

import trimesh
from build123d import export_stl

import arm
import params as P
import lib.mgn7c_linear_guide  # noqa: F401  (the sandbox runner only bundles the lib/ modules named here)
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

TOUCH, CUT = 1e-3, 0.01  # mm, mm3: at or under these two parts touch without cutting in
CARRIER, J5_PLATES = "wrist_j6_carrier", ("wrist_j5_plate_motor", "wrist_j5_plate_pivot")  # one wrist_j5_bracket until 2026-12-19
PLATES = ("upper_arm_plate_j2_motor", "upper_arm_plate_j2_pivot")  # what the J5 plates' blocks land on
out, fails = [], 0


def expect(ok, text):
    global fails
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} {text}")


def parts_at(**q):
    P.POSES["_tmp"] = dict(P.POSES["rest"], **q)
    by = {p.label: p for p in arm.build_motors("_tmp") + arm.build_links("_tmp")}
    del P.POSES["_tmp"]
    return by


def gap_cut(a, b):
    common = a & b
    return a.distance_to(b), 0.0 if common is None else sum(s.volume for s in common.solids())


def verdict(gap, cut, want):
    if want == "touch":
        return gap <= TOUCH and cut <= CUT
    if want == "clear":
        return gap > TOUCH and cut <= CUT
    return cut > CUT  # "cut"


rest = parts_at()
for name in (CARRIER, *J5_PLATES):
    part = rest[name]
    expect(len(part.solids()) == 1 and part.is_valid, f"{name}: solids={len(part.solids())} valid={part.is_valid} volume {part.volume:.1f} mm3")
    with tempfile.TemporaryDirectory() as tmp:
        export_stl(part, os.path.join(tmp, "part.stl"), tolerance=0.05, angular_tolerance=0.3)  # sim/build_model.py's tolerances
        mesh = trimesh.load(os.path.join(tmp, "part.stl"), force="mesh")
    mesh.merge_vertices()
    expect(mesh.is_volume, f"{name}: meshes to a closed surface: {mesh.is_volume} ({len(mesh.faces)} triangles)")

out.append("J5 plates' rest blocks on the J2 plates, rest pose (gap mm / overlap mm3):")
for q3, want in ((179, "clear"), (180, "touch"), (181, "cut")):
    by = parts_at(q3=q3)
    for plate in PLATES:  # each J2 plate against the two J5 plates: the nearest gap, the overlaps added
        pairs = [gap_cut(by[name], by[plate]) for name in J5_PLATES]
        gap, cut = min(g for g, _ in pairs), sum(c for _, c in pairs)
        expect(verdict(gap, cut, want), f"q3 {q3}: J5 plates ~ {plate}: {gap:.3f} / {cut:.2f} (wanted: {want}); " + ", ".join(f"{name} {g:.3f} / {c:.2f}" for name, (g, c) in zip(J5_PLATES, pairs)))

out.append(f"FAILURES: {fails}")
print("\n".join(out))
open("checks/rest_stop_check.txt", "w").write("\n".join(out) + "\n")
sys.exit(1 if fails else 0)
