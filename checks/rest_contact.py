"""How close does the folded forearm end come to the shoulder? Writes rest_contact.txt.

Since 2026-12-13 two contacts hold the rest pose: the J5 bracket's rest blocks land on the J2 plates (the elbow's fold stop; 2026-12-16)
and the J6 carrier's tab lands on the J2 motor (rest_stop_check.py checks both). This lists the smallest gap between
every part beyond the elbow and every part at the shoulder, in the 'rest' pose.
"""
import arm
# Unused here: the sandbox runner only bundles the lib/ modules that the script it runs imports itself.
import lib.mgn7c_linear_guide  # noqa: F401
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

FAR = ("wrist_", "rs00_j5", "rs00_j4", "forearm_j4", "forearm_roll", "forearm_body", "forearm_lid", "axk3552_j4", "el05_", "grip_", "d405_")
NEAR = ("upper_arm_plate_j2", "upper_arm_sleeve_j2", "turret_", "j1_spacer", "j2_spacer", "rs10p_j2", "base_", "rs00_j1")
LIMIT = 15.0  # only list pairs closer than this

out = []
for pose in ("rest",):  # 'folded' is no longer a pose (params.POSES, 2026-12-06)
    parts = arm.build_motors(pose) + arm.build_links(pose)
    far = [p for p in parts if p.label.startswith(FAR)]
    near = [p for p in parts if p.label.startswith(NEAR)]
    rows = []
    for a in far:
        for b in near:
            d = a.distance_to(b)
            if d < LIMIT:
                rows.append((d, a.label, b.label))
    out.append(f"pose {pose}: {len(far)} far parts x {len(near)} shoulder parts, pairs closer than {LIMIT:.0f} mm:")
    out += [f"   {d:6.2f} mm  {a} ~ {b}" for d, a, b in sorted(rows)] or ["   none"]
open("checks/rest_contact.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
