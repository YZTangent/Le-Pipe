"""Fit check for the sliding dovetails between the link bodies and their plates. Writes dovetail_check.txt.

For each of the 7 joints (the body carries the rail, the plate the groove):
- overlap with the body while the plate is drawn off along the link, every 5 mm: must be 0;
- overlap when seated: must be 0;
- overlap with the seated plate pushed 1 mm along +/-X and +/-Y: must be > 0 (the rail holds it).
"""
import sys

from build123d import Pos

import links

out, fails = [], 0
TOL = 0.01  # mm3


def expect(ok, text):
    global fails
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} {text}")


def ov(a, b):
    r = a & b
    return 0.0 if r is None else r.volume


ua = {label: solid for label, solid, _ in links.upper_arm_parts()}
fa = {label: solid for label, solid, _ in links.forearm_parts()}
# (plate, body, direction along Z in which the plate comes off, seat length)
JOINTS = [
    ("upper_arm_plate_j2_motor", ua, "upper_arm_body", -1, links.UA_OVERLAP),
    ("upper_arm_plate_j2_pivot", ua, "upper_arm_body", -1, links.UA_OVERLAP),
    ("upper_arm_plate_j3_motor", ua, "upper_arm_body", 1, links.UA_OVERLAP),
    ("upper_arm_plate_j3_pivot", ua, "upper_arm_body", 1, links.UA_OVERLAP),
    ("forearm_plate_j3_drive", fa, "forearm_body", -1, links.ELBOW_OV),
    ("forearm_plate_j3_bearing", fa, "forearm_body", -1, links.ELBOW_OV),
    ("forearm_j4_joint", fa, "forearm_body", 1, links.J4_JOINT_OV),
]

groove_tip = links.DT_ROOT / 2 + links.DT_H + links.DT_FIT * (1 + 2**0.5)
wall = links.SCREW_X - links.SCREW_R - groove_tip
out.append(
    f"rail: {links.DT_H:.1f} mm tall, {links.DT_ROOT:.1f} mm at the root, {links.DT_ROOT + 2 * links.DT_H:.1f} mm at the outer face, 45 deg flanks; "
    f"groove {links.DT_FIT:.2f} mm clear on every face ({2 * groove_tip:.2f} mm at its widest)"
)
expect(wall >= 1.9, f"plate left between the groove and each screw hole: {wall:.2f} mm (at least 1.9)")

for plate_name, group, body_name, sign, length in JOINTS:
    plate, body = group[plate_name], group[body_name]
    expect(plate.is_valid and len(plate.solids()) == 1, f"{plate_name}: valid={plate.is_valid} solids={len(plate.solids())}")
    seated = ov(plate, body)
    expect(seated < TOL, f"{plate_name}: seated, overlap {seated:.3f} mm3")
    steps = [5.0 * k for k in range(1, int(length // 5) + 3)]
    path = [ov(Pos(0, 0, sign * d) * plate, body) for d in steps]
    expect(max(path) < TOL, f"{plate_name}: drawn off along {'+' if sign > 0 else '-'}Z by {steps[0]:.0f} .. {steps[-1]:.0f} mm, largest overlap {max(path):.3f} mm3")
    for axis, move in (("+X", (1, 0, 0)), ("-X", (-1, 0, 0)), ("+Y", (0, 1, 0)), ("-Y", (0, -1, 0))):
        v = ov(Pos(*move) * plate, body)
        expect(v > 1.0, f"{plate_name}: pushed 1 mm along {axis}, overlap {v:.1f} mm3 (must be > 0)")

out.append(f"FAILURES: {fails}")
open("dovetail_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
sys.exit(1 if fails else 0)
