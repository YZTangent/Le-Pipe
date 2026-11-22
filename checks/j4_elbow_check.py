"""Forearm with J4 at the elbow: every part valid and in one piece, no two parts overlapping,
and the gaps that matter round the thrust bearing. Writes checks/j4_elbow_check.txt."""
import os

import params as P
from parts import links
from views.j4_elbow_view import children, motor
import lib.robstride_rs00  # noqa: F401  (named here so the sandbox bundler ships it)

parts = {c.label: c for c in children + [motor]}
names = list(parts)
out = []
for n, c in parts.items():
    bb = c.bounding_box()
    out.append(
        f"{n:26s} solids={len(c.solids())} valid={c.is_valid} volume={c.volume / 1000:6.1f} cm3  "
        f"z {bb.min.Z:6.1f}..{bb.max.Z:6.1f}  x {bb.min.X:6.1f}..{bb.max.X:6.1f}  y {bb.min.Y:6.1f}..{bb.max.Y:6.1f}"
    )
count = 0
for i, a in enumerate(names):
    for b in names[i + 1 :]:
        common = parts[a] & parts[b]
        vol = common.volume if common is not None else 0.0
        if vol > 0.5:
            count += 1
            out.append(f"OVERLAP {a} ~ {b}: {vol:.1f} mm3")
out.append(f"overlapping pairs: {count}")
for a, b in (
    ("forearm_roll_spacer", "forearm_j4_cap"),
    ("forearm_roll_spacer", "axk3552_stack"),
    ("axk3552_stack", "forearm_j4_cap"),
    ("forearm_roll_end_j4", "forearm_j4_cap"),
    ("forearm_roll_end_j4", "axk3552_stack"),
    ("forearm_j4_cap", "rs00_j4"),
    ("forearm_j4_mount", "rs00_j4"),
):
    out.append(f"gap {a} ~ {b}: {parts[a].distance_to(parts[b]):.2f} mm")
from build123d import Pos  # noqa: E402

axk, cap, end = parts["axk3552_stack"], parts["forearm_j4_cap"], parts["forearm_roll_end_j4"]
under = (Pos(0, 0, -0.1) * axk) & cap  # 0.1 mm slice of the cap right under the bearing's lower washer
over = (Pos(0, 0, 0.1) * axk) & end  # same, of the turning end piece right above the upper washer
out.append(f"bearing washer face: {3.141592653589793 * (P.AXK_OUT_R**2 - P.AXK_BORE_R**2):.0f} mm2; needle track (39..51 mm): {3.141592653589793 * (25.5**2 - 19.5**2):.0f} mm2")
out.append(f"cap under the lower washer (seat less the six counterbores): {under.volume / 0.1:.0f} mm2")
out.append(f"turning end piece over the upper washer: {over.volume / 0.1:.0f} mm2")
out.append(f"J4 rear cap {P.J4_STATOR_Z - P.RS00_BODY_L:.1f}, stator face {P.J4_STATOR_Z:.1f}, rotor face {P.J4_ROTOR_Z:.1f}, bearing seat {P.J4_STATOR_Z + P.J4_CAP_T:.1f}, roll end piece from {P.J4_HUB_Z:.1f}, wrist frame {P.WRIST_BASE_Z:.1f} (mm from the J3 axis along the forearm)")
print("\n".join(out))
os.makedirs("checks", exist_ok=True)
open("checks/j4_elbow_check.txt", "w").write("\n".join(out) + "\n")
