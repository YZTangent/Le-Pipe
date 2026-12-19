"""Forearm with J4 at the elbow: every part valid and in one piece, no two parts overlapping,
the gaps that matter round the thrust bearing, and room for J5's bent plug between the J5 plates (no floor since 2026-12-19) and in the body's open end.
Writes checks/j4_elbow_check.txt."""
import os

import params as P
from parts import links
from views.j4_elbow_view import children, motors
import lib.robstride_rs00 as RS00
import lib.robstride_rs00  # noqa: F401  (named here so the sandbox bundler ships it)

parts = {c.label: c for c in children + motors}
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
# With the one-piece elbow housing (links.ELBOW_HOUSING) the housing is both the bearing's seat and J4's mount.
CAP = "forearm_elbow_housing" if links.ELBOW_HOUSING else "forearm_j4_cap"
MOUNT = "forearm_elbow_housing" if links.ELBOW_HOUSING else "forearm_j4_mount"
for a, b in (
    ("forearm_roll_spacer", CAP),
    ("forearm_roll_spacer", "axk3552_j4"),
    ("axk3552_j4", CAP),
    ("forearm_roll_end_j4", CAP),
    ("forearm_roll_end_j4", "axk3552_j4"),
    (CAP, "rs00_j4"),
) + (() if links.ELBOW_HOUSING else ((MOUNT, "rs00_j4"),)):
    out.append(f"gap {a} ~ {b}: {parts[a].distance_to(parts[b]):.2f} mm")
from build123d import Pos  # noqa: E402

axk, cap, end = parts["axk3552_j4"], parts[CAP], parts["forearm_roll_end_j4"]
under = (Pos(0, 0, -0.1) * axk) & cap  # 0.1 mm slice of the cap right under the bearing's lower washer
over = (Pos(0, 0, 0.1) * axk) & end  # same, of the turning end piece right above the upper washer
out.append(f"bearing washer face: {3.141592653589793 * (P.AXK_OUT_R**2 - P.AXK_BORE_R**2):.0f} mm2; needle track (39..51 mm): {3.141592653589793 * (25.5**2 - 19.5**2):.0f} mm2")
out.append(f"cap under the lower washer (seat less the six counterbores): {under.volume / 0.1:.0f} mm2")
out.append(f"turning end piece over the upper washer: {over.volume / 0.1:.0f} mm2")
# J5's plug that points down: a box the size the owner assumes for a bent XT30 (2+2) head and its cable
# (2 x PLUG_HALF_W across, J5_PLUG_H off the barrel), as long as the plug's shroud, straight under the barrel.
from build123d import Box  # noqa: E402
from parts import wrist  # noqa: E402

z_axis = P.WRIST_BASE_Z + P.J4_TO_J5
y_a, y_b = wrist.Y_NEG - RS00.CONNECTOR_SHROUD_Z_MAX, wrist.Y_NEG - RS00.CONNECTOR_SHROUD_Z_MIN
plug = Pos(0, (y_a + y_b) / 2, z_axis - P.RS00_R - P.J5_PLUG_H / 2) * Box(2 * P.PLUG_HALF_W, y_b - y_a, P.J5_PLUG_H)
for name in ("wrist_j5_plate_motor", "wrist_j5_plate_pivot", "forearm_body", "forearm_lid"):
    common = plug & parts[name]
    out.append(f"J5 down plug ({2 * P.PLUG_HALF_W:.0f} x {y_b - y_a:.1f} x {P.J5_PLUG_H:.0f} mm box, y {y_a:.1f} .. {y_b:.1f}) ~ {name}: overlap {0.0 if common is None else common.volume:.1f} mm3, gap {plug.distance_to(parts[name]):.2f} mm")
out.append(f"J4 rear cap {P.J4_STATOR_Z - P.RS00_BODY_L:.1f}, stator face {P.J4_STATOR_Z:.1f}, rotor face {P.J4_ROTOR_Z:.1f}, bearing seat {P.J4_STATOR_Z + P.J4_CAP_T:.1f}, roll end piece from {P.J4_HUB_Z:.1f}, wrist frame {P.WRIST_BASE_Z:.1f} (mm from the J3 axis along the forearm)")
# J3 swung through its range, in the forearm's frame (J3 axis at x = ELBOW_OFFSET): the upper arm and the J3 motor
# against the fixed half of the forearm, against J4, and against a box for a mated plug on each of J4's two plugs
# (2 x PLUG_HALF_W wide, as long as the shroud, standing J5_PLUG_H = 10 or L_PLUG_H = 15 mm off the barrel; both
# heights are the owner's assumptions, not measured; no cable beyond the plug).
from build123d import Rot  # noqa: E402
import arm  # noqa: E402
import lib.robstride_rs10p  # noqa: E402,F401

E = P.ELBOW_OFFSET
ua = [(n, sh) for n, sh, _ in links.upper_arm_parts() if "j2" not in n]
# The J3 motor as arm.py draws it, without the ring its rotor's dowel holes sweep: the model does not turn its rotor,
# and the J3 spacer's nubs turn with it (spacer_fit_check.py holds the spacer against the real holes).
ua.append(("rs10p_j3", Pos(0, P.RS10P_STATOR_Y, P.UPPER_ARM_L) * Rot(90, 0, 0) * arm._rs10p_dowel_ring()))
fixed = [(n, parts[n]) for n, _, _ in links.forearm_parts()] + [("rs00_j4", parts["rs00_j4"])]
z_a, z_b = P.J4_STATOR_Z + RS00.CONNECTOR_SHROUD_Z_MIN, P.J4_STATOR_Z + RS00.CONNECTOR_SHROUD_Z_MAX
for sx, side in ((1, "J3 side"), (-1, "far side")):
    for hgt in (P.J5_PLUG_H, P.L_PLUG_H):
        fixed.append((f"J4 plug box, {side}, {hgt:.0f} mm", Pos(sx * (P.RS00_R + hgt / 2), 0, (z_a + z_b) / 2) * Box(hgt, 2 * P.PLUG_HALF_W, z_b - z_a)))
worst = {n: (1e9, None, None, 0.0) for n, _ in fixed}
for q3 in range(0, 181, 10):
    at = Pos(E, 0, 0) * Rot(0, -q3, 0) * Pos(0, 0, -P.UPPER_ARM_L)
    for un, ush in ua:
        moved = at * ush
        for fn, fsh in fixed:
            common = moved & fsh
            vol = 0.0 if common is None else common.volume
            gap = 0.0 if vol > 0.5 else moved.distance_to(fsh)
            if vol > worst[fn][3] or (worst[fn][3] <= 0.5 and gap < worst[fn][0]):
                worst[fn] = (gap, un, q3, vol)
out.append("J3 swept 0..180 in 10 deg steps, upper arm and J3 motor against (nearest, or largest overlap):")
for fn, (gap, un, q3, vol) in worst.items():
    out.append(f"  {fn:32s}: " + (f"OVERLAP {vol:.1f} mm3" if vol > 0.5 else f"gap {gap:.2f} mm") + f" with {un} at q3 = {q3}")
for fn, fsh in fixed:
    if fn.startswith("J4 plug box"):
        common = fsh & parts[MOUNT]
        out.append(f"  {fn:32s}: overlap with {MOUNT} {0.0 if common is None else common.volume:.1f} mm3, gap {fsh.distance_to(parts[MOUNT]):.2f} mm")
print("\n".join(out))
os.makedirs("checks", exist_ok=True)
open("checks/j4_elbow_check.txt", "w").write("\n".join(out) + "\n")
