"""PROTOTYPE check: volume of the one-piece elbow housing against the cup and two plates it replaces.
Mass at 1.27 g/cm3 x 0.7 (the 70 % solid PETG guess of checks/loads.py). Writes checks/elbow_housing_mass.txt."""
import pathlib

from parts import links

RHO, FILL = 1.27e-3, 0.7  # g/mm3, solid fraction

links.ELBOW_HOUSING = True
new = {n: s.volume for n, s, _ in links.forearm_parts() if n in ("forearm_elbow_housing", "forearm_j3_spacer")}
new_cap = links._j4_cap().volume
links.ELBOW_HOUSING = False
old = {n: s.volume for n, s, _ in links.forearm_parts() if n in ("forearm_j4_mount", "forearm_plate_j3_drive", "forearm_plate_j3_bearing", "forearm_j4_cap")}

lines = []
for title, d in (("housing (prototype)", new), ("cup + plates (main)", old)):
    lines.append(title)
    for n, v in d.items():
        lines.append(f"  {n}: {v / 1000:.1f} cm3, {v * RHO * FILL:.0f} g")
    tot = sum(d.values())
    lines.append(f"  total: {tot / 1000:.1f} cm3, {tot * RHO * FILL:.0f} g")
bb = links._elbow_housing().bounding_box()
lines.append(f"housing bounding box: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm")
e = links.P.ELBOW_OFFSET
for name, x in (("J3 axis", e), ("end of the fork", links.HOUSING_HX), ("end of the step", links.HOUSING_STEP_X1), ("forearm axis", 0.0), ("far end", -links.HOUSING_HX)):
    lines.append(f"width at the {name}: {2 * links._housing_half_width(x):.1f} mm")
from lib import robstride_rs00 as M
P = links.P
lines.append(f"J4 stator face {P.J4_STATOR_Z:.1f}, rear cap {P.J4_STATOR_Z - P.RS00_BODY_L:.1f}, housing underside {-P.J4_CUP_FLOOR:.1f}, lobes' underside {-links.HOUSING_LOBE_R:.1f} (z from the J3 axis)")
lines.append(f"plug shroud z {P.J4_STATOR_Z + M.CONNECTOR_SHROUD_Z_MIN:.1f} .. {P.J4_STATOR_Z + M.CONNECTOR_SHROUD_Z_MAX:.1f}: {-P.J4_CUP_FLOOR - (P.J4_STATOR_Z + M.CONNECTOR_SHROUD_Z_MAX):.1f} mm below the housing's underside")
lines.append(f"forearm body {P.WRIST_BASE_Z - (P.J4_HUB_Z + links.J4_JOINT_T):.1f} mm long")
out = "\n".join(lines)
print(out)
pathlib.Path(__file__).with_suffix(".txt").write_text(out + "\n")
