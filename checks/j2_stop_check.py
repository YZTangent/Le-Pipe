"""J2 end stops (ears on the turret fork). Writes j2_stop_check.txt.

- the fork is one valid solid;
- at q2 = -90 and +90 the two J2 plates touch the fork (0 mm) without cutting into it; one degree short they
  are clear, one degree past they cut in;
- q2 swept -90 .. 90: the fork against everything on the upper arm (apart from the stop contact itself);
- every pose in params.POSES, and the folded arm (q3 = 180) at several q2: the fork against everything else (the base parts under it apart);
- the fork against the base at several q1.
"""
import arm
import params as P
from parts import shoulder
import lib.mgn7c_linear_guide  # noqa: F401  (the sandbox runner only bundles the lib/ modules named here)
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

out = []
FORK_SIDE = ("turret_", "j1_spacer", "j2_spacer", "as3552_j1_upper")
BASE = ("base_", "rs00_j1", "axk3552_j1", "as3552_j1_lower", "j1_shuttle")  # under the fork; listed on their own at the end
PLATES = ("upper_arm_plate_j2_motor", "upper_arm_plate_j2_pivot")


def parts_at(**q):
    P.POSES["_tmp"] = dict(dict(q1=0, q2=0, q3=90, q4=0, q5=0, q6=0), **q)
    return arm.build_motors("_tmp") + arm.build_links("_tmp")


def against_fork(parts, skip=()):
    """(smallest gap, its part, total overlap, worst overlapping part) of the fork against every other part."""
    fork = next(p for p in parts if p.label == "turret_fork")
    fb = fork.bounding_box()
    gap, who, vol, worst = 1e9, "", 0.0, ""
    for p in parts:
        if p.label.startswith(FORK_SIDE + BASE) or p.label in skip:
            continue
        b = p.bounding_box()
        if any(lo > hi + 20 for lo, hi in zip(b.min, fb.max)) or any(lo > hi + 20 for lo, hi in zip(fb.min, b.max)):
            continue
        d = fork.distance_to(p)
        if d < gap:
            gap, who = d, p.label
        if d < 1e-6:
            common = fork & p
            v = common.volume if common is not None else 0.0
            if v > vol:
                vol, worst = v, p.label
    return gap, who, vol, worst


fork = shoulder.turret_fork()
bb = fork.bounding_box()
out.append(f"turret_fork: solids={len(fork.solids())} valid={fork.is_valid} size {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} volume {fork.volume / 1000:.1f} cm3")
ang, x0, z0, x_end = shoulder._stop_flank()
out.append(f"ear: x {shoulder.STOP_X_IN:.1f} .. {shoulder.STOP_X_OUT:.2f}, |y| {shoulder.STOP_Y_IN:.1f} .. {shoulder.FORK_IN + shoulder.FORK_WALL_T:.1f}, flank {ang * 57.29578:.2f} deg, tangent point ({x0:.2f}, {z0:.2f}), neck fillet from x = {x_end:.2f}")

out.append("J2 plates against the fork (gap mm / overlap mm3):")
for q2 in (-91, -90, -89, -88, 88, 89, 90, 91):
    parts = parts_at(q2=q2)
    f = next(p for p in parts if p.label == "turret_fork")
    row = []
    for name in PLATES:
        pl = next(p for p in parts if p.label == name)
        common = f & pl
        row.append(f"{name} {f.distance_to(pl):.3f} / {0.0 if common is None else common.volume:.2f}")
    out.append(f"  q2 {q2:4d}: " + "; ".join(row))

out.append("q2 sweep, fork against everything but the two J2 plates (nearest part, gap mm; largest overlap mm3):")
for q2 in range(-90, 91, 15):
    gap, who, vol, worst = against_fork(parts_at(q2=q2), skip=PLATES)
    out.append(f"  q2 {q2:4d}: {gap:6.2f} {who}; overlap {vol:.2f} {worst}")

out.append("poses, fork against everything (nearest part, gap mm; largest overlap mm3):")
for pose, q in P.POSES.items():
    if pose == "_tmp":
        continue
    gap, who, vol, worst = against_fork(parts_at(**q))
    out.append(f"  {pose:10s}: {gap:6.2f} {who}; overlap {vol:.2f} {worst}")

out.append("folded forearm (q3 = 180), fork against everything but the two J2 plates:")
for q2 in (-90, -60, -30, -15, -5, 0):
    gap, who, vol, worst = against_fork(parts_at(q2=q2, q3=180), skip=PLATES)
    out.append(f"  q2 {q2:4d}: {gap:6.2f} {who}; overlap {vol:.2f} {worst}")

out.append("fork against the base parts:")
for q1 in (0, 30, 45, 90):
    parts = parts_at(q1=q1)
    f = next(p for p in parts if p.label == "turret_fork")
    out.append(f"  q1 {q1:3d}: " + "; ".join(f"{p.label} {f.distance_to(p):.2f}" for p in parts if p.label.startswith(BASE)))

open("checks/j2_stop_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
