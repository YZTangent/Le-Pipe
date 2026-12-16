"""Do the J2 end stops (the four ears on the turret fork) get in the arm's way inside its joint ranges?
Writes j2_range_check.txt.

Ranges (owner, 2026-11-27, sim angles, 0 = rest pose): J1 -210..210, J2 0..180, J3 0..270, J4, J5, J6 -90..90;
J3 0..180 since 2026-12-16 (hard stops in the elbow housing, links.j3_pads).
CAD angles: q2 = s2 - 90, q3 = 180 - s3, the others equal.

"Ears" here is exactly the material the stops add: turret_fork() minus turret_fork(stops=False).
Moving parts = everything beyond the elbow (forearm, wrist, gripper, camera, their motors). The upper arm against
the fork is in j2_stop_check.py.

1. J2 x J3 grid, wrist straight: smallest gap between the ears and the moving parts.
2. Every grid point where a moving part's box comes within NEAR_BOX of the ears' box: again with the wrist
   turned to the ends of J4, J5 and J6.
3. Any point with less than P.RUN_CLEAR to the ears: was the arm stopped there anyway (a moving part cutting into
   the base, the fork without ears or the upper arm; failing that, a moving part under the table, z < 0)?
4. J1: the ears against the base parts.
"""
import itertools

from build123d import Pos

import arm
import params as P
from parts import shoulder
import lib.mgn7c_linear_guide  # noqa: F401  (the sandbox runner only bundles the lib/ modules named here)
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

STEP = 10  # deg, J2 and J3
J3_MAX = 180  # sim angle: the arm straight, where J3's hard stop is (owner, 2026-12-16: J3 0 .. 180; the grid ran to 270 before)
NEAR_BOX = 250.0  # mm: the tool reaches 238 mm from the J5 axis, so a turned wrist can arrive from that far
FIXED = ("base_", "as3552_j1", "axk3552_j1", "rs00_j1", "j1_shuttle", "turret_", "j1_spacer", "j2_spacer", "upper_arm_", "rs10p_j2", "rs10p_j3")
J3_JOINT = (("forearm_j3_spacer", "forearm_elbow_housing"), ("rs10p_j3", "upper_arm_sleeve_j3"))  # touch by design; the motor model does not turn its rotor
WRISTS = [w for w in itertools.product((-90, 0, 90), (-90, 0, int(P.J5_DOWN_MAX)), (0, 90)) if w != (0, 0, 0)]  # J6 = -90 is J6 = 90 with the jaws swapped

at_j2 = Pos(0, 0, P.J2_AXIS_Z)
old_fork = shoulder.turret_fork(stops=False)
ears = at_j2 * (shoulder.turret_fork() - old_fork)
old_fork = at_j2 * old_fork
eb = ears.bounding_box()
ears_box = (tuple(eb.min), tuple(eb.max))
out = [
    f"ears: {len(ears.solids())} solids, {ears.volume / 1000:.1f} cm3 added to the fork",
    f"grid: J2 0..180 and J3 0..{J3_MAX} in {STEP} deg steps (sim angles), J1 = 0; clearance wanted {P.RUN_CLEAR} mm",
]

# Every part is built once, at all joints zero, and then moved with the frame it rides on. Its box in a new
# position is taken from the eight corners of its box at zero (never smaller than the true box), so the exact
# solid is only moved and measured when that box says it could matter.
ZERO = dict(q1=0, q2=0, q3=0, q4=0, q5=0, q6=0)


def frame_set(q):
    f = P.frames(**q)
    f["ROLL"] = f["L4"] * Pos(0, 0, -P.WRIST_BASE_Z)  # the forearm's turning body
    return f


groups = dict(zip(("L0", "L1", "L2", "L3F", "ROLL", "L4", "L5", "L6", "L6g"), arm._link_stock()))
RIDES = {label: key[:2] if key == "L6g" else key for key, group in groups.items() for label, _, _ in group}
RIDES.update(rs00_j1="L0", rs10p_j2="L2", rs10p_j3="L2", rs00_j4="L3F", rs00_j5="L4", el05_j6="L5", el05_grip="L6")
P.POSES["_zero"] = ZERO
F0 = frame_set(ZERO)
STOCK = []  # (label, solid at zero, frame, corners of its box at zero)
for part in arm.build_motors("_zero") + arm.build_links("_zero"):
    bb = part.bounding_box()
    corners = [(x, y, z) for x in (bb.min.X, bb.max.X) for y in (bb.min.Y, bb.max.Y) for z in (bb.min.Z, bb.max.Z)]
    STOCK.append((part.label, old_fork if part.label == "turret_fork" else part, RIDES[part.label], corners))


def box_gap(a, b):
    return max(max(lo_a - hi_b, lo_b - hi_a, 0.0) for lo_a, hi_a, lo_b, hi_b in zip(a[0], a[1], b[0], b[1]))


def volume(a, b):
    common = a & b
    return common.volume if common is not None else 0.0


class Placed:
    """The arm in one position: boxes for every part, exact solids on demand. The fork here is the one without ears."""

    def __init__(self, s2, s3, wrist=(0, 0, 0)):
        f = frame_set(dict(q1=0, q2=s2 - 90, q3=180 - s3, q4=wrist[0], q5=wrist[1], q6=wrist[2]))
        self.move = {key: f[key] * F0[key].inverse() for key in F0}
        self.items = []
        for label, solid, key, corners in STOCK:
            pts = [tuple((self.move[key] * Pos(*c)).position) for c in corners]
            box = (tuple(min(p[i] for p in pts) for i in range(3)), tuple(max(p[i] for p in pts) for i in range(3)))
            self.items.append((label, solid, key, box))

    def solid(self, item):
        return self.move[item[2]] * item[1]

    def moving(self):
        return [it for it in self.items if not it[0].startswith(FIXED)]

    def ears_against(self):
        """(gap to the ears, nearest moving part, overlap mm3, smallest box gap) over the moving parts."""
        gap, who, vol, nearest_box = 1e9, "", 0.0, 1e9
        for it in self.moving():
            bg = box_gap(it[3], ears_box)
            nearest_box = min(nearest_box, bg)
            if bg > 15.0:
                continue
            shape = self.solid(it)
            d = ears.distance_to(shape)
            if d < gap:
                gap, who = d, it[0]
            if d < 1e-6:
                vol += volume(ears, shape)
        return gap, who, vol, nearest_box

    def stopped_anyway(self):
        """What else stops the arm in this position, apart from the ears."""
        fixed = [it for it in self.items if it[0].startswith(FIXED)]
        for a in self.moving():
            for b in fixed:
                if a[0] in J3_JOINT[0] and b[0] in J3_JOINT[1]:
                    continue
                if box_gap(a[3], b[3]) > 0:
                    continue
                v = volume(self.solid(a), self.solid(b))
                if v > 0.5:
                    return f"{a[0]} cuts {v:.0f} mm3 into {b[0]}"
        for it in self.moving():  # last, so that "table" below means the table alone
            if it[3][0][2] < -0.5 and self.solid(it).bounding_box().min.Z < -0.5:
                return f"under the table only: {it[0]}"
        return ""


# Self-test of the moving: the 'rolled' pose placed this way against arm.py's own build of it.
q = P.POSES["rolled"]
test = Placed(q["q2"] + 90, 180 - q["q3"], (q["q4"], q["q5"], q["q6"]))
theirs = {p.label: p for p in arm.build_motors("rolled") + arm.build_links("rolled")}
worst = 0.0
for it in test.items:
    if it[0] in ("forearm_body", "wrist_j6_carrier", "grip_ring", "d405_mount", "el05_grip", "rs00_j4", "upper_arm_body"):
        mine = test.solid(it)
        worst = max(worst, abs(mine.volume - volume(mine, theirs[it[0]])))
out.append(f"self-test: seven parts placed here against arm.py's 'rolled' pose, largest volume not shared {worst:.3f} mm3 (0 = same place)")

rows, close, near_points = [], [], []
grid = [(s2, s3) for s2 in range(0, 181, STEP) for s3 in range(0, J3_MAX + 1, STEP)]
for s2, s3 in grid:
    arm_at = Placed(s2, s3)
    gap, who, vol, bg = arm_at.ears_against()
    rows.append((gap, s2, s3, who))
    if bg < NEAR_BOX:
        near_points.append((s2, s3))
    if gap < P.RUN_CLEAR:
        close.append((s2, s3, (0, 0, 0), gap, who, vol, arm_at.stopped_anyway()))
print(f"grid done: {len(grid)} points, {len(near_points)} near, {len(close)} close", flush=True)

n_wrist = 0
for s2, s3 in near_points:
    for wrist in WRISTS:
        arm_at = Placed(s2, s3, wrist)
        gap, who, vol, _ = arm_at.ears_against()
        n_wrist += 1
        rows.append((gap, s2, s3, f"{who} wrist {wrist}"))
        if gap < P.RUN_CLEAR:
            close.append((s2, s3, wrist, gap, who, vol, arm_at.stopped_anyway()))
    print(f"wrist done at J2 {s2} J3 {s3}", flush=True)

out.append(f"1. wrist straight: {len(grid)} positions. 2. wrist turned (J4 -90 / 0 / 90, J5 -90 / 0 / {int(P.J5_DOWN_MAX)}, J6 0 / 90): {len(near_points)} positions x {len(WRISTS)} = {n_wrist}.")
measured = sorted(r for r in rows if r[0] < 1e8)
out.append(f"   positions with a moving part within 15 mm (box) of the ears, so measured exactly: {len(measured)} of {len(rows)}")
out.append("   ten smallest gaps to the ears (mm, J2, J3, part):")
out += [f"     {g:6.2f}  J2 {s2:3d}  J3 {s3:3d}  {who}" for g, s2, s3, who in measured[:10]] or ["     none measured"]
free = [c for c in close if not c[6]]
table = [c for c in close if c[6].startswith("under the table")]
out.append(f"3. positions with less than {P.RUN_CLEAR} mm to the ears: {len(close)}; a moving part also cuts into the base, the fork without ears or the upper arm: {len(close) - len(free) - len(table)}; only the table (z < 0) also in the way: {len(table)}; the ears alone: {len(free)}")
out.append(f"   J3 values among them: {sorted({c[1] for c in close})}")
for s2, s3, wrist, gap, who, vol, why in close:
    out.append(f"     J2 {s2:3d}  J3 {s3:3d}  wrist {wrist}: gap {gap:.2f}, overlap {vol:.1f} mm3, {who}; " + (f"also {why}" if why else "NOTHING ELSE IN THE WAY"))

out.append("4. J1 (base parts against the ears, mm):")
base = [solid for label, solid, _, _ in STOCK if label.startswith(("base_", "rs00_j1", "axk3552_j1", "as3552_j1_lower", "j1_shuttle"))]
for q1 in range(0, 181, 15):
    turned = P.frames(q1=q1)["L1"] * ears
    d, who = min((turned.distance_to(p), p.label) for p in base)
    out.append(f"     J1 {q1:3d}: {d:.2f} {who}")
out.append("   the base repeats every 180 deg, so this covers -210..210")

open("checks/j2_range_check.txt", "w").write("\n".join(out) + "\n")
print("\n".join(out))
