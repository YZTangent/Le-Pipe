"""J5 turned through its range: everything on J5's output against everything that is not, and a mated plug on J5's
upper port against the carrier. Writes j5_sweep_check.txt.

The plug is a box (owner's assumed size, not measured; no cable): 2 x PLUG_HALF_W across, as long as the shroud,
J5_PLUG_H off the barrel, on the port that points along the tool axis at q5 = 0.
Wanted: home pose clear over q5 = -90 .. params.J5_DOWN_MAX (75); rest pose clear over q5 = -90 .. 0 (the tab stops it at 0, see
rest_stop_check.py); the plug at least PLUG_CLEAR from the carrier over the home pose's range (judged once: plug and carrier
are both on the wrist, so their distance depends on q5 alone).
"""
import multiprocessing
import sys

from build123d import Box, Pos

import arm
import params as P
from parts import wrist
import lib.mgn7c_linear_guide  # noqa: F401  (the sandbox runner only bundles the lib/ modules named here)
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00 as RS00
import lib.robstride_rs10p  # noqa: F401

TURNS_WITH_J5 = ("wrist_j6_carrier", "wrist_j5_spacer", "wrist_j5_pivot_sleeve", "el05_", "grip_", "d405_", "mgn7")
STEP, FAR = 5, 110
WANTED = {"home": (-90, int(P.J5_DOWN_MAX)), "rest": (-90, 0)}  # tool down to params.J5_DOWN_MAX; in rest the tab stops it at 0
CUT = 0.5  # mm3, as arm.check_clashes
# Owner, 2026-12-15: 12 mm of air under the bridge stays ("12mm is fine"), so the plug's far corners pass 1.18 mm under it
# (40.5 - sqrt(38.5^2 + 8^2); 1.20 at the nearest 5 deg step), not RUN_CLEAR. The limit sits just under that.
PLUG_CLEAR = 1.15
# Mated plug on J5's upper port, in the wrist frame L4 (it stays with J5's body).
y_a, y_b = wrist.Y_NEG - RS00.CONNECTOR_SHROUD_Z_MAX, wrist.Y_NEG - RS00.CONNECTOR_SHROUD_Z_MIN
PLUG = Pos(0, (y_a + y_b) / 2, P.J4_TO_J5 + P.RS00_R + P.J5_PLUG_H / 2) * Box(2 * P.PLUG_HALF_W, y_b - y_a, P.J5_PLUG_H)


def at(job):
    """One pose and one q5: the cutting pairs, and the plug box's distance to the carrier."""
    pose, q5 = job
    key = f"_sweep_{pose}_{q5}"
    P.POSES[key] = dict(P.POSES[pose], q5=q5)
    parts = arm.build_motors(key) + arm.build_links(key)
    plug = arm.link_frame("w4", key) * PLUG
    del P.POSES[key]
    moving = [p for p in parts if p.label.startswith(TURNS_WITH_J5)]
    fixed = [p for p in parts if not p.label.startswith(TURNS_WITH_J5)]
    found = []
    for a in moving:
        ba = a.bounding_box()
        for b in fixed:
            bb = b.bounding_box()
            if any(lo_a > hi_b or lo_b > hi_a for lo_a, hi_a, lo_b, hi_b in zip(ba.min, ba.max, bb.min, bb.max)):
                continue
            common = a & b
            v = 0.0 if common is None else sum(s.volume for s in common.solids())
            if v > CUT:
                found.append(f"{a.label}~{b.label} {v:.0f} mm3")
    carrier = next(p for p in parts if p.label == "wrist_j6_carrier")
    return pose, q5, found, plug.distance_to(carrier)


def main():
    out, fails = [], 0
    out.append(f"plug box on J5's upper port: {2 * P.PLUG_HALF_W:.0f} x {y_b - y_a:.1f} x {P.J5_PLUG_H:.0f} mm, y {y_a:.1f} .. {y_b:.1f}, out to {P.RS00_R + P.J5_PLUG_H:.1f} mm from the J5 axis")
    # The angles are independent, so they are shared out over the cores (one process had not finished the 90 builds in
    # 25 min). Fresh processes, not forked ones: forked after the kernel has started its threads, they never ran.
    jobs = [(pose, q5) for pose in WANTED for q5 in range(-FAR, FAR + 1, STEP)]
    with multiprocessing.get_context("spawn").Pool() as pool:
        results = pool.map(at, jobs, chunksize=1)

    for pose, (lo, hi) in WANTED.items():
        rows = {q5: found for _, q5, found, _ in (r for r in results if r[0] == pose)}
        clear = [q for q, f in rows.items() if not f]
        unbroken = bool(clear) and len(clear) == (clear[-1] - clear[0]) // STEP + 1
        out.append(f"pose {pose}, q5 = {-FAR} .. {FAR} in {STEP} deg steps: clear at {clear[0] if clear else '-'} .. {clear[-1] if clear else '-'} ({len(clear)} of {len(rows)} steps; {'unbroken' if unbroken else 'NOT one unbroken range: see the rows below'})")
        for q5, found in rows.items():
            if found:
                out.append(f"   q5 {q5:4d}: " + "; ".join(found))
        bad = [q for q in range(lo, hi + 1, STEP) if rows[q]]
        ok = not bad
        fails += 0 if ok else 1
        out.append(f"{'ok  ' if ok else 'FAIL'} pose {pose}: wanted clear over {lo} .. {hi}" + ("" if ok else f"; cut at {bad}"))

    lo, hi = WANTED["home"]
    plug_gap, plug_at = min((d, q5) for pose, q5, _, d in results if pose == "home" and lo <= q5 <= hi)
    ok = plug_gap >= PLUG_CLEAR
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} plug box to wrist_j6_carrier over q5 = {lo} .. {hi}: least {plug_gap:.2f} mm at q5 = {plug_at} (at least {PLUG_CLEAR}; owner accepted 1.2, 2026-12-15)")
    out.append(f"FAILURES: {fails}")
    print("\n".join(out))
    open("checks/j5_sweep_check.txt", "w").write("\n".join(out) + "\n")
    return fails


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
