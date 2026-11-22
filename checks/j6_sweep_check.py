"""Everything that turns with J6 (joint, ring and pads, D405 mount and camera stand-in, gripper motor,
gripper) against everything that does not, with J6 turned through a full turn in 15 deg steps.
arm.py's poses only have J6 at 0 and 90 deg. Writes checks/j6_sweep_check.txt."""
import arm
import params as P

TURNS_WITH_J6 = ("grip_", "d405_", "mgn7", "el05_grip")
STEP = 15
out, clashes = [], 0
for pose in ("home", "wrist_up", "wrist_down", "work", "rest"):
    worst = []
    for q6 in range(0, 360, STEP):
        P.POSES["_sweep"] = dict(P.POSES[pose], q6=q6)
        parts = arm.build_motors("_sweep") + arm.build_links("_sweep")
        moving = [p for p in parts if p.label.startswith(TURNS_WITH_J6)]
        fixed = [p for p in parts if not p.label.startswith(TURNS_WITH_J6)]
        for a in moving:
            ba = a.bounding_box()
            for b in fixed:
                bb = b.bounding_box()
                if any(lo_a > hi_b or lo_b > hi_a for lo_a, hi_a, lo_b, hi_b in zip(ba.min, ba.max, bb.min, bb.max)):
                    continue
                common = a & b
                v = common.volume if common is not None else 0.0
                if v > 0.5:
                    worst.append(f"q6={q6}: {a.label}~{b.label} {v:.0f} mm3")
    del P.POSES["_sweep"]
    clashes += len(worst)
    out.append(f"pose {pose:10s} with q6 = 0..{360 - STEP} in {STEP} deg steps: " + ("clear" if not worst else "CLASH\n   " + "\n   ".join(worst)))
out.append(f"CLASHES: {clashes}")
print("\n".join(out))
open("checks/j6_sweep_check.txt", "w").write("\n".join(out) + "\n")
