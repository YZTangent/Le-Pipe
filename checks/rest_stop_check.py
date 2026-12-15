"""Rest stops at the wrist (owner, 2026-12-13; the tab as of 2026-12-15). Writes rest_stop_check.txt.

- wrist_j6_carrier and wrist_j5_rest_ring are each one valid solid;
- the ring, seated, cuts into neither the J5 motor nor the bracket;
- rest pose: the carrier's tab touches the J2 motor (0 mm, no overlap); with q5 one degree toward tool-up
  it is clear, one degree toward tool-down it cuts in (q5 > 0 is tool-down: params.frames turns +Z toward +X);
- rest pose: the ring's pad touches the J2 motor (0 mm, no overlap); at q3 = 179 it is clear, at 181 it cuts in.
"""
import sys

import arm
import params as P
import lib.mgn7c_linear_guide  # noqa: F401  (the sandbox runner only bundles the lib/ modules named here)
import lib.robstride_el05  # noqa: F401
import lib.robstride_rs00  # noqa: F401
import lib.robstride_rs10p  # noqa: F401

TOUCH, CUT = 1e-3, 0.01  # mm, mm3: at or under these two parts touch without cutting in
CARRIER, RING = "wrist_j6_carrier", "wrist_j5_rest_ring"
LANDS_ON = "rs10p_j2"  # what the ring's pad and the carrier's tab land on (the tab: owner, 2026-12-15; the J2 plates before)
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
for name in (CARRIER, RING):
    if name not in rest:
        expect(False, f"{name}: no such part")
        continue
    s = rest[name]
    expect(len(s.solids()) == 1 and s.is_valid, f"{name}: solids={len(s.solids())} valid={s.is_valid} volume {s.volume:.1f} mm3")
if RING in rest:
    for other in ("rs00_j5", "wrist_j5_bracket"):
        gap, cut = gap_cut(rest[RING], rest[other])
        expect(cut <= CUT, f"{RING} seated ~ {other}: gap {gap:.3f} mm, overlap {cut:.2f} mm3")

out.append("carrier's tab on the J2 motor, rest pose (gap mm / overlap mm3):")
for q5, want in ((-1, "clear"), (0, "touch"), (1, "cut")):
    by = parts_at(q5=q5)
    gap, cut = gap_cut(by[CARRIER], by[LANDS_ON])
    expect(verdict(gap, cut, want), f"q5 {q5:3d}: {CARRIER} ~ {LANDS_ON}: {gap:.3f} / {cut:.2f} (wanted: {want})")

out.append("ring's pad on the J2 motor, rest pose (gap mm / overlap mm3):")
for q3, want in ((179, "clear"), (180, "touch"), (181, "cut")):
    by = parts_at(q3=q3)
    if RING not in by:
        expect(False, f"q3 {q3}: {RING}: no such part")
        continue
    gap, cut = gap_cut(by[RING], by[LANDS_ON])
    expect(verdict(gap, cut, want), f"q3 {q3}: {RING} ~ {LANDS_ON}: {gap:.3f} / {cut:.2f} (wanted: {want})")

out.append(f"FAILURES: {fails}")
print("\n".join(out))
open("checks/rest_stop_check.txt", "w").write("\n".join(out) + "\n")
sys.exit(1 if fails else 0)
