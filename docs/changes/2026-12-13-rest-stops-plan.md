# Rest Stops at the Wrist, Raised Carrier Bridge: Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The J6 carrier's bridge stands 12 mm off the J5 barrel; two tabs on the carrier land on the J2 plates at rest; a TPU ring on the J5 barrel lands on the J2 motor at rest.

**Architecture:** One parameter (`params.J6_GAP_TO_J5` 18.0), two additions in `parts/wrist.py` (`_rest_tabs()` joined to `j6_carrier()`, new part `j5_rest_ring()` in `j5_bracket_parts()`), two new checks that fail on main first.

**Tech Stack:** Python 3.13, build123d 0.12. Run every script from the worktree root as
`PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. ~/.fluentcad/venv/bin/python <script>`. Below this is written `RUN <script>`.
A whole-arm build takes about 75 s.

Requirement: `docs/changes/2026-12-13-rest-stops-requirement.md` (R1 to R10). Worktree: `.worktree/rest-stops`, branch `rest-stops`, base `main` ddde2d0.

Figures marked "expected" are arithmetic, not from a build. If a build gives another figure, record the built figure and say so; do not adjust a check to make it pass. A failing check is a finding. Three failed fix attempts on one item: stop and report.

---

## Measured on main ddde2d0 (probe, 2026-12-13)

In the J5 output frame L5 at rest (`q5 = 0`): tool axis +Z, J5 axis Y, **+X points at the upper arm** (world down).

| Item | Value |
|---|---|
| J2 axis | x = 66.5, z = 0 (`P.ELBOW_OFFSET`) |
| J2 plates' round end | r 32.5 (`links.R_LOBE`) about the J2 axis over \|y\| 27.5 .. 33.5; chamfered to r 30.5 at \|y\| 35.5 |
| `rs10p_j2` | r 28.5 about the J2 axis, y -31.05 .. 29.55 |
| `wrist_j5_bracket` | \|x\| <= 28.5, \|y\| <= 33.05, down to z = -81; corner of its floor at (28.5, -36.5) .. (24, -41) |
| `forearm_body`, `forearm_lid` | \|x\| <= 24, z <= -41 |
| `turret_fork` | highest point x = 45.5 (at z near 0); over z 20 .. 25 x >= 60.1; over z 25 .. 39 x >= 84.5 |
| `q5 > 0` | tool down: `Rot(0, q5, 0)` turns +Z toward +X |

Baseline volumes: scratch file `before.txt` (path given in the dispatch), written by `volumes.py` there.

## Design figures (set in this plan; A2, A3, A6 of the requirement)

**Tabs.** A point of the carrier at (x, z) with |y| < 34.55 goes to x' = z at `q5 = 90`, beside the forearm (|x| <= 24). So every point of a tab's foot has z >= 24 + `RUN_CLEAR` = 25.5, and is at least 50 mm from the J5 axis so it passes the bracket's floor corner (47.5 mm out). The foot is therefore a hook on the front of the J2 plate's round end, 52 to 73 deg forward of its top (about 12 mm of arc, 5.5 mm wide), not a pad on top of it. Expected: `q5` clear from -90 to +90 in the home pose, 1.5 mm from the forearm at +90, and cutting into it a few degrees past +90.

| Name | Value | Meaning |
|---|---|---|
| `TAB_Z0` | `K.UA_HW + P.RUN_CLEAR` = 25.5 | foot's edge nearest the J5 axis, along the tool axis |
| `TAB_X0`, `TAB_X1` | 43.0, 57.0 | foot, toward the upper arm |
| `TAB_ROOT_X`, `TAB_ROOT_Z` | 12.0, 12.0 | lower inner corner of the strut, inside the leg |
| `TAB_FOOT_Y` | `K.UA_SEAT + 0.5` = 28.0 | foot's inner face |
| top | `zb1` (bridge's top face) | level with the bridge, so strut and foot lie on the bed (carrier is printed bridge down) |

**Ring.** Band r 28.5 .. 30.5, y -13 .. +13 (shrouds start at 16.1; bracket floor is 3.0 under the barrel; wall fillets start at |y| 23). Pad on +X: out to r = bridge underside - `RUN_CLEAR` = 39.0, |z| <= 8 either side of the J5 axis, cut by the J2 motor's barrel (r 28.5 about x = 66.5), so it is 9.5 thick on the centreline. Frame L4 (J5 axis at z = `P.J4_TO_J5`).

## Files

| File | Change |
|---|---|
| `params.py` | `J6_GAP_TO_J5`, comments |
| `parts/wrist.py` | constants, `_rest_tabs()`, `j6_carrier()`, `j5_rest_ring()`, `j5_bracket_parts()`, docstring |
| `checks/rest_stop_check.py`, `checks/j5_sweep_check.py` | new |
| `checks/rest_contact.py` | docstring |
| `checks/loads.py` | TPU density for the ring |
| `export/export_wrist.py`, `export/export_arm.py` | ring STL; material note |
| `exports/*`, `checks/*.txt` | written again |
| `DESIGN_NOTES.md` | entry, "Open" items |

Blast radius: `J6_GAP_TO_J5` sets `J6_FACE_Z`, so frame L6, the J6 motor, gripper joint, D405 mount and gripper all move 8.5 mm out along the tool axis; `J5_AXIS_TO_RAIL`, reach and `loads.py` follow. `j5_bracket_parts()` gains a second entry: grep for callers that index it (`j5_bracket_parts()[0]`, `dict(...)`) in `checks/`, `views/`, `export/` and fix any that assume one part.

---

### Task 1: Failing checks

**Files:**
- Create: `checks/rest_stop_check.py`, `checks/j5_sweep_check.py`

- [ ] **Step 1: `checks/rest_stop_check.py`**

```python
"""Rest stops at the wrist (owner, 2026-12-13). Writes rest_stop_check.txt.

- wrist_j6_carrier and wrist_j5_rest_ring are each one valid solid;
- the ring, seated, cuts into neither the J5 motor nor the bracket;
- rest pose: both tabs of the carrier touch their J2 plate (0 mm, no overlap); with q5 one degree toward tool-up
  they are clear, one degree toward tool-down they cut in (q5 > 0 is tool-down: params.frames turns +Z toward +X);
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
PLATES = ("upper_arm_plate_j2_motor", "upper_arm_plate_j2_pivot")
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

out.append("tabs on the J2 plates, rest pose (gap mm / overlap mm3):")
for q5, want in ((-1, "clear"), (0, "touch"), (1, "cut")):
    by = parts_at(q5=q5)
    for plate in PLATES:
        gap, cut = gap_cut(by[CARRIER], by[plate])
        expect(verdict(gap, cut, want), f"q5 {q5:3d}: {CARRIER} ~ {plate}: {gap:.3f} / {cut:.2f} (wanted: {want})")

out.append("ring's pad on the J2 motor, rest pose (gap mm / overlap mm3):")
for q3, want in ((179, "clear"), (180, "touch"), (181, "cut")):
    by = parts_at(q3=q3)
    if RING not in by:
        expect(False, f"q3 {q3}: {RING}: no such part")
        continue
    gap, cut = gap_cut(by[RING], by["rs10p_j2"])
    expect(verdict(gap, cut, want), f"q3 {q3}: {RING} ~ rs10p_j2: {gap:.3f} / {cut:.2f} (wanted: {want})")

out.append(f"FAILURES: {fails}")
print("\n".join(out))
open("checks/rest_stop_check.txt", "w").write("\n".join(out) + "\n")
sys.exit(1 if fails else 0)
```

- [ ] **Step 2: `checks/j5_sweep_check.py`**

```python
"""J5 turned through its range: everything on J5's output against everything that is not, and a mated plug on J5's
upper port against the carrier. Writes j5_sweep_check.txt.

The plug is a box (owner's assumed size, not measured; no cable): 2 x PLUG_HALF_W across, as long as the shroud,
J5_PLUG_H off the barrel, on the port that points along the tool axis at q5 = 0.
Wanted: home pose clear over q5 = -90 .. 90; rest pose clear over q5 = -90 .. 0 (the tabs stop it at 0, see
rest_stop_check.py); the plug at least RUN_CLEAR from the carrier at every angle.
"""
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
WANTED = {"home": (-90, 90), "rest": (-90, 0)}
CUT = 0.5  # mm3, as arm.check_clashes
out, fails = [], 0

# Mated plug on J5's upper port, in the wrist frame L4 (it stays with J5's body).
y_a, y_b = wrist.Y_NEG - RS00.CONNECTOR_SHROUD_Z_MAX, wrist.Y_NEG - RS00.CONNECTOR_SHROUD_Z_MIN
PLUG = Pos(0, (y_a + y_b) / 2, P.J4_TO_J5 + P.RS00_R + P.J5_PLUG_H / 2) * Box(2 * P.PLUG_HALF_W, y_b - y_a, P.J5_PLUG_H)
out.append(f"plug box on J5's upper port: {2 * P.PLUG_HALF_W:.0f} x {y_b - y_a:.1f} x {P.J5_PLUG_H:.0f} mm, y {y_a:.1f} .. {y_b:.1f}, out to {P.RS00_R + P.J5_PLUG_H:.1f} mm from the J5 axis")

for pose, (lo, hi) in WANTED.items():
    rows, plug_gap, plug_at = {}, 1e9, None
    for q5 in range(-FAR, FAR + 1, STEP):
        P.POSES["_sweep"] = dict(P.POSES[pose], q5=q5)
        parts = arm.build_motors("_sweep") + arm.build_links("_sweep")
        plug = arm.link_frame("w4", "_sweep") * PLUG
        del P.POSES["_sweep"]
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
        rows[q5] = found
        carrier = next(p for p in parts if p.label == "wrist_j6_carrier")
        d = plug.distance_to(carrier)
        if d < plug_gap:
            plug_gap, plug_at = d, q5
    clear = [q for q, f in rows.items() if not f]
    out.append(f"pose {pose}, q5 = {-FAR} .. {FAR} in {STEP} deg steps: clear at {clear[0] if clear else '-'} .. {clear[-1] if clear else '-'} ({len(clear)} of {len(rows)} steps)")
    for q5, found in rows.items():
        if found:
            out.append(f"   q5 {q5:4d}: " + "; ".join(found))
    bad = [q for q in range(lo, hi + 1, STEP) if rows[q]]
    ok = not bad
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} pose {pose}: wanted clear over {lo} .. {hi}" + ("" if ok else f"; cut at {bad}"))
    ok = plug_gap >= P.RUN_CLEAR - 1e-6
    fails += 0 if ok else 1
    out.append(f"{'ok  ' if ok else 'FAIL'} pose {pose}: plug box to wrist_j6_carrier, least {plug_gap:.2f} mm at q5 = {plug_at} (at least {P.RUN_CLEAR})")

out.append(f"FAILURES: {fails}")
print("\n".join(out))
open("checks/j5_sweep_check.txt", "w").write("\n".join(out) + "\n")
sys.exit(1 if fails else 0)
```

- [ ] **Step 3: Run both on the unchanged parts; they must fail**

Run: `RUN checks/rest_stop_check.py; echo exit=$?` — Expected: exit 1; "no such part" for the ring; tabs `FAIL` at q5 0 and 1 (gap about 12 mm).
Run: `RUN checks/j5_sweep_check.py; echo exit=$?` — Expected: exit 1 on the plug line (the plug box cuts the bridge: gap 0.00). **Keep this output** (copy `checks/j5_sweep_check.txt` to the scratch directory as `j5_sweep_before.txt`): its "clear at" lines are today's q5 range, which R5 compares against.
If the home pose is not clear over -90 .. 90 on main for a reason other than the plug, that is a finding about main: record it, do not change the check.

- [ ] **Step 4: Commit**

```bash
git checkout -- checks/ 2>/dev/null; git status --short   # no .txt records from the failing runs
git add checks/rest_stop_check.py checks/j5_sweep_check.py docs/changes/2026-12-13-rest-stops-requirement.md docs/changes/2026-12-13-rest-stops-plan.md
git commit -m "Requirement, plan and failing checks: rest tabs on the J6 carrier, TPU ring on J5, carrier bridge 12 mm off the J5 barrel (owner, 2026-12-13)"
```

(The two new `.txt` records are untracked; delete them before committing: `rm -f checks/rest_stop_check.txt checks/j5_sweep_check.txt`.)

---

### Task 2: Raise the bridge

**Files:**
- Modify: `params.py:112-117`, `:146`

- [ ] **Step 1: `params.py`**

```python
# --- J6: EL05 tool roll, in line, right after the J5 barrel.
# Between the J5 barrel and J6's rear cap: 12 mm of air (owner, 2026-12-13: a bent XT30 (2+2) plug on J5's upper port,
# J5_PLUG_H = 10 off the barrel, passes under the bridge at every q5; 3.5 before, and nothing could be plugged there)
# and the 6 mm bridge of the carrier that J6's rear cap bolts to.
J6_BRIDGE_T = 6.0
J6_GAP_TO_J5 = 12.0 + J6_BRIDGE_T  # 18.0 (9.5 before)
J6_FACE_Z = RS00_R + J6_GAP_TO_J5 + EL05_BODY_L  # 90.5 along the tool axis from J5 (82.0 before)
```

and the comment on `J5_AXIS_TO_RAIL`: `# 158.4`.

- [ ] **Step 2: Run**

Run: `RUN checks/j5_sweep_check.py; echo exit=$?`
Expected: exit 0; plug box to carrier 2.00 mm; home clear over -90 .. 90. If the plug gap is under 1.5, find which face of the carrier is nearest (fillet, screw seat) and report it; do not shrink the plug box.

- [ ] **Step 3: Commit**

```bash
git add params.py checks/j5_sweep_check.txt
git commit -m "Carrier bridge 12 mm off the J5 barrel (owner, 2026-12-13): J6_GAP_TO_J5 18.0 (was 9.5), J6_FACE_Z 90.5. j5_sweep_check: <FAILURES line, plug gap>; other checks not yet run"
```

---

### Task 3: Rest tabs on the carrier

**Files:**
- Modify: `parts/wrist.py` (constants after `J6_SEAT_R`; new `_rest_tabs()` before `j6_carrier()`; one line in `j6_carrier()`)

- [ ] **Step 1: Constants**

```python
# Rest tabs (owner, 2026-12-13): a strut off each leg, toward the upper arm (+X), with a foot stepped in onto the J2 plate.
# In the rest pose the J2 axis is at x = ELBOW_OFFSET, z = 0 of this frame, and the foot hooks the front of the plate's
# round end (links.R_LOBE), so the tool's weight (q5 > 0) presses it on. Every point of the foot, which is inside the
# bracket's width, is TAB_Z0 or more along the tool axis: at q5 = 90 it lies beside the forearm body, RUN_CLEAR off it.
TAB_Z0 = K.UA_HW + P.RUN_CLEAR  # 25.5
TAB_X0, TAB_X1 = 43.0, 57.0  # foot; its corner nearest the J5 axis is 50 mm out, the bracket floor's corner 47.5
TAB_ROOT_X, TAB_ROOT_Z = 12.0, 12.0  # the strut's lower inner corner, inside the leg
TAB_FOOT_Y = K.UA_SEAT + 0.5  # 28.0: the foot's inner face; the plate's round end is full height over |y| 27.5 .. 33.5
```

- [ ] **Step 2: `_rest_tabs()`**

```python
def _rest_tabs(zb1):
    """The two rest tabs of j6_carrier (J5 output frame), up to the bridge's top face zb1 so they lie on the bed with it."""
    strut = Polygon((TAB_ROOT_X, TAB_ROOT_Z), (TAB_X0, TAB_Z0), (TAB_X1, TAB_Z0), (TAB_X1, zb1), (TAB_ROOT_X, zb1), align=None)
    foot = Polygon((TAB_X0, TAB_Z0), (TAB_X1, TAB_Z0), (TAB_X1, zb1), (TAB_X0, zb1), align=None)
    d = 6.0 * math.sqrt(2)  # the legs' 45 deg outside corner, carried along the strut
    tabs = None
    for y_in, s in ((CA_Y_NEG, -1), (CA_Y_POS, 1)):
        tab = K._prism(strut, y_in, y_in + s * LEG_T) + K._prism(foot, s * TAB_FOOT_Y, y_in)
        tab = tab - Pos(TAB_X1 / 2, y_in + s * LEG_T, zb1) * Rot(45, 0, 0) * Box(TAB_X1 + 2, d, d)
        tabs = tab if tabs is None else tabs + tab
    # The J2 plates' round end in the rest pose: the feet's contact face. Cut over the struts' width too, which leaves
    # them 1 mm or more off the plates' chamfer.
    return tabs - K._cyl_y(K.R_LOBE, y_lo_hi := CA_Y_NEG - LEG_T - 1, -y_lo_hi, P.ELBOW_OFFSET, 0.0)
```

Write the last line without the walrus (`y = CA_Y_POS + LEG_T + 1; return tabs - K._cyl_y(K.R_LOBE, -y, y, P.ELBOW_OFFSET, 0.0)`).
`K._prism` takes an (x, z) sketch; check each prism's bounding box once (x 12 .. 57, z 12 .. zb1, the y range asked for). If a prism comes out mirrored in z, the polygon's winding is the cause: reverse the point order.

- [ ] **Step 3: Join them in `j6_carrier()`**

After the `K._round_corners(...)` line (so the corner at (+CA_X, zb1) is not rounded into the strut):

```python
    part = part + _rest_tabs(zb1)
```

Give `j6_carrier()` a docstring:

```python
    """U on J5's output: a leg each side of the bracket, the bridge J6's rear cap bolts to, and a rest tab on each leg
    (_rest_tabs). Frame: J5 axis along Y through the origin, tool axis +Z. Printed bridge down."""
```

- [ ] **Step 4: Run**

Run: `RUN checks/rest_stop_check.py; echo exit=$?`
Expected: still exit 1 for the ring only; carrier one valid solid; the six tab lines `ok` (q5 -1 clear, 0 touch at 0.000 / 0.00, +1 cut).
Run: `RUN checks/j5_sweep_check.py; echo exit=$?`
Expected: exit 0; home clear over -90 .. 90; rest clear over -90 .. 0 and cutting the J2 plates from +5.
**R5 gate:** if home is not clear over -90 .. 90 because of the tabs, stop here, do not change the tab's figures, and report the angles and parts.

- [ ] **Step 5: Commit**

```bash
git add parts/wrist.py checks/j5_sweep_check.txt
git commit -m "Rest tabs on wrist_j6_carrier (owner, 2026-12-13): a strut off each leg, foot hooked on the J2 plate's round end. rest_stop_check tabs: <lines>; j5_sweep_check: <FAILURES line>; ring not yet drawn"
```

---

### Task 4: TPU ring on J5

**Files:**
- Modify: `parts/wrist.py` (constants; `j5_rest_ring()` after `j5_bracket()`; `j5_bracket_parts()`; module docstring step 2)
- Modify: `checks/loads.py` (`part_mass`)

- [ ] **Step 1: Constants (after the bracket's)**

```python
# Rest ring (owner, 2026-12-13): TPU, slid onto the J5 motor's barrel before the motor goes into the bracket. A thin band
# with one pad that lands on the J2 motor's barrel when the forearm is folded onto the upper arm (q3 = 180), so the
# forearm lies level. Nothing keys it: it is turned by hand until the pad faces the upper arm (+X at q4 = 0).
RING_T = 2.0  # band; the bracket's floor is SADDLE = 3.0 under the barrel
RING_HALF_W = 13.0  # y -13 .. 13: the plug shrouds start at y = 16.1
RING_PAD_HALF = 8.0  # the pad's half width, along the forearm
```

- [ ] **Step 2: `j5_rest_ring()`**

```python
def j5_rest_ring():
    """TPU ring on the J5 barrel, in the wrist frame L4 (J5 axis along Y at z = J4_TO_J5). Its pad, on +X, reaches the J2
    motor's barrel in the rest pose (ELBOW_OFFSET away) and stops RUN_CLEAR short of the carrier bridge's underside."""
    a, w = P.J4_TO_J5, RING_HALF_W
    r_pad = P.J6_FACE_Z - P.EL05_BODY_L - P.J6_BRIDGE_T - P.RUN_CLEAR  # 39.0
    pad = K._cyl_y(r_pad, -w, w, 0, a) & (Pos(r_pad / 2, 0, a) * Box(r_pad, 2 * w, 2 * RING_PAD_HALF))
    part = K._cyl_y(P.RS00_R + RING_T, -w, w, 0, a) + pad
    part = part - K._cyl_y(P.RS00_R, -w - 1, w + 1, 0, a)  # the J5 barrel
    return part - K._cyl_y(P.RS10P_R, -w - 1, w + 1, P.ELBOW_OFFSET, a)  # the J2 motor's barrel in the rest pose
```

- [ ] **Step 3: `j5_bracket_parts()`**

```python
    return [
        ("wrist_j5_bracket", j5_bracket(), "DarkOrange"),
        ("wrist_j5_rest_ring", j5_rest_ring(), "Black"),  # TPU; on the J5 motor, which is fixed to the bracket
    ]
```

Module docstring, step 2: prepend "Slide the TPU rest ring onto the J5 barrel, pad toward the lid side (+X);".
Then `grep -rn "j5_bracket_parts" --include=*.py .` and fix callers that assume one part.

- [ ] **Step 4: `checks/loads.py`**

Add `TPU = 1.21e-6  # kg / mm3, printed solid` beside `PETG`, and in `part_mass` before the final return:

```python
    if label == "wrist_j5_rest_ring":
        return shape.volume * TPU
```

- [ ] **Step 5: Run**

Run: `RUN checks/rest_stop_check.py; echo exit=$?` — Expected: exit 0, `FAILURES: 0`; ring one valid solid; ring ~ rs00_j5 gap 0.000 overlap 0.00; ring ~ bracket gap about 1.0; q3 179 clear, 180 touch, 181 cut.
Run: `RUN checks/j5_sweep_check.py; echo exit=$?` — Expected: exit 0 (the ring is in the fixed set; bridge passes 1.5 mm over the pad).
If a touching pair reports a sliver of overlap between 0.01 and 0.5 mm3, print the sliver's bounding box and report it; do not raise `CUT`.

- [ ] **Step 6: Commit**

```bash
git add parts/wrist.py checks/loads.py checks/rest_stop_check.txt checks/j5_sweep_check.txt
git commit -m "TPU rest ring on the J5 barrel (owner, 2026-12-13): wrist_j5_rest_ring, 2 mm band, 9.5 mm pad onto the J2 motor. rest_stop_check: <FAILURES line>; j5_sweep_check: <FAILURES line>; other checks not yet run"
```

---

### Task 5: Exports

**Files:**
- Modify: `export/export_wrist.py`, `export/export_arm.py`

- [ ] **Step 1: `export_wrist.py`** — add to `jobs`:

```python
    "wrist_j5_rest_ring": (wrist.j5_rest_ring(), Rot(90, 0, 0)),  # TPU; axis upright (not the owner's choice)
```

- [ ] **Step 2: `export_arm.py`** — the closing line becomes:

```python
out.append(f"{len(shape_of)} STLs; the wrist's, but for the pivot sleeve, are written by export/export_wrist.py (wrist_j5_rest_ring.stl is TPU; every other print PETG)")
```

Exports are run in Task 6.

---

### Task 6: Full verification, exports, records

- [ ] **Step 1: Clash list** — `RUN arm.py; echo exit=$?`. Expected: 0 clashes over 7 poses; `J5 axis -> rail seat 158.4`, `J5 axis -> fingertips 246.1`.

- [ ] **Step 2: Every check**

```bash
for f in checks/*.py; do PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. ~/.fluentcad/venv/bin/python $f > <scratch>/$(basename $f).log 2>&1; echo "$f exit=$?"; done
```

Expected: 17 scripts, all exit 0. Then read, do not assume:
- `grep -E "FAIL|FAILURES|CLASH" checks/*.txt`
- `git diff --stat checks/` and read every changed record. Report each figure that moved. In particular: `rest_contact.txt` (0.00 pairs expected: carrier ~ J2 plates, ring ~ rs10p_j2), `j2_stop_check.txt` and `j2_range_check.txt` (the tabs' struts share the fork walls' width: list every new gap under `RUN_CLEAR` or overlap, with the angles), `j6_sweep_check.txt`, `d405_check.txt`, `fastener_check.txt` (BOM lines unchanged against `git show main:checks/fastener_check.txt`), `loads.txt` (moving mass, J2 / J3 / J5 holding torque, payload at reach: before and after).

- [ ] **Step 3: Volumes (R7)** — `RUN <scratch>/volumes.py <scratch>/after.txt; diff <scratch>/before.txt <scratch>/after.txt`. Expected to differ: `wrist_j6_carrier`, new `wrist_j5_rest_ring`. Any other label is reported with both volumes.

- [ ] **Step 4: Exports** — `RUN export/export_wrist.py; echo exit=$?` and `RUN export/export_arm.py; echo exit=$?`. Expected: both exit 0; `exports/stl/wrist_j5_rest_ring.stl` and `wrist_j6_carrier.stl` written, `arm_home.step` written with one more solid than on main. `git status --short exports/` lists what changed; an STL of a part that R7 says did not change but whose bytes did is reported.

- [ ] **Step 5: Stale figures (R10)**

```bash
grep -n -E "82\.0|149\.9|237\.6|3\.5 mm of air|lands on the upper arm's shoulder plate" params.py parts/*.py checks/*.py export/*.py views/*.py arm.py
```

Correct comments that describe the current design; leave dated history. `checks/rest_contact.py` docstring becomes:

```python
"""How close does the folded forearm end come to the shoulder? Writes rest_contact.txt.

Since 2026-12-13 two contacts hold the rest pose: the TPU ring on J5 lands on the J2 motor (the elbow's fold stop) and
the J6 carrier's tabs land on the J2 plates (rest_stop_check.py checks both). This lists the smallest gap between
every part beyond the elbow and every part at the shoulder, in the 'rest' pose.
"""
```

- [ ] **Step 6: `DESIGN_NOTES.md` entry** — dated 2026-12-13, after the last dated entry, in the file's manner: owner decisions D1 to D4; the parameter before and after; the tab's and ring's figures and why the foot is a hook forward of z = 25.5 (q5 = 90 beside the forearm); built results (check lines, volumes, loads before / after, q5 range before / after from the two sweep records); what is not done: nothing sized or load-checked, TPU squash not modelled, ring not keyed, no cable modelled, renders and README not regenerated (README's 237.6 mm and "about 670 mm" are stale), `BOM.md` untouched, nothing printed. In "Open": the rest-contact item and the "J5's other plug" item are updated to say what now holds, and what remains open (cable route to J6 and the gripper motor).

- [ ] **Step 7: Review and commit**

Strictly follow the implementer's subagents workflow (regression, sanitation, vulnerability reviewers) before committing.

```bash
git add -A export exports checks DESIGN_NOTES.md params.py parts
git commit -m "<what changed>; <arm.py clash count>; <checks run and their failure counts>; <exports written>; renders and README not regenerated"
```

The commit message states only what was run on this tree, with the figures read from the records.

---

## Requirement coverage

| Req | Task |
|---|---|
| R1 | 1 (check), 2 |
| R2 | 1 (check), 3 |
| R3 | 1 (check), 4 |
| R4 | 1 (check), 3, 4 |
| R5 | 1 (baseline), 3.4, 4.5 |
| R6 | 6.1, 6.2 |
| R7 | 6.3 |
| R8 | 6.2 |
| R9 | 5, 6.4 |
| R10 | 2, 6.5, 6.6 |
