# One Link Body, Level J5 Bracket Walls: Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `forearm_body` / `forearm_lid` become the same solids as `upper_arm_body` / `upper_arm_lid` (41 .. 179 on their links), and `wrist_j5_bracket` loses the line and notches where its legs meet its walls.

**Architecture:** Three parameter changes (`links.J4_JOINT_T` 7.0, `params.WRIST_FLOOR_T` 9.5, `params.J5_STATOR_Y` -25.55) and one geometry fix in `wrist.j5_bracket()` (bevel fill over the legs' width). Everything else follows from the parameters. Two checks gain lines that fail on main first.

**Tech Stack:** Python 3.13, build123d 0.12. Run every script from the worktree root as
`PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. ~/.fluentcad/venv/bin/python <script>` (`fluentcad-py` is not on PATH on this machine). Below this is written `RUN <script>`.

Requirement: `docs/changes/2026-12-09-link-body-same-requirement.md` (R1 to R8). Worktree: `.worktree/link-body-same`, branch `link-body-same`, base `main` 111e32e.

Figures in this plan marked "expected" are arithmetic from the code, not from a build. If a build gives another figure, record the built figure and say so; do not adjust a check to make it pass.

---

## Files

| File | Change |
|---|---|
| `params.py` | `WRIST_FLOOR_T`, `J5_STATOR_Y`, comments |
| `parts/links.py` | `J4_JOINT_T`, comments |
| `parts/wrist.py` | zero-length chamfer guard, bevel fill, comments |
| `checks/body_check.py` | R1 comparison |
| `checks/assembly_check.py` | R3 probe, exit code |
| `export/export_arm.py` | `SAME`, `LID_UP` |
| `exports/stl/*`, `exports/step/arm_home.step`, `exports/export_arm.txt`, `checks/*.txt` | written again |
| `DESIGN_NOTES.md` | entry |

Blast radius: `J5_STATOR_Y` places the J5 motor (`params.j5_motor_at`), and through `wrist.Y_NEG` the bracket walls, carrier legs, spacer, pivot sleeve, 608 boss and plug slot; `checks/spacer_fit_check.py`, `assembly_check.py`, `j4_elbow_check.py` read it. `links.FA_SEAT` reads it and is used nowhere. `WRIST_FLOOR_T` moves frame L4 (`WRIST_BASE_Z`) and with it everything from the wrist outward along the forearm by -1.5 mm relative to the body's end; J5's axis does not move. `J4_JOINT_T` moves the forearm body's lower end and `roll_end_rotor`'s grip.

---

### Task 1: Baseline volumes

**Files:**
- Create (scratch, not committed): `/tmp/link-body-same/volumes.py`

- [ ] **Step 1: Write the volume lister**

```python
"""Volume of every printed part of the arm at home, one line each: label volume."""
import sys

import arm

rows = {}
for shape in arm.build_links("home"):
    rows.setdefault(shape.label, []).append(shape.volume)
with open(sys.argv[1], "w") as fh:
    for label in sorted(rows):
        for v in rows[label]:
            fh.write(f"{label} {v:.2f}\n")
print(len(rows), "labels")
```

- [ ] **Step 2: Run it on the unchanged tree**

Run: `RUN /tmp/link-body-same/volumes.py /tmp/link-body-same/before.txt`
Expected: a count of labels; `before.txt` has `upper_arm_body 126904.26` and `forearm_body 127225.18`.
If `arm.build_links` does not return labelled shapes with `.volume`, read `arm.py:133` and adapt the loop; keep the output format.

---

### Task 2: Failing checks

**Files:**
- Modify: `checks/body_check.py` (before the `out.append(f"FAILURES: {fails}")` line)
- Modify: `checks/assembly_check.py` (before `path = "checks/assembly_check.txt"`)

- [ ] **Step 1: Add the R1 comparison to `checks/body_check.py`**

```python
# The two bodies are one print, as are the two lids (owner, 2026-12-11): each is drawn at 41 .. 179 along its own link.
def _vol(shape):
    return 0.0 if shape is None else sum(s.volume for s in shape.solids())


for kind in ("body", "lid"):
    ua_s, fa_s = ua_parts[f"upper_arm_{kind}"], fa_parts[f"forearm_{kind}"]
    apart = _vol(ua_s - fa_s) + _vol(fa_s - ua_s)
    expect(
        abs(ua_s.volume - fa_s.volume) < 0.01 and apart < 0.01,
        f"upper_arm_{kind} and forearm_{kind} are the same solid: volumes {ua_s.volume:.2f} / {fa_s.volume:.2f}, not shared {apart:.3f} mm3 (under 0.01)",
    )
```

- [ ] **Step 2: Add the R3 probe to `checks/assembly_check.py`**

Add `import sys` and `from build123d import Vector` to the imports (keep `Pos, Rot`). Then:

```python
# Legs and walls level (owner, 2026-12-09): over the legs' width the bracket's outer skin is one plane at |y| = BR_LEG_OUT
# from the legs up into the walls: no step or chamfer at z = 0, no pocket at the legs' top corners.
fails = 0
out.append("-- wrist_j5_bracket outer skin over the legs' width, wanted |y| = %.3f" % wrist.BR_LEG_OUT)
for s, side in ((-1, "-Y"), (1, "+Y")):
    for x, z in ((0.0, -2.0), (0.0, 0.25), (0.0, 0.75), (20.0, 0.75), (23.9, 1.15), (-23.9, 1.15), (23.9, 3.0), (0.0, 6.0)):
        inside = bracket.is_inside(Vector(x, s * (wrist.BR_LEG_OUT - 0.02), z))
        outside = not bracket.is_inside(Vector(x, s * (wrist.BR_LEG_OUT + 0.02), z))
        ok = inside and outside
        fails += 0 if ok else 1
        out.append(f"{'ok  ' if ok else 'FAIL'} {side} x={x:6.1f} z={z:5.2f}: solid 0.02 inside the plane={inside}, air 0.02 outside it={outside}")
out.append(f"FAILURES: {fails}")
```

and after the file is written, as the script's last line:

```python
sys.exit(1 if fails else 0)
```

- [ ] **Step 3: Run both; they must fail**

Run: `RUN checks/body_check.py; echo exit=$?` — Expected: exit 1, two `FAIL` lines (volumes 126904.26 / 127225.18 and 18498.11 / 18576.11).
Run: `RUN checks/assembly_check.py; echo exit=$?; grep -c FAIL checks/assembly_check.txt` — Expected: exit 1; -Y fails at z >= 0.25 (wall at 32.55), +Y fails at z >= 0.25 (wall at 33.55).
If a point at z = -2.0 fails, the probe is wrong, not the part: stop and fix the probe.

- [ ] **Step 4: Commit**

```bash
git add checks/body_check.py checks/assembly_check.py docs/changes/2026-12-09-link-body-same-requirement.md docs/changes/2026-12-09-link-body-same-plan.md
git commit -m "Requirement, plan and failing checks: one link body (41 .. 179 on both links), J5 bracket walls level with its legs (owner, 2026-12-09 / 12-11)"
```

Do not `git add` the `.txt` records written by the failing runs: `git checkout checks/body_check.txt checks/assembly_check.txt`.

---

### Task 3: Same body on both links

**Files:**
- Modify: `parts/links.py:622`, `:927`
- Modify: `params.py:81-83`

- [ ] **Step 1: `parts/links.py`**

Line 622 becomes:

```python
J4_JOINT_T = 7.0  # plate of the turning body's J4 end piece (owner, 2026-12-11: 7, so the body starts 41 mm from J3 as the upper arm's does from J2; 3.8 mm under the six rotor screws' heads. 8 from 2026-12-02 (4.8 under), 6 before (2.8))
```

Docstring of `_fa_body_z()` becomes:

```python
    """Forearm body: its lower end (41.0, on the J4 end piece's plate) and its upper end (179.0: the J5 bracket's floor sits on it). The upper arm's body is 41 .. 179 too: one print."""
```

- [ ] **Step 2: `params.py`**

```python
WRIST_FLOOR_T = J5_PLUG_H - SADDLE + 2.5  # 9.5 (owner, 2026-12-11; 8.0 before: + 1.0). The plug's head stops 2.5 mm short of the body's end
J4_TO_J5 = WRIST_FLOOR_T + SADDLE + RS00_R  # 41.0, wrist frame L4 (the body's end) -> J5 axis
WRIST_BASE_Z = FOREARM_L - J4_TO_J5  # 179.0 along the forearm from J3: origin of L4, and the turning body's upper end
```

Also correct the comment block above line 80 where it says "plus 1 mm" to "plus 2.5 mm".

- [ ] **Step 3: Run the body check**

Run: `RUN checks/body_check.py; echo exit=$?`
Expected: exit 0, `FAILURES: 0`, both "same solid" lines `ok` with volumes 126904.26 and 18498.11.
If "not shared" is above 0.01 with equal volumes, the two bodies differ in their seats: print `(ua_s - fa_s)` bounding boxes, find which feature differs, report it. Do not loosen the tolerance.

- [ ] **Step 4: Commit**

```bash
git add parts/links.py params.py checks/body_check.txt
git commit -m "Forearm body 41 .. 179 from J3, the upper arm's body (owner, 2026-12-11): J4 end plate 7 (was 8), J5 bracket floor 9.5 (was 8). body_check: <FAILURES line>; other checks not yet run"
```

---

### Task 4: J5 centred, walls level with legs, notch filled

**Files:**
- Modify: `params.py:108-109`
- Modify: `parts/wrist.py:23-24`, `:29`, `:51-52`, in `j5_bracket()` the `cn, cp` line and the bevel-fill loop, `:182`
- Modify: `parts/links.py:142` (comment only)

- [ ] **Step 1: `params.py`**

```python
# --- J5: RS00 wrist pitch, across the forearm, 51.1 mm body centred on Y = 0 as J2 / J3 (owner, 2026-12-09; was overall length with the rotor centred, -25.05), rotor on -Y
J5_STATOR_Y = -RS00_BODY_L / 2.0  # -25.55
```

- [ ] **Step 2: `parts/wrist.py` comments and values that follow**

```python
Y_NEG = P.J5_STATOR_Y  # -25.55, J5 stator front face (the output side)
Y_POS = Y_NEG + P.RS00_BODY_L  # +25.55, J5 rear cap
```

Line 29 becomes:

```python
# J5's body is centred (owner, 2026-12-09), so both walls' outer faces are at 33.05, level with the legs under them.
```

```python
CA_Y_NEG = Y_NEG - WALL_T - CA_GAP  # -34.55, inner face of the drive leg
CA_Y_POS = Y_POS + WALL_POS_T + CA_GAP  # +34.55, inner face of the bearing leg
```

Line 182 comment: `# 22.4: far edge of the plug's shroud (y_a = 16.1)` — print `y_b` once to confirm before writing the figure.
`parts/links.py:142` comment: `25.05` to `25.55`.

- [ ] **Step 3: Guard the zero-length chamfers in `j5_bracket()`**

`-BR_LEG_OUT - y_out` and `yp_out - BR_LEG_OUT` are now 0 up to rounding; a 1e-15 chamfer must not enter the polygon. Replace the `cn, cp = ...` line with:

```python
    cn, cp = (v if v > 1e-6 else 0.0 for v in (-BR_LEG_OUT - y_out, yp_out - BR_LEG_OUT))
```

- [ ] **Step 4: Fill the bevel over the legs' whole width**

Replace the loop

```python
    for wall in (y_out, yp_out):
        sgn = 1 if wall > 0 else -1
        part = part + Pos(0, wall - sgn * c / 2, z0 + c / 2) * Box(2 * K.J4_JOINT_X, c, c)
```

with (comment above it extended):

```python
    # Over the legs' width the walls' outer layer is the unbevelled outline up to 2c: that fills the lower bevel (the V groove
    # across the top of each leg) and the end of the slanted foot edge's bevel, which reached 0.41 mm inside the legs' width
    # above it and left a pocket at each leg's top corner (owner, 2026-12-09).
    for wall in (y_out, yp_out):
        sgn = 1 if wall > 0 else -1
        part = part + (K._prism(outline, wall - sgn * c, wall) & (Pos(0, wall - sgn * c / 2, z0 + c) * Box(2 * K.J4_JOINT_X, c, 2 * c)))
```

- [ ] **Step 5: Run the bracket probe**

Run: `RUN checks/assembly_check.py; echo exit=$?; grep -E "FAIL|FAILURES|Y extent" checks/assembly_check.txt`
Expected: exit 0, `FAILURES: 0`, motor Y extent -26.55 .. 25.55, bracket inner faces -25.55 .. 25.55; the motor / carrier / sleeve overlap rows at dz = 0 as on main (compare with `git show HEAD:checks/assembly_check.txt`).
Also print `wrist.j5_bracket().is_valid` and `len(.solids())`: True, 1.
If a probe point still fails: list the faces near it (centre, bounding box) as the 2026-12-09 probe did, find what cuts there, then fix that. One change at a time.

- [ ] **Step 6: Commit**

```bash
git add params.py parts/wrist.py parts/links.py checks/assembly_check.txt
git commit -m "J5 body centred on Y = 0 (owner, 2026-12-09): bracket walls at +/-33.05, level with the legs; bevel filled over the legs' width (no pocket at their top corners). assembly_check: <FAILURES line>; other checks not yet run"
```

---

### Task 5: One STL per pair

**Files:**
- Modify: `export/export_arm.py`

- [ ] **Step 1: `SAME` and `LID_UP`**

After the `rs00_thrust_spacer` line add:

```python
SAME["upper_arm_body"] = SAME["forearm_body"] = "link_body"  # links._body at 41 .. 179 on both links (owner, 2026-12-11)
SAME["upper_arm_lid"] = SAME["forearm_lid"] = "link_lid"
```

`LID_UP` is tested against the file name:

```python
LID_UP = ("link_body", "link_lid", "forearm_roll_end_j4")
```

- [ ] **Step 2: Remove the four old STLs**

```bash
git rm exports/stl/upper_arm_body.stl exports/stl/upper_arm_lid.stl exports/stl/forearm_body.stl exports/stl/forearm_lid.stl
```

Exports are run in Task 6, after the checks.

---

### Task 6: Full verification, exports, records

- [ ] **Step 1: Clash list**

Run: `RUN arm.py; echo exit=$?`
Expected: 0 clashes over 7 poses; `checks/skeleton_check.txt` shows `Wrist frame -> J5 axis : 41.0 mm`, the other five skeleton lengths unchanged (`git diff checks/skeleton_check.txt`), `forearm_body` and `forearm_lid` 138.0 long.

- [ ] **Step 2: Every check**

```bash
for f in checks/*.py; do PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. ~/.fluentcad/venv/bin/python $f > /tmp/link-body-same/$(basename $f).log 2>&1; echo "$f exit=$?"; done
```

Expected: 15 scripts, all exit 0. Then read, do not assume:
- `grep -E "FAIL|FAILURES" checks/*.txt`
- `grep roll_end_rotor checks/fastener_check.txt`: M3x16, tightened at most 5.0 mm in the rotor (4.3 expected), under-head ring ok.
- `git diff --stat checks/`: read every changed record; any figure that moved and is not explained by the three parameters is reported.
- BOM lines of `fastener_check.txt` unchanged against `git show main:checks/fastener_check.txt`.

A failing check is a finding: report it with its line; do not edit thresholds. Three failed fix attempts on one item: stop and report.

- [ ] **Step 3: Volumes after (R6)**

Run: `RUN /tmp/link-body-same/volumes.py /tmp/link-body-same/after.txt; diff /tmp/link-body-same/before.txt /tmp/link-body-same/after.txt`
Expected to differ: `forearm_body`, `forearm_lid`, `forearm_roll_end_j4`, `wrist_j5_bracket`, `wrist_j6_carrier`. Any other label in the diff is reported, with both volumes.

- [ ] **Step 4: Exports**

Run: `RUN export/export_arm.py; echo exit=$?` and `RUN export/export_wrist.py; echo exit=$?`
Expected: both exit 0; `exports/stl/link_body.stl` and `link_lid.stl` exist, counted x2 in `exports/export_arm.txt`; the four old names absent; `arm_home.step` written.

- [ ] **Step 5: Stale figures (R8)**

```bash
grep -n -E "138\.5|180\.5|39\.5|25\.05|26\.05|34\.05|35\.05" params.py parts/*.py checks/*.py export/*.py views/*.py README.md
```

Correct comments that describe the current design; leave dated history ("was ...") as it is.

- [ ] **Step 6: `DESIGN_NOTES.md` entry**

Dated 2026-12-11, under the last entry: what the owner decided (D1 to D3), the three parameters before and after, the built figures (volumes before / after of the five parts, rotor screw depth, plug-slot length, probe result), which checks ran with their FAILURES lines, exports written, and what was not done (renders, README, nothing printed).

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
| R1 | 2 (check), 3 |
| R2 | 3, 6.1 |
| R3 | 2 (check), 4 |
| R4 | 6.2 |
| R5 | 6.1, 6.2 |
| R6 | 1, 6.3 |
| R7 | 5, 6.4 |
| R8 | 3, 4, 6.5, 6.6 |
