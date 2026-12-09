# J2 / J3 pivot sleeve with collar: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `upper_arm_sleeve_j2` / `_j3` is one stepped part (7.9 mm pin, 12 mm x 1.5 mm collar); `upper_arm_ring_*` no longer exists.

**Architecture:** `links.pivot_sleeve()` draws the collar that `links.pivot_ring()` drew, then the pin, as one solid from the pivot plate's outside face to the clamp screw's seat. `pivot_ring()`, `PIVOT_SLEEVE_GAP` and the joint's `pull_in` are deleted. Every file that names the ring parts drops them.

**Tech stack:** Python 3.13, build123d 0.12. Run everything from the worktree root as `PYTHONPATH=. ~/.fluentcad/venv/bin/python <script>`.

Requirement: `docs/changes/2026-12-08-sleeve-collar-requirement.md` (D1, D2, A1 to A6).
Worktree: `.worktree/sleeve-collar`, branch `sleeve-collar`, base `main` 4da116b.

---

## Blast radius

- `upper_arm_sleeve_*` grows from 7.9 x 6.5 x 7.9 to 12.0 x 8.2 x 12.0 and now touches the pivot plate (it was drawn 0.2 mm off the ring). It occupies exactly the volume ring + gap + old sleeve did, so clearances to the fork, the elbow housing and the 608 pockets do not change.
- `ua_pivot_j2` / `_j3` (`checks/fastener_check.py`): grip unchanged (head seat to insert mouth); declared air goes from 0.2 to 0, and the drawn air must now be 0. The screw's hole must run through the collar.
- `checks/j2_range_check.py` and `checks/rest_contact.py` list the ring by label (touch-by-design / near lists): the sleeve now touches `rs10p_j3`'s side via the plate only, as the ring did; lists keep the sleeve, drop the ring.
- `checks/loads.py` sums parts by link: the ring's mass moves into the sleeve; total unchanged to 0.1 g.
- `export/export_arm.py` writes one STL per name: `upper_arm_ring.stl` is no longer written and must be deleted by hand; 28 STLs in total instead of 29 (24 from `export_arm.py`).
- J5 (`parts/wrist.py`) is not touched.
- `renders/` are not regenerated: assembled, collar + pin look as ring + sleeve did.

## Files

| File | Change |
|---|---|
| `parts/links.py` | `pivot_sleeve()` with collar; remove `pivot_ring()`, `PIVOT_SLEEVE_GAP`, the ring parts, `pull_in`; comments. |
| `parts/shoulder.py` | Docstring: assembly steps 5 to 7. |
| `export/export_arm.py` | Drop the two `upper_arm_ring_*` lines from `SAME`. |
| `views/shoulder_exploded.py` | Drop the ring's offset; sleeve drawn inside the fork. |
| `checks/j2_range_check.py`, `checks/rest_contact.py` | Drop the ring's label. |
| `checks/*.txt`, `exports/` | Regenerated. `exports/stl/upper_arm_ring.stl` deleted. |
| `DESIGN_NOTES.md` | Entry at the end of "Settled", and the "Open" item's ring wording. |

---

### Task 1: Sleeve with collar

**Files:** Modify `parts/links.py`, `parts/shoulder.py`, `export/export_arm.py`, `views/shoulder_exploded.py`, `checks/j2_range_check.py`, `checks/rest_contact.py`.

- [ ] **Step 1: Record the failing state**

Run:

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python - <<'EOF'
from parts import links
s = links.pivot_sleeve()
bb = s.bounding_box()
print(f"{bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}", len(s.solids()), s.is_valid, hasattr(links, "pivot_ring"))
assert (round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)) == (12.0, 8.2, 12.0)
assert not hasattr(links, "pivot_ring")
EOF
```

Expected: prints `7.9 x 6.5 x 7.9 1 True True`, then `AssertionError`.

- [ ] **Step 2: `parts/links.py`, constants and comments (L110-L131)**

Replace the comment block and constants so they read:

```python
# --- Off-side pivot at J2 and J3 (owner, 2026-11-21: same as the J5 coupling). A 608 bearing
# (8 x 22 x 7) sits in the straddling part, pressed in from inside against a lip. A sleeve with a collar
# goes into its inner ring from inside, before the arm drops in; one M3 screw from outside holds it on the
# upper arm's off-side plate. Owner, 2026-12-07: no washer under the head; nothing clamps the inner ring
# from outside: the 608 is held by its outer ring's press fit against the lip, and by the sleeve's collar inside.
B608_BORE_R = 11.1  # pocket for the 22 mm outer ring
B608_LIP_R = 9.0  # opening left by the 0.9 mm lip
B608_W = 7.1
PIVOT_BOSS_R = 6.0  # 12 mm collar on the sleeve, against the inner ring
# Owner, 2026-11-26: the pivot plate's outside face stays flat so it prints face down; the 1.5 mm stand-off to
# the 608's inner ring is not on the plate. Owner, 2026-12-08: it is a collar on the sleeve (a loose 12 mm ring
# before, 2026-11-26 to 12-08; no recess for it in the plate since 2026-12-06). The collar cannot pass the 608's
# 8 mm bore, so the sleeve goes into the bearing from inside and the arm drops in past it: the collar fills the
# whole P.RUN_CLEAR between the plate and the part that straddles it.
```

Keep `MOTOR_PLATE_CHAMFER`, `PIVOT_SLEEVE_R`, the `RS10P_ROTOR_HEAD_SINK` block and `PIVOT_SLEEVE_OUT` as they are. Delete the line `PIVOT_SLEEVE_GAP = 0.2  # ...`. In the comment above `PIVOT_INSERT_L`, leave the text as it is.

- [ ] **Step 3: `parts/links.py`, `pivot_ring` / `pivot_sleeve` (L421-L440)**

Delete `pivot_ring()` whole. Change `_pivot_insert_mouth`'s docstring and replace `pivot_sleeve()`:

```python
def _pivot_insert_mouth():
    """Mouth of the clamp screw's insert in a pivot plate: its outside face, under the sleeve's collar."""
    return _seat_y(0.0, UA_SEAT + UA_PLATE_T, 0.0, 1)


def pivot_sleeve(x=0.0, z=0.0):
    """One part: a 12 mm collar between the pivot plate and a 608's inner ring, and an 8 mm sleeve in that ring.

    Goes into the bearing from inside before the arm drops in (the collar cannot pass the bore); an M3 screw from
    outside, head on the sleeve's outer end (no washer), holds it on the plate.
    """
    y0 = UA_SEAT + UA_PLATE_T  # the plate's outside face
    part = _cyl_y(PIVOT_BOSS_R, y0, PIVOT_IN, x, z) + _cyl_y(PIVOT_SLEEVE_R, PIVOT_IN, _pivot_seat(x, z).position.Y, x, z)
    return part - _cyl_y(F.M3.clear_d / 2, y0 - 1, PIVOT_IN + 8, x, z)
```

- [ ] **Step 4: `parts/links.py`, `upper_arm_parts` and `upper_arm_joints`**

In `upper_arm_parts`: delete `ring = pivot_ring()` and the two tuples `("upper_arm_ring_j2", ...)`, `("upper_arm_ring_j3", ...)`. In its docstring change `pivot boss on the +Y plate` to `pivot sleeve on the +Y plate`.

In `upper_arm_joints` replace the comment and the joint:

```python
        # Clamp screw: through the sleeve and its collar into the plate's insert. M3x12 is the longest allowed length that stays clear of the motor.
        out.append(F.Joint(name=f"ua_pivot_{end}", size=F.M3, length=12, seats=(at * head,), into=f"insert:{PIVOT_INSERT_L}", head_part=f"upper_arm_sleeve_{end}", grip=head.position.Y - mouth.position.Y))
```

- [ ] **Step 5: `parts/shoulder.py` docstring**

L15: `+Y wall holds a 608 that runs on the upper arm's pivot sleeve.` Steps 5 to 7:

```
5. Press a 608 into the fork's +Y wall from inside, then the pivot sleeve into the 608 from inside, collar against
   the inner ring. Sit j2_spacer on the J2 rotor, inside the arm plate's hole.
6. Lower the upper arm (J2 motor already between its plates) straight into the fork, past the sleeve's collar.
7. 6 long M4 through the -Y wall and j2_spacer into the J2 rotor; M3 from outside on +Y through the sleeve into the
   pivot plate's insert (no washer).
```

- [ ] **Step 6: Names of the ring**

- `export/export_arm.py`: delete the lines `"upper_arm_ring_j2": "upper_arm_ring",` and `"upper_arm_ring_j3": "upper_arm_ring",`.
- `views/shoulder_exploded.py`: delete `"upper_arm_ring_j2": Pos(0, 30, 60),`; change the sleeve's line to `"upper_arm_sleeve_j2": Pos(0, -20, 60),  # inside the fork: it goes into the 608 from inside`.
- `checks/j2_range_check.py` L33: remove `, "upper_arm_ring_j3"` from the tuple.
- `checks/rest_contact.py` L15: remove `"upper_arm_ring_j2", ` from `NEAR`.

Then: `git grep -n -E 'pivot_ring|upper_arm_ring|PIVOT_SLEEVE_GAP' -- '*.py'` must print nothing.

- [ ] **Step 7: Run Step 1's script again**

Expected: prints `12.0 x 8.2 x 12.0 1 True False`, exit 0.

- [ ] **Step 8: Strictly follow the implementer's subagents**

- [ ] **Step 9: Commit**

```bash
git add parts export/export_arm.py views/shoulder_exploded.py checks/j2_range_check.py checks/rest_contact.py
git commit -m "J2/J3 pivot sleeve with collar: links.pivot_sleeve draws the 12 x 1.5 mm stand-off and the 7.9 mm sleeve as one part (owner, 2026-12-08); pivot_ring, upper_arm_ring_j2/_j3, PIVOT_SLEEVE_GAP and ua_pivot's pull_in removed; assembly order in shoulder.py"
```

### Task 2: Checks, exports, records

**Files:** Regenerate `checks/*.txt`, `exports/`; delete `exports/stl/upper_arm_ring.stl`; modify `DESIGN_NOTES.md`.

- [ ] **Step 1: `arm.py`**

Run: `PYTHONPATH=. ~/.fluentcad/venv/bin/python arm.py; echo exit=$?`
Expected: exit 0; 0 clashes in every pose; `checks/skeleton_check.txt` has `upper_arm_sleeve_j2` and `_j3` with `solids=1 valid=True size=12.0 x 8.2 x 12.0` and no `upper_arm_ring` line.

- [ ] **Step 2: Every check**

Run:

```bash
for f in checks/*.py; do PYTHONPATH=. ~/.fluentcad/venv/bin/python $f > /tmp/sleeve-collar-$(basename $f .py).log 2>&1; echo "$f exit=$?"; done
```

Expected: every line `exit=0`. In `checks/fastener_check.txt`: 0 failures; `ua_pivot_j2` and `ua_pivot_j3` ok as M3x12 with 0 declared air. If a check fails, stop and report its output; do not change a check's limits.

- [ ] **Step 3: Exports**

Run:

```bash
git rm -q exports/stl/upper_arm_ring.stl
PYTHONPATH=. ~/.fluentcad/venv/bin/python export/export_arm.py; echo exit=$?
PYTHONPATH=. ~/.fluentcad/venv/bin/python export/export_wrist.py; echo exit=$?
```

Expected: both exit 0; `exports/export_arm.txt` has `stl/upper_arm_sleeve.stl ... x2 12.0 x 8.2 x 12.0`, no ring line, one STL fewer than before; `ls exports/stl | wc -l` is 28. `git status --short exports/stl` should show `upper_arm_sleeve.stl` modified and `upper_arm_ring.stl` deleted; if other STLs differ, check with `git diff --stat` whether only bytes moved (re-tessellation) and say so in the notes.

- [ ] **Step 4: `DESIGN_NOTES.md`**

Add an entry at the end of "## Settled" (before "## Open"), in the style of the entries above it: date 2026-12-08, owner decisions D1 and D2, assumptions A1 to A6 marked as not the owner's, what was removed, the numbers actually seen in Steps 1 to 3 (clashes, checks, fastener_check counts, STL count), and "Not done: renders/ not regenerated". In "## Open", first item: replace `from the floor of the ring's 0.6 mm recess to the floor of the 2.05 mm motor cup` only if it is still wrong for the current plate; otherwise leave it.

- [ ] **Step 5: Strictly follow the implementer's subagents**

- [ ] **Step 6: Commit**

```bash
git add -A checks exports DESIGN_NOTES.md
git commit -m "Records for the pivot sleeve with collar: arm.py, all checks, exports (upper_arm_ring.stl removed), DESIGN_NOTES entry"
```
