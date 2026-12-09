# One pivot sleeve for J2, J3 and J5: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One function, `links.pivot_sleeve(y0)`, draws the collared sleeve for all three 608 pivots with J5's measurements; M3x8 at all three with 3.0 mm in the insert; J5's bracket loses its boss.

**Architecture:** The sleeve is drawn from the flat face it sits on (`y0`, toward +Y): collar `P.RUN_CLEAR` long, then the pin, lead-in on the free end, head sunk `F.M3.sink`. `links.pivot_sleeve_seat(y0)` gives the head's seat for the joints. `parts/wrist.py` calls both with its +Y wall's outside face and keeps no sleeve sizes of its own. `export/export_arm.py` writes the one STL.

**Tech stack:** Python 3.13, build123d 0.12. Run everything from the worktree root as `PYTHONPATH=. ~/.fluentcad/venv/bin/python <script>`.

Requirement: `docs/changes/2026-12-09-common-pivot-sleeve-requirement.md` (D1 to D3, A1 to A6).
Worktree: `.worktree/sleeve-collar`, branch `sleeve-collar`, on df008e8.

---

## Blast radius

- J2 / J3 sleeve: pin 7.9 -> 8.2 mm OD, lead-in added, head now inside the pin (it stood 3 mm proud of the pin's end). Screw M3x12 -> M3x8: 3.80 -> 3.00 mm in the insert; nothing reaches as far toward the motor as before.
- J5: `wrist_j5_bracket` loses the boss (12 mm OD, 1.5 mm proud of the +Y wall); the sleeve's collar fills the same volume. Sleeve grows from 8.2 x 6.7 to 12.0 x 8.2 and its recess from 3.0 to 3.2. Insert mouth moves 1.5 mm, onto the wall. Screw stays M3x8: 4.30 -> 3.00 mm in the insert.
- 3.00 is `fastener_check`'s lower limit (`engage >= lo - EPS`): it must print margin +0.00, not fail.
- `checks/fastener_check.py` rule 8 (grep gate) allows the name `SLEEVE_HEAD_H` in `parts/wrist.py`; the name goes, so the allowance goes.
- `checks/j5_fit_check.py` prints the sleeve's size and its gap to bracket and carrier: its record changes (12.0 OD, 8.2 long, radii 1.55 / 2.9 / 4.1 / 6.0).
- BOM: M3x12 18 -> 16, M3x8 19 -> 21. Lengths in use unchanged.
- STLs: `upper_arm_sleeve.stl` and `wrist_j5_pivot_sleeve.stl` go, `pivot_sleeve.stl` comes; `wrist_j5_bracket.stl` changes. 28 -> 27 files.
- Part labels do not change, so the label lists in `checks/j2_range_check.py`, `checks/rest_contact.py`, `views/shoulder_exploded.py` stay as they are.

## Files

| File | Change |
|---|---|
| `parts/links.py` | Common `pivot_sleeve(y0)`, `pivot_sleeve_seat(y0)`; constants; `ua_pivot_*` M3x8. |
| `parts/wrist.py` | Boss, own sleeve constants and own sleeve code removed; mouth on the wall; docstrings. |
| `checks/fastener_check.py` | Remove the `SLEEVE_HEAD_H` allowance. |
| `checks/j5_fit_check.py` | Docstring line. |
| `export/export_arm.py`, `export/export_wrist.py` | One `pivot_sleeve.stl`, collar down, x3. |
| `views/wrist_exploded.py` | Sleeve between the bracket's wall and the bearing. |
| `checks/*.txt`, `exports/`, `DESIGN_NOTES.md` | Regenerated / entry (Task 2). |

---

### Task 1: Common sleeve

- [ ] **Step 1: Record the failing state**

Save as `/tmp/common-sleeve-test.py` and run it:

```python
from build123d import GeomType
from parts import links, wrist

a = links.pivot_sleeve(links.PIVOT_IN - links.P.RUN_CLEAR)
b = wrist.j5_pivot_sleeve()
for name, s in (("j2/j3", a), ("j5", b)):
    bb = s.bounding_box()
    radii = sorted({round(f.radius, 3) for f in s.faces() if f.geom_type == GeomType.CYLINDER})
    print(name, f"{bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f}", len(s.solids()), s.is_valid, radii, round(s.volume, 2))
    assert (round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)) == (12.0, 8.2, 12.0)
    assert radii == [1.55, 2.9, 4.1, 6.0], radii
assert abs(a.volume - b.volume) < 1e-6
assert not hasattr(wrist, "SLEEVE_HEAD_H") and not hasattr(links, "_pivot_seat")
br = wrist.j5_bracket()
wall_out = wrist.Y_POS + wrist.WALL_POS_T
probe = links._cyl_y(8.0, wall_out + 0.05, wall_out + 3.0, 0, links.P.J4_TO_J5)
hit = br & probe
print("bracket proud of its +Y wall on the J5 axis:", 0.0 if hit is None else round(hit.volume, 3), "mm3")
assert hit is None or hit.volume < 1e-6
print("PASS")
```

Expected now: `TypeError` (pivot_sleeve takes x, z, not y0) or an `AssertionError`.

- [ ] **Step 2: `parts/links.py` constants**

Add `Cone` to the `from build123d import ...` line. Then, in the pivot block:

```python
PIVOT_COLLAR_R = 6.0  # 12 mm collar on the sleeve, against the inner ring
```
(replaces `PIVOT_BOSS_R`; keep the dated comment paragraph under it and add one sentence at its end: `Owner, 2026-12-09: the same sleeve at J5, whose bracket loses its boss; the sleeve takes J5's printed and tested measurements.`)

```python
PIVOT_SLEEVE_R = 4.1  # 8.2 mm OD (owner; printed and tested at J5): press fit in the 608's 8.0 bore (7.9, a slip fit, until 2026-12-09)
```
```python
PIVOT_SLEEVE_OUT = 6.7  # the pin's free end, from the collar: 0.3 short of the bearing's outer face
PIVOT_LEAD_IN = 0.4  # 45 deg, on the pin's free end: the end that enters the bearing
```
In the header comment of the block (L110-L114) replace "one M3 screw from outside holds it on the upper arm's off-side plate" by "one M3x8 from outside, its head sunk in the sleeve's end, holds it on the upper arm's off-side plate".

- [ ] **Step 3: `parts/links.py` functions**

Delete `_pivot_seat`. Replace `pivot_sleeve` by:

```python
def pivot_sleeve_seat(y0, x=0.0, z=0.0):
    """Seat of the clamp screw's head in a pivot sleeve that sits on a flat face at y = y0.

    Sunk F.M3.sink below the pin's free end: 5.0 mm of sleeve under the head, so an M3x8 has 3.0 mm in the insert
    whose mouth is in that face (owner, 2026-12-09). No washer (owner, 2026-12-07).
    """
    return _seat_y(x, y0 + P.RUN_CLEAR + PIVOT_SLEEVE_OUT - F.M3.sink, z, 1)


def pivot_sleeve(y0, x=0.0, z=0.0):
    """The pivot sleeve of J2, J3 and J5, one part: a 12 mm collar and an 8.2 mm pin, drawn toward +Y from the flat face at y = y0 it sits on.

    The collar fills P.RUN_CLEAR between that face and a 608's inner ring; the pin is a press fit in the ring.
    It goes into the bearing from inside before the two halves of the joint come together (the collar cannot pass
    the bore); an M3x8 from outside, head sunk in the pin's end, holds it on the face.
    """
    y1 = y0 + P.RUN_CLEAR  # collar's far face = the inner ring's near face
    y2 = y1 + PIVOT_SLEEVE_OUT  # the pin's free end
    c = PIVOT_LEAD_IN
    part = _cyl_y(PIVOT_COLLAR_R, y0, y1, x, z) + _cyl_y(PIVOT_SLEEVE_R, y1, y2 - c, x, z)
    part = part + Pos(x, y2 - c / 2, z) * Rot(90, 0, 0) * Cone(PIVOT_SLEEVE_R - c, PIVOT_SLEEVE_R, c)  # lead-in, narrow at the free end
    st = pivot_sleeve_seat(y0, x, z)  # through the sleeve to 1 mm past the collar's face, head recess to 1 mm past the free end
    return part - st * F.clearance(F.M3, st.position.Y - y0 + 1) - st * F.counterbore(F.M3)
```

After writing it, check which end the cone narrows at: the largest-Y circular edge of the pin must have radius 3.7. If it is the wrong way round, swap the cone's two radii.

In `upper_arm_parts`: `sleeve = pivot_sleeve(PIVOT_IN - P.RUN_CLEAR)`.

In `upper_arm_joints`:

```python
        head, mouth = pivot_sleeve_seat(PIVOT_IN - P.RUN_CLEAR), _pivot_insert_mouth()
        # Clamp screw: head sunk in the sleeve, through its collar into the plate's insert. M3x8: 3.0 mm in the insert (owner, 2026-12-09; M3x12 with its head on the sleeve's end before).
        out.append(F.Joint(name=f"ua_pivot_{end}", size=F.M3, length=8, seats=(at * head,), into=f"insert:{PIVOT_INSERT_L}", head_part=f"upper_arm_sleeve_{end}", grip=head.position.Y - mouth.position.Y))
```

`git grep -n -E '_pivot_seat|PIVOT_BOSS_R'` must then hit only `docs/` and `DESIGN_NOTES.md`.

- [ ] **Step 4: `parts/wrist.py`**

- Delete `SLEEVE_R`, `SLEEVE_L`, `SLEEVE_LEAD_IN`, `SLEEVE_HEAD_H`. The block becomes:

```python
# --- J5 pivot: the common sleeve, links.pivot_sleeve (owner, 2026-12-09; its 8.2 mm OD, 6.7 mm and 0.4 mm lead-in were this
# file's, printed and tested). It sits on the +Y wall's outside face; its collar stands where the bracket's 12 mm boss did.
# M3 heat-set insert for the sleeve's screw, pressed into that face, in a bore right through the 7.5 mm wall.
J5_PIVOT_INSERT_L = 5  # owner, 2026-12-07: all inserts 5 mm
```

- Mouth and seat:

```python
def _j5_pivot_mouth(z):
    """Mouth of the insert for the pivot sleeve's screw: the +Y wall's outside face, on the J5 axis (z = J4_TO_J5 in the bracket's frame, 0 in the J5 output frame)."""
    return K._seat_y(0, Y_POS + WALL_POS_T, z, 1)


def _j5_pivot_seat():
    """Seat of the sleeve screw's head (J5 output frame)."""
    return K.pivot_sleeve_seat(Y_POS + WALL_POS_T)
```

- In `j5_bracket`: delete the line that adds the boss (`part = part + K._cyl_y(6.0, yp_out - 0.5, CA_Y_POS, 0, a)  # 12 mm OD standoff boss ...`). Change the insert bore to `part = part - _j5_pivot_mouth(a) * F.insert_bore(J5_PIVOT_INSERT_L, open_to=WALL_POS_T + 1)` and its comment to "through bore, to 1 mm past the wall's inside face" (as it already says).

- Sleeve:

```python
def j5_pivot_sleeve():
    """The common pivot sleeve (links.pivot_sleeve) on the bracket's +Y wall, in the J5 output frame."""
    return K.pivot_sleeve(Y_POS + WALL_POS_T)
```

- Remove `Cone` from the `from build123d import ...` line if nothing else in the file uses it.
- `j6_carrier_joints` docstring: "The sleeve's screw goes into the insert in the bracket's +Y wall." The `j5_pivot` joint keeps `length=8`.
- Module docstring, steps 4 to 6:

```
4. Press 608 bearing (8x22x7) into j6_carrier's +Y leg bore (against outer 0.9 mm lip), then the pivot sleeve into the 608 from inside, collar against the inner race; bolt J6 motor onto bridge.
5. Slide j6_carrier straight down (+Z -> -Z) over spacer (-Y); the sleeve's collar passes the +Y wall's flat outside face.
6. One M3x8 cap screw from +Y outside through the sleeve into the wall's insert (head sunk in the sleeve, no washer); 6 long M3 screws (heads sunk in the leg's outside face) through -Y leg + spacer into J5 output.
```

- [ ] **Step 5: Checks' sources**

- `checks/fastener_check.py`: delete the `("parts/wrist.py", "SLEEVE_HEAD_H"): ...` entry from `ALLOWED_NAMES`.
- `checks/j5_fit_check.py` docstring: "- sleeve: size, hole and recess radii, overlap with the bracket and the carrier."

- [ ] **Step 6: Exports and view**

`export/export_arm.py`:

```python
    "upper_arm_sleeve_j2": "pivot_sleeve",
    "upper_arm_sleeve_j3": "pivot_sleeve",
    "wrist_j5_pivot_sleeve": "pivot_sleeve",  # the same print; the wrist's other parts are export_wrist.py's
```
```python
COLLAR_DOWN = ("pivot_sleeve",)
TURN_COLLAR_DOWN = Rot(90, 0, 0)  # +Y -> +Z: collar on the bed, head recess up
```
In the counting loop: `if label.startswith(BOUGHT) or (label not in SAME and label.startswith(BY_EXPORT_WRIST)):`.
In the writing loop replace `turned = ...` / `s = ...` and the text at the end of the line by:

```python
    turn, how = (TURN_LID_UP, "lid face up") if name in LID_UP else (TURN_COLLAR_DOWN, "collar down") if name in COLLAR_DOWN else (None, "as drawn (print orientation not chosen)")
    s = turn * shape_of[name] if turn else shape_of[name]
```
and use `{how}` in the f-string. Update the module docstring's STL line if it says which parts are skipped.

`export/export_wrist.py`: delete the `"wrist_j5_pivot_sleeve"` job; add to the docstring "The pivot sleeve is export_arm.py's (pivot_sleeve.stl)."

`views/wrist_exploded.py`: `"wrist_j5_pivot_sleeve": Pos(0, 10, 0),  # between the bracket's wall and the 608 it goes into from inside`.

- [ ] **Step 7: Verify**

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python /tmp/common-sleeve-test.py
PYTHONPATH=. ~/.fluentcad/venv/bin/python checks/j5_fit_check.py; echo exit=$?
PYTHONPATH=. ~/.fluentcad/venv/bin/python checks/fastener_check.py > /tmp/common-sleeve-fastener.log 2>&1; echo exit=$?
grep -n -E 'FAILURES|^FAIL' checks/fastener_check.txt
grep -n -E '(ua_pivot_j2|ua_pivot_j3|j5_pivot) +M3x' checks/fastener_check.txt
```

Expected: `PASS`; j5_fit exit 0 with `sleeve vs bracket: overlap 0.000 mm3, gap 0.000 mm`; fastener_check exit 0, `FAILURES: 0`, the three pivot rows `M3x8 ... 5.00 0.00 3.00 3.00 - ok`. fastener_check takes about 7 minutes. If anything fails, stop and report the output; do not change a limit.

- [ ] **Step 8: Strictly follow the implementer's subagents**

- [ ] **Step 9: Commit**

```bash
git add parts checks/fastener_check.py checks/j5_fit_check.py checks/fastener_check.txt checks/j5_fit_check.txt exports/bom_fasteners.txt export views/wrist_exploded.py
git commit -m "One pivot sleeve for J2, J3 and J5 (owner, 2026-12-09): links.pivot_sleeve(y0) with J5's measurements (8.2 mm OD, 6.7 mm, 0.4 lead-in on the free end), head sunk F.M3.sink, M3x8 with 3.0 mm in the insert at all three; wrist_j5_bracket's boss removed, insert mouth on the wall; one pivot_sleeve.stl"
```

### Task 2: Checks, exports, records

- [ ] **Step 1:** `PYTHONPATH=. ~/.fluentcad/venv/bin/python arm.py; echo exit=$?` : exit 0, 0 clashes in every pose.
- [ ] **Step 2:** every `checks/*.py`, each exit code recorded (about two hours): all 0.
- [ ] **Step 3:** `git rm -q exports/stl/upper_arm_sleeve.stl exports/stl/wrist_j5_pivot_sleeve.stl`, then `export/export_arm.py` and `export/export_wrist.py`: both exit 0; `pivot_sleeve.stl` x3, 12.0 x 12.0 x 8.2, "collar down"; 27 STLs.
- [ ] **Step 4:** `DESIGN_NOTES.md` entry with the numbers seen; "Not done: renders/".
- [ ] **Step 5: Strictly follow the implementer's subagents**
- [ ] **Step 6:** commit records.
