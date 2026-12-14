# Gripper rail on M2 heat-set inserts: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The MGN7 rail's 8 screws go into M2 heat-set inserts (3.0 outside, 5 long, bore 2.9) in `grip_carrier`, as a declared, tested `insert:5` joint with M2x10 screws and a 2.4 mm relief hole below each insert.

**Architecture:** `fasteners.py` holds inserts per screw size (M3 and M2); `insert_bore()` takes the size. `parts/gripper_rack.py` cuts the bores and declares the joint. `checks/fastener_check.py` takes insert widths from the joint's size, knows a blind bore with a relief hole below it, and lists inserts by size in the BOM.

**Tech stack:** Python 3.13, build123d (`~/.fluentcad/venv/bin/python`, run from the worktree root with `PYTHONPATH=.`).

Requirement: `docs/changes/2026-12-08-rail-inserts-requirement.md` (D1 to D5, A1 to A6, R1 to R6).
Worktree: `.worktree/rail-inserts`, branch `rail-inserts`, base `main` 4da116b.

---

## Blast radius

- `fasteners.insert_bore()` is called by `parts/links.py` (2 sites), `parts/wrist.py` (1), `parts/gripper.py` (2). The new `size` argument defaults to `F.M3`: those calls and their bores do not change.
- `F.INSERT_M3_BORE_D` and `F.INSERT_LENGTHS` keep their names and values (`checks/joint_check.py`, `checks/fastener_check.py`, `Joint`).
- `F.M2_PILOT_D` stays: `parts/gripper_mech.py` (not in the arm) still cuts pilots. In the arm no joint may claim a 2.0 mm hole any more.
- `grip_carrier`: 8 holes change (2.0 through -> 2.9 x 5.5 bore over a 2.4 through hole). Its outside does not change. No other part changes.
- `checks/fastener_check.txt`: every line about M3 inserts must read as before, except where the text now names the size. Diff it against `main`'s and account for every changed line.
- `checks/loads.py`: `grip_carrier` loses a little volume; the mass figure may move in the last digit.

## Files

| File | Change |
|---|---|
| `fasteners.py` | M2 insert bore, outside diameters, lengths per size; `insert_bore(size=)`; `Joint` validates per size. |
| `parts/gripper_rack.py` | `RAIL_INSERT_L`, `_rail_insert_mouths()`, bores in `carrier()`, joint `rail`. |
| `checks/fastener_check.py` | Rules 1, 5, 9 and the BOM per insert size; relieved bores. |
| `checks/*.txt`, `exports/bom_fasteners.txt`, `exports/stl/grip_carrier.stl`, `exports/step/arm_home.step`, `exports/export_arm.txt` | Regenerated. |
| `DESIGN_NOTES.md` | Entry. |

---

### Task 1: inserts per size in `fasteners.py`

**Files:** Modify `fasteners.py`.

- [ ] **Step 1: Write the failing check**

Run from the worktree root:

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python - <<'EOF'
import fasteners as F
assert F.insert_bore_d(F.M3) == 3.8 and F.insert_bore_d(F.M2) == 2.9
assert F.insert_lengths(F.M3) == (3, 5, 8) and F.insert_lengths(F.M2) == (5,)
assert F.insert_od(F.M3) == 4.0 and F.insert_od(F.M2) == 3.0
for call in (lambda: F.insert_bore_d(F.M4), lambda: F.insert_bore(3, size=F.M2), lambda: F.insert_bore(5, size=F.M4)):
    try:
        call()
    except ValueError:
        continue
    raise AssertionError("no ValueError")
old, new = F.insert_bore(5), F.insert_bore(5, size=F.M3)
assert abs(old.volume - new.volume) < 1e-9
m2 = F.insert_bore(5, size=F.M2)
bb = m2.bounding_box()
assert abs(bb.min.Z + 5.5) < 1e-6 and abs(bb.max.X - (2.9 / 2 + 0.5)) < 1e-6, bb
seat = F.seat((0, 0, 0), (0, 0, 1))
F.Joint(name="t", size=F.M2, length=10, seats=(seat,), into="insert:5", head_part="x", grip=2.5)
for bad in (dict(size=F.M2, into="insert:3"), dict(size=F.M4, into="insert:5")):
    try:
        F.Joint(name="t", length=10, seats=(seat,), head_part="x", grip=2.5, **bad)
    except ValueError:
        continue
    raise AssertionError(f"no ValueError for {bad}")
print("fasteners ok")
EOF
```

Expected: `AttributeError: module 'fasteners' has no attribute 'insert_bore_d'`.

- [ ] **Step 2: Implement**

In `fasteners.py`:

1. Module docstring: after the owner line of 2026-12-06 add
   `Owner, 2026-12-08: M2 heat-set inserts (the gripper rail's) are 3.0 mm outside, bore 2.9, 5 mm long.`
2. Line 20 becomes `INSERT_LENGTHS = (3, 5, 8)  # owner: M3 inserts` and below it
   `M2_INSERT_LENGTHS = (5,)  # owner, 2026-12-08: the rail's inserts on the rack gripper ("5mm long if it fits the current rail carrier, else 3mm long": it fits)`.
3. Replace the `INSERT_M3_BORE_D` line with:

```python
INSERT_M3_OD, INSERT_M3_BORE_D = 4.0, 3.8  # owner: the insert outside, and its bore
INSERT_M2_OD, INSERT_M2_BORE_D = 3.0, 2.9  # owner, 2026-12-08 (the rail's inserts, parts/gripper_rack.py)
```

4. After `INSERT_LEAD`, add:

```python
def _insert_row(size: Size) -> tuple:
    """(outside diameter, bore, allowed lengths) of the heat-set insert for this screw size."""
    if size is M3:
        return INSERT_M3_OD, INSERT_M3_BORE_D, INSERT_LENGTHS
    if size is M2:
        return INSERT_M2_OD, INSERT_M2_BORE_D, M2_INSERT_LENGTHS
    raise ValueError(f"no {size.name} heat-set insert in the table (M3 and M2 only)")


def insert_od(size: Size) -> float:
    """The insert's outside diameter, as bought."""
    return _insert_row(size)[0]


def insert_bore_d(size: Size) -> float:
    """The bore the insert is pressed into."""
    return _insert_row(size)[1]


def insert_lengths(size: Size) -> tuple:
    """The insert lengths a joint of this size may declare."""
    return _insert_row(size)[2]
```

5. `insert_bore` becomes:

```python
def insert_bore(length: int, open_to: float = 0.0, size: Size = M3):
    """Bore for a heat-set insert of `size` (M3 unless given), `length` long, pressed in along -Z from a face at
    z = 0: blind, INSERT_EXTRA deeper than the insert. `open_to` > 0 makes it a through bore: full width down to
    z = -open_to (give a depth past the far face, so no skin is left there). A narrower relief hole below a blind
    bore is the caller's: clearance(size, depth) at the same mouth."""
    if length not in insert_lengths(size):
        raise ValueError(f"{size.name} insert length {length} is not one of {insert_lengths(size)}")
    r, depth, lead = insert_bore_d(size) / 2, max(length + INSERT_EXTRA, open_to), INSERT_LEAD
    tool = Pos(0, 0, -depth / 2) * Cylinder(r, depth)
    return tool + Pos(0, 0, -lead / 2) * Cone(r, r + lead, lead) + Pos(0, 0, 0.5) * Cylinder(r + lead, 1.0)
```

6. `Joint.__post_init__`, the insert test becomes:

```python
        if self.kind == "insert":
            if self.size not in (M3, M2):
                raise ValueError(f"{self.name}: into = {self.into!r}: no {self.size.name} insert in the table (M3 and M2 only)")
            if not self.target.isdigit() or int(self.target) not in insert_lengths(self.size):
                raise ValueError(f"{self.name}: into = {self.into!r}: {self.size.name} insert length must be one of {insert_lengths(self.size)}")
```

7. `M2_PILOT_D`'s comment becomes: `# hole an M2 screw cuts its own thread in: the thread's nominal diameter. Only parts/gripper_mech.py (not in the arm) uses it since 2026-12-08: the rack gripper's rail screws go into inserts`.
8. `M2_LENGTHS`' comment: `# the rack gripper's finger and rail screws (parts/gripper_rack.py); the owner's lengths are for M3 and M4`.

- [ ] **Step 3: Run the check of Step 1.** Expected: `fasteners ok`.

- [ ] **Step 4: Commit**

```bash
git add fasteners.py && git commit -m "fasteners.py: heat-set inserts per screw size; M2 insert 3.0 outside, bore 2.9, 5 long (owner 2026-12-08)"
```

### Task 2: bores and joint in `parts/gripper_rack.py`

**Files:** Modify `parts/gripper_rack.py`.

- [ ] **Step 1: Record the carrier before the change**

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python -c "
from parts import gripper_rack as g
c = g.carrier(); print('before', c.is_valid, len(c.solids()), round(c.volume, 3))"
```

Keep the volume for Step 3.

- [ ] **Step 2: Implement**

1. In the fasteners comment block (above `M4_USED`), add:
   `RAIL_INSERT_L = 5  # M2 heat-set inserts under the rail, pressed in from the rail seat (owner, 2026-12-08: 3.0 outside, bore 2.9, 5 long; sizes in fasteners.py)`
2. After `_rail_seats()`:

```python
def _rail_insert_mouths():
    """Mouths of the rail's eight insert bores: on the rail seat, under each rail screw, +Z out of the bore."""
    return [F.seat((st.position.X, 0, Z_SEAT), (0, 0, 1)) for st in _rail_seats()]
```

   and change `_rail_seats`' docstring to: `"""Rail screws (M2x10) into the inserts in the carrier's two arms: heads in the rail's own counterbores. The rail's holes over the ring's bore stay empty."""`
3. In `carrier()`, replace the pilot-hole block with:

```python
    # MGN7 rail: an M2 heat-set insert under each screw, pressed in from the rail seat; below it a relief hole of the
    # screw's clearance size through to the underside (the M2x10's tip runs 2 mm past the bore's bottom)
    for mouth in _rail_insert_mouths():
        part = part - mouth * F.insert_bore(RAIL_INSERT_L, size=F.M2) - mouth * F.clearance(F.M2, Z_SEAT + 1)
```

4. In `joints()`, the `rail` joint becomes:

```python
        # 2.5 mm of rail under each head (its height less its counterbore), then the insert's mouth on the rail seat
        F.Joint(name="rail", size=F.M2, length=10, seats=tuple(_rail_seats()), into=f"insert:{RAIL_INSERT_L}", head_part="mgn7_rail", grip=G.RAIL_H - G.RAIL_CBORE_H),
```

   and `joints()`' docstring loses its sentence about the rail's screws being free.
5. Update any other comment in the file that still says the rail screws cut their own thread (search for `pilot` and `own thread`).

- [ ] **Step 3: Build the carrier**

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python -c "
from parts import gripper_rack as g
c = g.carrier(); print('after', c.is_valid, len(c.solids()), round(c.volume, 3)); print([j.into for j in g.joints() if j.name == 'rail'])"
```

Expected: `True 1`, a volume roughly 240 mm3 less than before (8 x (pi/4 x (2.9^2 - 2.0^2) x 5.5 + pi/4 x (2.4^2 - 2.0^2) x 6.9 + lead-in)), and `['insert:5']`.

- [ ] **Step 4: See the check fail (red)**

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python checks/fastener_check.py > /tmp/fc_red.txt; echo exit $?; grep -n FAIL /tmp/fc_red.txt | cut -c1-200
```

Expected: exit 1, with `FAIL rail: insert joints are M3 (this one: M2)` among the failures.

- [ ] **Step 5: Commit**

```bash
git add parts/gripper_rack.py && git commit -m "grip_carrier: M2x5 heat-set inserts under the rail (bore 2.9 x 5.5 from the rail seat, 2.4 relief hole below); rail joint M2x10 into insert:5. fastener_check not yet taught M2 inserts"
```

### Task 3: `checks/fastener_check.py`

**Files:** Modify `checks/fastener_check.py`.

- [ ] **Step 1: Rule 5, `insert_bores()`** takes the size and tells three kinds of bore:

```python
def insert_bores(name, mouths, length, parts, size=F.M3):
    """(ok, text, kind per bore): each bore is there, deep enough for an insert of `size`, `length` long, and walled
    all round. The kind is found per bore, by pins tried past its bottom: 'blind' (plastic on the axis), 'relieved'
    (blind, with a narrower hole on below it: the axis is open, the bore's full width is not) or 'through' (open at
    full width). A through bore's pin is the insert's length, and its sleeve may be F.INSERT_EXTRA shorter than the
    insert if the plastic is."""
    r = F.insert_bore_d(size) / 2
    kinds, pin_hits, shares, short = [], [], [], 0
    for m in mouths:

        def past(radius, m=m):
            return bool(hits(m * (Pos(0, 0, -(length + F.INSERT_EXTRA + PROBE_PAST + PROBE_L / 2)) * Cylinder(radius, PROBE_L)), parts))

        kind = "blind" if past(PROBE_R) else "relieved" if past(r - PIN_SLACK / 2) else "through"
        kinds.append(kind)
        pin_l = length if kind == "through" else length + PIN_OVER
        pin_hits += hits(m * (Pos(0, 0, -pin_l / 2) * Cylinder(r - PIN_SLACK / 2, pin_l)), parts)

        def walled(over, m=m):
            sleeve = m * (Pos(0, 0, -over / 2) * (Cylinder(r + SLEEVE_OUT, over) - Cylinder(r + SLEEVE_IN, over)))
            return max((v for _, v in hits(sleeve, parts)), default=0.0) / sleeve.volume

        share = walled(length)
        if kind == "through" and share < SLEEVE_MIN:
            share, short = walled(length - F.INSERT_EXTRA), short + 1
        shares.append(share)
    ok = not pin_hits and min(shares) >= SLEEVE_MIN
    words = ", ".join(f"{n} {word}" for n, word in ((kinds.count("blind"), "blind"), (kinds.count("relieved"), "blind with a relief hole below"), (kinds.count("through"), "through bore")) if n)
    shorter = f" ({short} of them over {length - F.INSERT_EXTRA:.1f} mm: the plastic is shorter than the insert)" if short else ""
    text = f"{name}: {len(mouths)} bore(s) for a {length} mm insert ({words}): pin {2 * r - PIN_SLACK:.1f} wide, {length + PIN_OVER:.1f} long in a blind bore and {length:.1f} in a through bore, overlaps: {listed(pin_hits)} (nothing wanted); sleeve round the bore {100 * min(shares):.2f} % one part (at least {100 * SLEEVE_MIN:.1f})"
    return ok, text + shorter, kinds
```

The M3 lines of the output must come out as before: if a bore that was 'through bore' on `main` now reads 'relieved', stop and report it; do not paper over it.

- [ ] **Step 2: Rule 5 in `check_joint()`.** Replace the `elif j.kind == "insert":` branch's body so that:
  - the `expect(j.size is F.M3, ...)` line goes (`Joint` already refuses a size with no insert);
  - `insert_bores(name, mouths, length, parts, j.size)` returns `kinds`; `blind = [k == "blind" for k in kinds]` keeps the existing blind / through lines and `verdict()` working unchanged;
  - engagement is capped at the insert: `engaged = min(engage, length)`; the 'as drawn' line and `row["engage"]` use `engaged` (no M3 joint has more than its insert's length today, so their lines do not change);
  - for relieved bores, after the blind test:

```python
        relieved = [m for m, k in zip(mouths, kinds, strict=True) if k == "relieved"]
        if relieved:
            reach = engage_tight + TIP_ROOM - bottom  # how far past the bore's bottom the tip and its room go
            if reach > EPS:
                pin = Pos(0, 0, -(bottom + reach / 2)) * Cylinder((j.size.clear_d - PIN_SLACK) / 2, reach)
                relief_hits = [hit for m in relieved for hit in hits(m * pin, parts + motors)]
                high_ok &= expect(not relief_hits, f"{name}: tightened, tip {mm(engage_tight)} mm past the mouth; {len(relieved)} blind bore(s), {bottom:.1f} deep, with a relief hole below: all {length} mm of the insert engaged, tip {mm(engage_tight - length)} mm past the insert; a pin {j.size.clear_d - PIN_SLACK:.1f} wide from the bore's bottom to {TIP_ROOM} past the tip ({mm(reach)} long) overlaps: {listed(relief_hits)} (nothing wanted: the relief hole is at least the screw's clearance size that far)")
            else:
                note(f"{name}: {len(relieved)} blind bore(s) with a relief hole below: tightened, tip {mm(engage_tight)} mm past the mouth stops {mm(bottom - engage_tight)} mm short of the bore's bottom")
```

  - the existing `if not all(blind):` note about through bores applies to `kinds.count("through")` only.

- [ ] **Step 3: Rule 1 and the header.**
  - `insert_ok = j.kind != "insert" or j.insert_length in F.insert_lengths(j.size)`.
  - In the declaration text, `inserts {F.INSERT_LENGTHS}` becomes `inserts M3 {F.INSERT_LENGTHS}, M2 {F.M2_INSERT_LENGTHS}`.
  - The `sizes:` line: `insert bore {F.INSERT_M3_BORE_D}` becomes `insert bores M3 {F.INSERT_M3_BORE_D}, M2 {F.INSERT_M2_BORE_D}`.
  - `table_literals()`: add `F.INSERT_M2_BORE_D` to `diameters`.
  - The pads call passes no size (M3 by default).

- [ ] **Step 4: Rule 9.**
  - `hole_radii = lambda size: [size.clear_d / 2]`; `all_radii = sorted({size.clear_d / 2 for size in F.SIZES} | {F.M2_PILOT_D / 2})`: a 2.0 mm hole in a printed part is looked for and no joint can claim it.
  - Insert bores per size:

```python
INSERT_SIZES = (F.M3, F.M2)
insert_mouths = [(j.name, j.size, j.insert_length, seat * Pos(0, 0, -j.grip)) for j in joints if j.kind == "insert" for seat in j.seats]
on_pad = lambda m: any((m.position - p.position).length < 0.01 for p in pad_mouths)  # noqa: E731
insert_mouths += [("pads without a screw", F.M3, gripper.PAD_INSERT_L, m) for m in pad_mouths if not any((m.position - q.position).length < 0.01 for _, _, _, q in insert_mouths)]
bored = {}
for size in INSERT_SIZES:
    bore_d = F.insert_bore_d(size)
    bores = [(label, face) for label, faces in ((s.label, hole_faces(s, [bore_d / 2])) for s, _ in parts) if label not in NOT_PRINTED for face in faces]
    mouths_of = [(name, length, m) for name, sz, length, m in insert_mouths if sz is size]
    stray = [f"{label}: at ({c.X:.1f}, {c.Y:.1f}, {c.Z:.1f})" for label, (_, a, e, c) in bores if not any(on_axis(m.position, z_dir(m), a, e) for _, _, m in mouths_of)]
    expect(not stray, f"printed parts: {bore_d} mm bores ({size.name} inserts) that lie on no declared insert's axis: {stray or 'none'}")
    for name, length, m in mouths_of:
        has = any(on_axis(m.position, z_dir(m), a, e) and -(length + F.INSERT_EXTRA + 1.0) <= (c - m.position).dot(z_dir(m)) <= 0.0 for _, (_, a, e, c) in bores)
        bored.setdefault((name, size.name, length), []).append(has)
for (name, size_name, length), has in bored.items():
    expect(all(has), f"{name}: {sum(has)} of {len(has)} declared {size_name} x {length} mm inserts have a {F.insert_bore_d(next(s for s in INSERT_SIZES if s.name == size_name))} mm bore under their mouth")
```

  The M3 lines' wording changes only by the size's name; say so in the diff account.

- [ ] **Step 5: BOM.** `inserts` is keyed `(size name, length)`:
  - `inserts.setdefault((j.size.name, j.insert_length), [])`; pads: `inserts.setdefault(("M3", gripper.PAD_INSERT_L), [])`.
  - Lines: `for (size_name, length), items in sorted(inserts.items()):` writes `f"  {size_name} x {length:<3d} qty {sum(n for _, n in items):<3d}  {where(items)}"`; under the `inserts` heading add one line `f"  ({'; '.join(f'{s.name}: {F.insert_od(s)} mm outside, bore {F.insert_bore_d(s)}' for s in INSERT_SIZES)})"`.
  - Cross-check: `bores_found[(size_name, length)]`, `insert_qty` keyed the same; its text names no single bore size (`"BOM cross-check, inserts: bores found under declared mouths, by size and insert length: ..."`).
  - The comment `# --- BOM, from the same joints (inserts and nuts: M3 only, rule 1)` becomes `(nuts: M3 only; inserts: M3 and M2)`.

- [ ] **Step 6: Module docstring.** Rule 1: `insert lengths one of fasteners.insert_lengths(size) (M3 and M2 inserts); nuts are M3 (the only size rule 6 and the BOM know)`. Rule 5: pin `0.1 mm narrower than the size's bore` (was `3.7 mm wide`); add `a blind bore with a narrower relief hole below it ('relieved'): the tip may pass the bottom, and a pin of the screw's clearance size less 0.1, from the bottom to 0.3 past the tip, must overlap nothing`.

- [ ] **Step 7: Run (green)**

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python checks/fastener_check.py > /tmp/fc_green.txt; echo exit $?; tail -1 /tmp/fc_green.txt; grep -n -E '(^| )rail' checks/fastener_check.txt | cut -c1-400
git diff --stat main -- checks/fastener_check.txt exports/bom_fasteners.txt; git diff main -- checks/fastener_check.txt exports/bom_fasteners.txt | grep -E '^[+-]' | cut -c1-300
```

Expected: exit 0, `FAILURES: 0`; `rail` row `M2x10  8  insert:5  2.50  0.00  7.50  5.00  -  ok`; bores `8 blind with a relief hole below`; BOM `M2 x 10 qty 16` (finger_a, finger_b, rail), `M2 x 5 qty 8 rail (8)`, `M3 x 5 qty 27` unchanged, the `rail` line gone from "not checked". Every other changed line of `fastener_check.txt` is accounted for (size names in insert lines; nothing else).

- [ ] **Step 8: Commit**

```bash
git add checks/fastener_check.py checks/fastener_check.txt exports/bom_fasteners.txt && git commit -m "fastener_check: inserts per size (M3, M2), blind bores with a relief hole, BOM inserts by size; rail M2x10 into M2x5 inserts tested: 0 failures"
```

### Task 4: every check, exports, notes

**Files:** `checks/*.txt`, `exports/`, `DESIGN_NOTES.md`.

- [ ] **Step 1: `arm.py` and every check**

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python arm.py > /tmp/arm.txt 2>&1; echo arm $?; grep -i -E 'clash' /tmp/arm.txt | tail -10
for f in checks/*.py; do PYTHONPATH=. ~/.fluentcad/venv/bin/python $f > /tmp/$(basename $f .py).out 2>&1; echo "$f exit $?"; done
git status --short
```

Expected: `arm.py` 0 clashes in every pose; every check exits 0. `git diff main -- checks/` shows changes only in `fastener_check.txt` and, at most, `grip_carrier`'s mass in `loads.txt`. Any other changed check file is read and explained, or it is a regression.

- [ ] **Step 2: Re-export**

```bash
PYTHONPATH=. ~/.fluentcad/venv/bin/python export/export_arm.py; echo $?
git status --short exports/
```

Expected: `exports/stl/grip_carrier.stl`, `exports/step/arm_home.step` and `exports/export_arm.txt` change (the carrier's byte count); no other STL changes. If other STLs change byte-for-byte without a geometry change, compare volumes before staging them and report.

- [ ] **Step 3: `DESIGN_NOTES.md`.** Add a dated entry (2026-12-08) in the file's existing style, next to the latest gripper / fastener entries: the owner's decisions (M2 insert 3.0 outside x 5, bore 2.9, M2x10, relief hole), what changed in `grip_carrier`, the figures the check reports (grip, engagement, tip past the insert, sleeve share), the carrier's volume change, the checks run with their results, what was not done (`renders/`, `README.md`; M2 insert bore depth allowance and lead-in are the M3 figures, not the owner's; pull-out strength not looked at). In the "Open" list, the rack-gripper bullet stays; nothing there mentions the rail screws.

- [ ] **Step 4: Commit**

```bash
git add -A checks exports DESIGN_NOTES.md && git commit -m "Rail inserts: all checks rerun (results in the message body), grip_carrier STL, arm_home.step and export_arm.txt re-exported, DESIGN_NOTES entry"
```
