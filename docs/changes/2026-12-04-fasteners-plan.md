# Fastener table, declared screws, checked BOM: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Every screw, insert and nut dimension comes from `fasteners.py`; every screw in the arm is declared with its length where its holes are cut; `checks/fastener_check.py` proves each declared screw fits; the BOM is written from the same declarations.

**Architecture:** `fasteners.py` (new, top level, imports only build123d) holds the size table, hole cutters and a `Joint` record. Each part module cuts its holes with those cutters and returns its joints from a `*_joints()` function, in the same frame as its `*_parts()`. `arm.py` places joints with the link frames it already uses for parts. The check models each screw as a head and a shank and tests it against the assembled solids.

**Tech stack:** Python 3.13, build123d 0.12 (`~/.fluentcad/venv/bin/python`, run from the worktree root with `PYTHONPATH=.`).

Requirement: `docs/changes/2026-12-04-fasteners-requirement.md` (D1 to D6, A2 to A11, R1 to R7).
Worktree: `.worktree/fasteners`, branch `fasteners`, base `main` c70de15.

---

## Blast radius

- D5 changes every screw hole in every printed part (M3 3.4 -> 3.1, M4 4.4 / 4.5 -> 4.1, M3 heads 6.0 -> 5.8 at most sites, M4 heads 7.6 -> 7.2 in links and shoulder). Outsides do not change; hole walls do.
- D2 changes every insert bore: pads 4.05 -> 3.8, pivot clamps 4.6 -> 3.8, lid bosses 4.0 -> 3.8.
- Checks that probe holes with pins (`dovetail_check.py`: 1.5 mm radius pins, 2.75 mm nut discs) keep working: 1.5 < 1.55.
- `checks/body_check.py` probes lid-screw counterbores on a 2.3 mm circle (between hole and counterbore): 1.55 < 2.3 < 2.9, still valid.
- STL names and part labels do not change. `exports/` is not regenerated (out of scope).
- Dormant code (`_elbow_plate`, `_j4_mount`, `_j4_cap`, used only with `ELBOW_HOUSING = False`) takes the table's sizes but declares no joints; a comment says so.

## Files

| File | Change |
|---|---|
| `fasteners.py` | Create: table, cutters, `Joint`. |
| `parts/links.py`, `shoulder.py`, `wrist.py`, `gripper.py`, `gripper_mech.py`, `d405_mount.py` | Remove own fastener constants and bare numbers; cut with `fasteners`; add `*_joints()`. |
| `arm.py` | Add `build_joints(pose)`. |
| `checks/fastener_check.py` | Create. Writes `checks/fastener_check.txt` and `exports/bom_fasteners.txt`. |
| `checks/dovetail_check.py`, `body_check.py` | Read sizes from `fasteners` where they name `links.SCREW_R`, `PLATE_HEAD_R`, `NUT_*`. |
| `DESIGN_NOTES.md` | Entry. |

---

### Task 1: `fasteners.py`

**Files:** Create `fasteners.py`.

- [ ] **Step 1: Write the module**

```python
"""Fastener table for the whole arm: one size per hole, the cutters that make them, and the record of each screw.
Owner, 2026-12-04: M3 clearance 3.1, M4 clearance 4.1, M3 cap-head counterbore 5.8, M4 7.2; M3 heat-set inserts are
4.0 mm outside, bore 3.8; inserts 3 / 5 / 8 mm long; screws 6 / 8 / 10 / 12 / 18 mm long.
No part file may define a screw, head, insert or nut dimension of its own (checks/fastener_check.py greps for it).
"""
from dataclasses import dataclass
import math

from build123d import Cone, Cylinder, Location, Pos, RegularPolygon, extrude

SCREW_LENGTHS = (6, 8, 10, 12, 18)  # owner
INSERT_LENGTHS = (3, 5, 8)  # owner


@dataclass(frozen=True)
class Size:
    name: str
    d: float  # thread, nominal
    clear_d: float  # through hole
    head_d: float  # cap head, as bought
    head_h: float
    cbore_d: float  # counterbore for that head
    sink: float  # counterbore depth: head_h + 0.2, head just below the face
    nut_af: float  # pocket for a hex nut, across flats (0: no nut of this size in the arm)
    nut_h: float  # pocket depth
    min_engage: float  # thread a screw must be in (not the owner's; nothing calculated)


M3 = Size("M3", 3.0, 3.1, 5.5, 3.0, 5.8, 3.2, 5.7, 3.0, 3.0)
M4 = Size("M4", 4.0, 4.1, 7.0, 4.0, 7.2, 4.2, 0.0, 0.0, 4.0)
# M2 (rail and carriage screws): figures moved from parts/gripper_mech.py unchanged; the owner named M3 and M4 only.
M2 = Size("M2", 2.0, 2.4, 3.8, 2.0, 4.4, 2.2, 0.0, 0.0, 2.0)

INSERT_M3_OD = 4.0  # owner
INSERT_M3_BORE_D = 3.8  # owner
INSERT_EXTRA = 0.5  # bore is this much deeper than the insert
INSERT_LEAD = 0.5  # 45 deg lead-in at the mouth


def clearance(size: Size, depth: float):
    """Through hole from the seat (z = 0) down to z = -depth, and 1 mm above the seat."""
    return Pos(0, 0, (1 - depth) / 2) * Cylinder(size.clear_d / 2, depth + 1)


def counterbore(size: Size, above: float = 1.0, sink: float = None):
    """Room for the cap head: from the seat (z = 0) up `sink` (the face the head is sunk from) and `above` beyond it."""
    h = (size.sink if sink is None else sink) + above
    return Pos(0, 0, h / 2) * Cylinder(size.cbore_d / 2, h)


def insert_bore(length: int, through: float = 0.0):
    """Bore for an M3 heat-set insert `length` long, pressed in along -Z from a face at z = 0. `through` > 0 adds a
    screw clearance hole on to z = -through, so a long screw passes instead of bottoming."""
    assert length in INSERT_LENGTHS, length
    r, depth, lead = INSERT_M3_BORE_D / 2, length + INSERT_EXTRA, INSERT_LEAD
    tool = Pos(0, 0, -depth / 2) * Cylinder(r, depth)
    tool = tool + Pos(0, 0, -lead / 2) * Cone(r, r + lead, lead) + Pos(0, 0, 0.5) * Cylinder(r + lead, 1.0)
    if through > depth:
        tool = tool + Pos(0, 0, -(depth + through) / 2) * Cylinder(M3.clear_d / 2, through - depth + 0.2)
    return tool


def nut_pocket(size: Size, depth: float = None, above: float = 0.0):
    """Hex pocket, flats along X, from z = 0 down `depth` (default size.nut_h) and `above` over the face."""
    depth = size.nut_h if depth is None else depth
    return Pos(0, 0, -depth) * extrude(RegularPolygon(size.nut_af / math.sqrt(3), 6), depth + above)


@dataclass(frozen=True)
class Joint:
    """One group of identical screws. seats: Locations in the frame of the part list that owns the head; origin on
    the face the head's underside bears on, +Z out through the head (the screw runs along -Z).
    into: 'insert:<length>' | 'nut' | 'thread:<what>' | 'free:<reason>' (not checked for engagement, reason shown in the BOM)."""
    name: str
    size: Size
    length: int
    seats: tuple
    into: str
    head_part: str  # label of the printed part the head sits in

    def at(self, frame: Location) -> "Joint":
        return Joint(self.name, self.size, self.length, tuple(frame * s for s in self.seats), self.into, self.head_part)

    def head(self):
        return Pos(0, 0, self.size.head_h / 2) * Cylinder(self.size.head_d / 2, self.size.head_h)

    def shank(self):
        return Pos(0, 0, -self.length / 2) * Cylinder(self.size.d / 2, self.length)
```

- [ ] **Step 2: Run it**

Run: `PYTHONPATH=. ~/.fluentcad/venv/bin/python -c "import fasteners as F; print(F.insert_bore(5).is_valid, F.counterbore(F.M3).volume > 0, F.nut_pocket(F.M3).is_valid)"`
Expected: `True True True`

- [ ] **Step 3: Commit** `git add fasteners.py docs/changes/2026-12-04-fasteners-*.md && git commit -m "fasteners.py: one size table, hole cutters, Joint record (owner's sizes)"`

---

### Task 2: sizes from the table, part by part (geometry changes here)

One commit per file. In each file: delete the listed constants, replace each use, keep every position and depth as it is. Sink depths that differ from the table (listed) are passed explicitly and kept, because they set how far the screw reaches.

**`parts/links.py`** (`import fasteners as F`)

| Remove | Replace uses with |
|---|---|
| `SCREW_R` | `F.M3.clear_d / 2` |
| `PLATE_HEAD_R`, `CAP_HEAD_R`, bare `3.0` at the J4 cup floor | `F.M3.cbore_d / 2` |
| `PLATE_HEAD_SINK`, `CAP_HEAD_SINK`, `ROLL_POCKET`, bare `3.2` | `F.M3.sink` |
| `M4_R`, `M4_HEAD_R`, `M4_HEAD_SINK` | `F.M4.clear_d / 2`, `F.M4.cbore_d / 2`, `F.M4.sink` |
| `NUT_AF`, `NUT_H` | `F.M3.nut_af`, `F.M3.nut_h` |
| `PIVOT_INSERT_R` (2.3) | `F.INSERT_M3_BORE_D / 2` |
| bare `2.0` in `_body.lid_screw` (lid insert) | `F.INSERT_M3_BORE_D / 2` |

`links.SCREW_R` is read by `wrist.py`, `shoulder.py`, `gripper.py`, `checks/dovetail_check.py`: change those reads in the same commit so the tree builds.

**`parts/shoulder.py`**: remove `CAP_HEAD_R`, `CAP_HEAD_SINK`, `M4_R`, `M4_HEAD_R`, `M4_HEAD_SINK`, `M3_HEAD_R`. Keep `ROTOR_HEAD_SINK = 3.5` (named, with its comment: it sets the M3x18's reach). `FLANGE_HOLE_R = 2.75` (M5 to the board) stays: no M5 in the table, noted in the BOM as `free:board`.

**`parts/wrist.py`**: remove `HEAD_SINK`, `SLEEVE_SCREW_R`, `SLEEVE_HEAD_R`; bare `3.0` (four places) -> `F.M3.cbore_d / 2`; bare `2.3` -> `F.INSERT_M3_BORE_D / 2`. Keep the two sinks that are not 3.2 as named constants: `J5_STATOR_SINK = 3.5`, `SLEEVE_HEAD_H = 3.0`.

**`parts/gripper.py`**: remove `M4_CLEAR_R`, `M4_HEAD_R`, `M3_HEAD_R`, `M3_HEAD_SINK`, `INSERT_R`, `INSERT_DEPTH`, `INSERT_LEAD`; `insert_bore()` becomes a placement of `F.insert_bore(PAD_INSERT_L)` with `PAD_INSERT_L = 5` (bore 5.5 deep; 6.2 today, 1.7 mm under it, so 8 does not fit: A7). Keep `NUT_W`, `NUT_T`, `NUT_HALF_H` (a slot, not a pocket; `NUT_W` reads `F.M3.nut_af`). `HEAD_STEP` stays.

**`parts/gripper_mech.py`**: remove `M2_R`, `M3_R`, `M4_R`, `M3_HEAD_R`, `M3_HEAD_H`, `M4_HEAD_R`, `CARRIER_HEAD_R`, `CARRIER_HEAD_SINK`. `FINGER_HEAD_R = 3.0` stays (it is also a fillet radius; comment says so). Round nut pocket `NUT_R`: try `F.nut_pocket(F.M3, NUT_H)`; if `grip_crank` is invalid or its check fails, keep the round pocket, named in `fasteners.py` as `M3_NUT_ROUND_R = 3.3` with the reason (A8).

**`parts/d405_mount.py`**: remove `SCREW_CLEAR_R`.

- [ ] **Step 1 (per file):** make the replacements.
- [ ] **Step 2 (per file):** `PYTHONPATH=. ~/.fluentcad/venv/bin/python -c "from parts import <module> as m; [print(l, s.is_valid, len(s.solids())) for fn in (<its *_parts functions>) for l, s, _ in fn()]"`. Expected: every line `True 1`.
- [ ] **Step 3 (per file):** commit.
- [ ] **Step 4 (after the last file):** run `arm.py` and every `checks/*.py`. Expected: `CLASHES ... 0`, every `FAILURES: 0`, `overlapping pairs: 0`. A failure caused by a smaller hole (a pin that no longer passes) is a finding: report it, do not widen the hole.
- [ ] **Step 5:** commit the regenerated `checks/*.txt`.

---

### Task 3: declare the joints

Each part module gets `*_joints()` beside each `*_parts()`, returning `[F.Joint]` in the same frame. The seat `Location`s are built from the same loop variables that cut the holes, in the same function or a helper both call, so a moved hole moves its screw.

Length rule for every site: grip = plastic (and spacer) between the head's seat and the mouth of the thread; choose the shortest length in `F.SCREW_LENGTHS` with `length - grip >= min(size.min_engage, thread depth)` and `length - grip <= thread depth - 0.3` (blind) . If none exists, the site is reported to the owner with its grip and thread depth; nothing is resized without asking.

Sites (from the code on c70de15; "comment" = length written in a comment today, to be confirmed by the check):

| Module | Joint | Screws | Into |
|---|---|---|---|
| shoulder | `j1_stator` | 6 x M3 (comment: M3x6) | thread: RS00 stator front, 5.0 deep |
| shoulder | `j1_rotor` | 6 x M3 (comment: M3x18) through fork floor and spacer | thread: RS00 rotor, 5.8 deep |
| shoulder | `j2_rotor` | 6 x M4 (comment in params: M4x10) through fork wall and spacer | thread: RS10P rotor, 4.8 deep |
| shoulder | `base_to_board` | 4 x M5 | free:board |
| links | `ua_plate_<j2,j3>_<motor,pivot>` | 4 x M3 each (16) | nut |
| links | `ua_stator_<j2,j3>` | 6 x M4 each | thread: RS10P stator front, 5.2 deep |
| links | `ua_rear_<j2,j3>` | 4 x M3 each | thread: RS10P rear, 4.0 deep (drawing) |
| links | `ua_pivot_<j2,j3>` | 1 x M3 each, through sleeve and ring | insert in the pivot plate |
| links | `ua_lid`, `fa_lid` | 6 x M3 each | insert in the body's bosses |
| links | `elbow_j3_rotor` | 6 x M4 through cheek and spacer | thread: RS10P rotor |
| links | `elbow_j4_stator` | 6 x M3 | thread: RS00 stator front |
| links | `roll_end_rotor` | 6 x M3 through end plate and spacer | thread: RS00 rotor |
| links | `roll_end_legs`, `j5_bracket_legs` | 8 x M3 each | nut |
| wrist | `j5_stator` | 6 x M3 | thread: RS00 stator front |
| wrist | `j5_rear` | 4 x M3 | thread: RS00 rear, 3.9 deep |
| wrist | `j5_rotor` | M3 through carrier leg and spacer (count from the code) | thread: RS00 rotor |
| wrist | `j5_pivot` | 1 x M3 through the sleeve | insert in the bracket's boss |
| wrist | `j6_rear` | 4 x M3 | thread: EL05 rear, 1.7 deep |
| gripper | `j6_disc_rotor` | 3 x M4 (comment: M4x8) | thread: EL05 rotor, 2.8 deep |
| gripper | `ring_rear` | 4 x M3 | thread: EL05 rear, 1.7 deep |
| gripper | `ring_side` | 3 x M3 | nut (slot in the disc) |
| d405_mount | `d405_to_pad` | 4 x M3 (comment: M3x10) | insert:5 in the pad |
| d405_mount | `d405_camera` | 2 x M3 | free:camera thread, "length to suit" in the code |
| gripper_mech | `carrier_stator` | 8 x M3 (comment: M3x8) | thread: EL05 stator front, 4.8 deep |
| gripper_mech | `crank_rotor` | 3 x M4 (comment: M4x8) | thread: EL05 rotor, 2.8 deep |
| gripper_mech | `crank_rod_<a,b>`, `rod_pin_<a,b>` | 1 x M3 each | nut |
| gripper_mech | `rail`, `carriage_<a,b>` | M2 (counts from the code) | free:rail and carriage threads, depth not in lib |
| gripper_mech | `finger_<a,b>` | 4 x M3 each | from the code (nut or thread in the jaw block: read `jaw_block()` first) |

The two EL05 threads (1.7 and 2.8 mm) are shallower than `min_engage`; the rule above then asks for the whole thread less 0.3 mm. If no listed length lands in that window the site is reported, not forced.

`arm.py`: add

```python
def build_joints(pose: str = "home") -> list:
    """Every declared screw group, placed like the parts of its link."""
    f = P.frames(**P.POSES[pose])
    out = []
    for frame, joints in _joint_stock(f):  # same frames, same order as build_links
        out += [j.at(frame) for j in joints]
    return out
```

with `_joint_stock` mirroring the frame each group gets in `build_links` (read `build_links` and reuse its locations; do not restate them).

- [ ] **Step 1 (per module):** add `*_joints()`; **Step 2:** `python -c` print of each joint: name, size, length, count, into; **Step 3:** commit.

---

### Task 4: `checks/fastener_check.py`

For the arm at `home` (and `grip_open` parts for the gripper), with `parts = arm.build_links("home")`, `motors = arm.build_motors("home")`, `joints = arm.build_joints("home")`. `TOL = 0.01` mm3. One `expect` line per joint and rule, in the style of `checks/dovetail_check.py`:

1. **Names unique**; `length in F.SCREW_LENGTHS`; insert lengths in `F.INSERT_LENGTHS`.
2. **Head**: `seat * joint.head()` overlaps no printed part and no motor; a disc `head_d` wide 0.1 mm under the seat lies >= 90 % inside `head_part` less its hole (the head bears on something).
3. **Shank**: `seat * joint.shank()` overlaps no printed part. (Holes are 3.1 / 4.1, shank 3.0 / 4.0.)
4. **thread:** the screw's axis passes within 0.2 mm of a hole from the motor lib's `mounting_hole_locations()` placed by `P.motor_mounts`; engagement = length - (seat to that hole's mouth along the axis); `min(min_engage, depth) <= engagement <= depth - 0.3`, depth from `lib/*_spec.json`.
5. **insert:L**: below the shank's entry into the insert's part, a pin `INSERT_M3_BORE_D - 0.1` wide and `L + 0.3` long overlaps nothing (the bore is there and deep enough); a sleeve 0.6 to 1.6 mm outside the bore over that length is >= 99.9 % one printed part; engagement = length - grip >= `min(min_engage, L)`; if the bore is blind, tip <= bore bottom - 0.3.
6. **nut**: a disc 5.5 across (M3) and 2.4 thick, at the pocket, overlaps nothing; the shank's tip is at or past the nut's far face.
7. **free:** listed, not checked for engagement; the reason is printed.
8. **Grep gate (R2)**: fails if any `parts/*.py` matches `^[A-Z0-9_]*(SCREW_R|M[234]_R|HEAD_R|INSERT_R|CLEAR_R)\b.*=` (allow-list: `FINGER_HEAD_R`) or a `Cylinder(` / `_cyl_?(` call whose first argument is one of the literals `1.55 1.7 2.0 2.025 2.2 2.25 2.3 2.9 2.95 3.0 3.1 3.6 3.8`.

Output: `checks/fastener_check.txt` (all lines, `FAILURES: n`), exit 1 on failure; and `exports/bom_fasteners.txt`:

```
screws
  M3 x 6   cap head   qty 6    j1_stator (6)
  ...
inserts
  M3 x 5   qty 16   pads (12), ...
nuts
  M3 hex   qty ...
not checked
  M5 ... base_to_board: board
```

- [ ] **Step 1:** write the check with rules 1 to 3 and 8; run; every failure is either a wrong declaration (fix it) or a real misfit (list it).
- [ ] **Step 2:** rules 4 to 7, one at a time, running after each.
- [ ] **Step 3:** negative test: temporarily declare `j1_stator` as M3x12; the check must fail on rule 4 (bottoms out). Restore.
- [ ] **Step 4:** BOM writer; commit.

---

### Task 5: report and records

- [ ] Insert-site list for the owner (R7): site, plastic available, insert length chosen, what an M3x8 would need.
- [ ] List of sites where no D4 length fits, with grip and thread depth.
- [ ] Render sheets (`fluentcad-py fluentcad_inspect.py render_sheet`) of any part whose outside or pockets visibly changed (expected: `grip_crank` if its nut pocket becomes a hex).
- [ ] `DESIGN_NOTES.md` entry; rerun `arm.py` and all checks one last time; commit.
- [ ] Do not merge; do not rebase `explore/plate-inserts` until the owner says.

## Self-review

- R1: Task 1. R2: Task 2 and rule 8. R3: Task 3. R4: Task 4 rules 1 to 7. R5: Task 4 BOM. R6: Task 2 step 4, Task 5. R7: Task 5.
- Not known until the code is read: screw counts at `j5_rotor`, the M2 groups, how the fingers are held. The tables say so; Task 3 reads them from the code.
- `Size`, `Joint`, `clearance`, `counterbore`, `insert_bore`, `nut_pocket`, `build_joints` are named the same in every task.
