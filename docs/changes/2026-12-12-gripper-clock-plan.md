# Carrier screws levelled, side screw moved, pinion on countersunk M4x8: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Gripper motor at clock 0 so the carrier's eight screws sit symmetric about the rail; the ring's and disc's holes follow; the pinion gets a 5.5 mm flange, teeth down to it and 3 x M4x8 DIN 7991 countersunk screws.

**Architecture:** One parameter (`params.GRIP_MOTOR_CLOCK`) turns the motor; `parts/gripper.py` derives the rear screws from it and takes a new side angle and a `DISC_CLOCK` for the disc's rotor pattern. `fasteners.py` gains a countersunk M4 size with its cutter and head shape; `checks/fastener_check.py` tests a countersunk head as a cone. `parts/gripper_rack.py` rebuilds `pinion()`.

**Tech stack:** Python 3.13, build123d (`~/.fluentcad/venv/bin/python`, from the worktree root with `PYTHONPATH=.`).

Requirement: `docs/changes/2026-12-12-gripper-clock-requirement.md` (D1 to D6, A1 to A8, R1 to R8).
Worktree: `.worktree/gripper-clock`, branch `gripper-clock`, base `rail-inserts` 7eb414e.

---

## Blast radius

- `P.GRIP_MOTOR_CLOCK` is read by `params.motor_mounts` (el05_grip), `parts/gripper_rack.py` and `parts/gripper_mech.py` (`MOTOR_ANGLE`), `checks/d405_check.py`, `checks/joint_check.py`, `views/gripper_exploded.py`, `views/gripper_view.py`. The motor's plug turns 8 deg with it: `d405_check` and `arm.py` show whether it still clears the pads and the mount.
- `gripper.REAR_XY` is read by `checks/joint_check.py`. `SIDE_ANGLES` by `gripper.py` only; `joint_check.py` builds the 0 deg head bore by hand (stays).
- The disc's rotor pattern turned by `DISC_CLOCK`: `fastener_check` already allows a rotor's holes one common turn (it prints it); `arm.py` uses the EL05 without pins at J6; `checks/roll_check.py` tests the pins at q6 = 0 and must turn the disc back by `DISC_CLOCK`.
- The pinion's rotor pattern turned against its teeth: the same common-turn rule covers `pinion_rotor`. Check how `arm.py` treats the gripper motor's pins against the pinion today and keep that treatment.
- `F.M4_BUTTON`: used by `gripper_rack.py` (pinion) and named in `fasteners.py` / `fastener_check.py`; `git grep M4_BUTTON` before removing it. If `parts/gripper_mech.py` uses it, it stays.
- `fastener_check` rule 2 (head as a cylinder, bearing ring under the seat) must not change for cap and button heads.
- Outputs: `fastener_check.txt`, `bom_fasteners.txt`, `joint_check.txt`, `roll_check.txt`, `d405_check.txt`, `loads.txt`, `j2_range_check.txt`, `j6_sweep_check.txt` may move. Every changed line is accounted for.

## Files

| File | Change |
|---|---|
| `params.py` | `GRIP_MOTOR_CLOCK = 0.0`, comment. |
| `parts/gripper.py` | rear angles derived; `SIDE_ANGLES`; `DISC_CLOCK`; docstring. |
| `fasteners.py` | `M4_CSK`, `countersink()`, countersunk `Joint.head()`; `M4_BUTTON` out if unused. |
| `parts/gripper_rack.py` | `pinion()`, `Z_FLANGE`, `_pinion_seats()`, joint `pinion_rotor`, comments. |
| `checks/fastener_check.py` | countersunk head rule; BOM head name. |
| `checks/roll_check.py`, `checks/joint_check.py`, views | follow the code. |
| records, exports, `DESIGN_NOTES.md` | regenerated / entry. |

---

### Task 1: motor clock, ring, disc

**Files:** `params.py`, `parts/gripper.py`, `checks/roll_check.py`.

- [ ] **Step 1: Record before.** Build `G.ring()`, `G.j6_disc()`, `gripper_rack.carrier()`; print valid, solids, volume. Keep.
- [ ] **Step 2: `params.py`.** `GRIP_MOTOR_CLOCK = 0.0  # deg (owner, 2026-12-09; was 8.0, which put the motor's rear screws at 45/135/225/315 in the ring): the motor's eight front holes (22.5 + 45k) now sit symmetric about the rail, so the carrier's screws are level in pairs; its rear screws are at 37/127/217/307 in the ring`.
- [ ] **Step 3: `parts/gripper.py`.**

```python
SIDE_ANGLES = (0.0, 105.0, 240.0)  # side screws. 105 was 120 until 2026-12-12: with the motor at clock 0 a rear screw sits at 127 (owner: "we can move the side screw if needed"). Probed: 1.83 mm to that rear screw's recess in the ring
REAR_ANGLES = tuple(a + P.GRIP_MOTOR_CLOCK for a in E.STATOR_REAR_MOUNT_ANGLES_DEG)  # gripper motor's 4 rear-cap screws, in this file's frame: 37 / 127 / 217 / 307 with the motor at clock 0
DISC_CLOCK = -15.0  # deg: the disc's rotor pattern (3 x M4, 3 pins) turned against the ring, so the side holes and rim scallops miss it (probed 2026-12-12: thinnest wall 0.69 mm, an M4 recess to a scallop). With J6 at its zero the gripper therefore sits 15 deg from where the rotor's own pattern would put it; J6's zero is set to suit (owner: the disc turns on the J6 face, how it is clocked does not matter)
```

`_disc_rotor_seats()` returns `Rot(0, 0, DISC_CLOCK) * F.seat(...)` for each hole; in `j6_disc()` the pin holes are cut at `ROTOR_DOWEL_PINS_XY` turned by `DISC_CLOCK` (one small helper `_turned(xy)`); the comment on `M4_USED` gives the angles after the turn (75.4 / 195.4 / 315.4). Module docstring: the side screws' angles; "The side screw at 0 deg lies under the +X tongue" stays true.
- [ ] **Step 4: `checks/roll_check.py`.** `plate = Rot(0, 0, -gripper.DISC_CLOCK) * gripper.j6_disc()` with a comment (the motor model's rotor is at its own zero; the disc is clocked against it).
- [ ] **Step 5: Build and measure.** Ring, disc, carrier: valid, one solid. With `distance_to` between the cutters (as the scratch probe did), report: ring side hole (105) to the rear screw's cutters; disc: side cutters to M4 cutters, to pin holes, to scallops; scallops to M4 cutters; nut slot to nut slot. Expected about 1.83, 0.77, 1.33, 2.37, 0.69, 2.56. A wall under 0.5 mm: stop and report.
- [ ] **Step 6: Run** `checks/roll_check.py`, `checks/joint_check.py`, `checks/d405_check.py`. Expected: `q6=0: no overlap`; ring screw heads 0 overlap with the disc; ring against the gripper motor 0. Read the diffs.
- [ ] **Step 7: Commit** (`params.py`, `parts/gripper.py`, the three checks' files).

### Task 2: countersunk M4 in `fasteners.py`

- [ ] **Step 1: Failing check** (python snippet): `F.M4_CSK.head == "countersunk"`, `head_d == 8.0`, `head_h == 2.3`; `F.countersink(F.M4_CSK)` has its widest circle (8.4) at z = 0 and its apex side below, bounding box z from about -2.15 (where the cone meets the 4.1 hole) to +1.0 (a cylinder of the countersink's width above the face, as the other cutters have); `F.countersink(F.M3)` raises ValueError; a `Joint(size=F.M4_CSK, ...).head()` lies wholly at z <= 0, 8.0 wide at z = 0, and its volume is that of a cone frustum 8.0 -> 4.0 over 2.0 plus nothing above.
- [ ] **Step 2: Implement.**

```python
# M4 countersunk (the rack gripper's three pinion screws since 2026-12-12; owner: DIN 7991). Head 8.0 across (7.64 min), 2.3 tall, 90 deg: supplier tables, 2026-12-12, not the standard itself.
# The head is flush with the face it is sunk in: a Joint's seat is on that face and its length is counted from there (a countersunk screw's length includes its head).
M4_CSK = dataclasses.replace(M4, name="M4 countersunk", head="countersunk", head_d=8.0, head_h=2.3, cbore_d=None, sink=None)
CSK_M4_D = 8.4  # countersink across, at the face: the most the pinion's teeth leave (8.4 clears them by 0.01 mm, probed 2026-12-12). Not the owner's
CSK_ANGLE = 90.0  # deg, included
```

`countersink(size, above=1.0)`: cone from `CSK_M4_D` at z = 0 down to `size.clear_d`, plus a cylinder `CSK_M4_D` wide `above` over the face; ValueError unless `size.head == "countersunk"`. `Joint.head()`: for a countersunk size, a cone `head_d` at z = 0 narrowing at 90 deg to `size.d`, below the seat (no washer allowed: ValueError in `__post_init__`). `Joint.shank()` unchanged (from the seat down `length`). `Size.head`'s comment names 'countersunk'. `SIZES` gains `M4_CSK`. `M4_BUTTON`: remove with its comment if `git grep` finds no user but the pinion (done in Task 3 if so).
- [ ] **Step 3: Run the check; commit.**

### Task 3: pinion

**Files:** `parts/gripper_rack.py`.

- [ ] **Step 1: Record before**: `pinion()` valid, solids, volume, bounding box.
- [ ] **Step 2: Implement.**
  - `Z_FLANGE = 5.5  # pinion's rotor flange (owner, 2026-12-12: 3 x M4x8 DIN 7991 countersunk, flush; 8 - 5.5 = 2.5 mm into the rotor, limit 2.7). 0.5 mm under the racks. Was 3.5 under M4x6 button heads`. `Z_GEAR0` stays 6.0 (the racks' underside); a new `Z_TEETH0 = Z_FLANGE` for the pinion's teeth; fix the comments on `Z_GEAR0`, `PINION_TEETH`, the fasteners block.
  - `PINION_HOLE_CLOCK`: the angle that puts a tooth gap's centre on each of the three screws. Derive it, do not guess: the gear has a tooth at -Y at pinion angle 0 (see the comment by `RACK_CENTER_X`), so gaps are at 270 + 15 + 30k; the angle is the smallest turn that moves hole `M4_USED[0]` (90.4 deg) onto a gap centre. Verify on the built part (Step 3).
  - `_pinion_seats()`: seats on the flange's top (z = `Z_FLANGE`), turned by `PINION_HOLE_CLOCK`.
  - `pinion()`: flange 0 .. `Z_FLANGE`; `SpurGear` of thickness `Z_GEAR1 - Z_FLANGE` centred between; no stem; per seat `F.clearance(F.M4_CSK, Z_FLANGE + 1)` and `F.countersink(F.M4_CSK)`; pin pockets blind, from z = -1 to `PINION_PIN_DEPTH = 3.6` (comment: pins stand 3.0; through holes would cut the teeth), at the pins' positions turned by `PINION_HOLE_CLOCK`. Docstring rewritten (it says the heads are outside the teeth: they are not).
  - `moving_joints()`: `F.Joint(name="pinion_rotor", size=F.M4_CSK, length=8, ...)`.
- [ ] **Step 3: Build and measure.** Valid, one solid. The gear alone (`SpurGear`, placed as in the part) against each countersink cutter and against each head cone: overlap volume 0 and the distance (expected about 0.01 and 0.21). If the 8.4 countersink cuts a tooth, lower `CSK_M4_D` in 0.1 steps to the largest that does not, and report. Pin pocket to countersink, to the teeth's root: distances. Flange top to rack underside: 0.5.
- [ ] **Step 4: `git grep M4_BUTTON`**; remove it from `fasteners.py` and `fastener_check.py`'s texts if unused.
- [ ] **Step 5: Commit.**

### Task 4: `checks/fastener_check.py`

- [ ] **Step 1: Red.** Run it: expect the pinion's head lines to fail or misreport (cylinder head rule on a countersunk screw). Keep the output.
- [ ] **Step 2: Rule 2 for a countersunk head.** In `check_joint`: head overlap test uses `j.head()` shrunk by nothing (the cone is `head_d`, the countersink wider: it must overlap no part and no motor). Bearing: a conical shell just outside the countersink's cone (0.1 thick, over the head's height) lies at least `BEAR_MIN` in `j.head_part`. Text of the line says "countersunk head 8.0 x 2.3, flush". Module docstring rule 2 gains the sentence. Cap and button lines unchanged.
- [ ] **Step 3: Rule 9 and BOM.** The countersink is not a screw-sized hole (cone); the 4.1 hole below it is found as before. BOM head word from `size.head`. `sizes:` line prints the countersunk size sensibly ("countersink 8.4 x 90 deg").
- [ ] **Step 4: Green.** Exit 0, `FAILURES: 0`. `pinion_rotor` (closed and open): each screw on its own rotor hole, common turn printed; 2.50 mm past the hole's face; margin to the 2.7 limit +0.20. `git diff` of `fastener_check.txt` against `rail-inserts`: only `carrier_stator`, `ring_rear`, `ring_side`, `j6_disc_rotor`, `pinion_rotor`, the sizes line and the BOM may change; explain each.
- [ ] **Step 5: Mutation.** Temporarily set the pinion joint's length to 12: the tip limit must fail. Restore from git.
- [ ] **Step 6: Commit.**

### Task 5: every check, exports, notes

- [ ] `arm.py` (0 clashes, 7 poses) and every `checks/*.py`, one after another, outputs kept outside the repo; exit codes listed. Never two runs at once; stop a run only by the PID you started.
- [ ] `export/export_arm.py`: `grip_carrier`, `grip_ring`, `grip_j6_disc`, `grip_pinion` STLs, STEP and `export_arm.txt` change; anything else that changes is explained.
- [ ] Views that draw the gripper motor (`views/gripper_*.py`): they read `GRIP_MOTOR_CLOCK` / `MOTOR_ANGLE`; confirm by reading, do not regenerate `renders/`.
- [ ] `DESIGN_NOTES.md` entry in the file's style: owner's decisions, the three probed choices (side 105, disc clock -15, countersink 8.4) with the walls measured on the built parts, J6's zero shift, check results, what was not done.
- [ ] Commit.
