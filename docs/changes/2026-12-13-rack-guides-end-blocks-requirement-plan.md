# Rack guide blocks, curved fairing, screwed end blocks: requirement and plan

Branch `gripper-clock` (same worktree, on top of 5bd99b2; owner 2026-12-13: "Stack on top of our current changes in
this work tree"). Owner decisions 2026-12-12 / 13. Decision log: `DESIGN_NOTES.md`.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task.

## Purpose

Owner, 2026-12-12:
1. "we centered the holes on the rail so that we can add the top and bottom alignment blocks for the rack: where are they?" (they were left out of the last change).
2. "make the transition from the rail to the circle less ugly ... Fillet the part where it goes from the rail carrier to the stator face so that it's a nice curve."
3. "make the end blocks cover the whole end of the finger, and make it join with the rail carrier block with a screw parallel to the rail screws. Amend the current joint so that the rail carrier is the one with the nub that slots into the end blocks, which should give us more space for our screw".

## Before (5bd99b2), `parts/gripper_rack.py`

- `carrier()`: outline = ring circle (R 25) + a six-point polygon whose straight sides run from (0, +/-25) to (+/-45, +/-5); arms 10 wide to x = +/-80 (z 0 .. 12.4); end stops x 80 .. 83, z to 17.4; four snap grooves (r 2.0) at x = +/-70, y = +/-5. Nothing beside the racks.
- `end_cover()` (TPU, label `grip_end_cover_a/b`, STL `grip_end_cover`): a sleeve over each arm end, x 64 .. 87.1, y +/-8.6, z -3.6 .. 20.9, two ribs that snap into the grooves. No screw.
- Racks: back faces at y = -/+16.0, z 6.0 .. 11.6. Jaw's outer face at full open: x = 80.0, y +/-16, rack block z 6.0 .. 23.4, finger above it flat up to z = 29.8 (`Z_BLOCK1 + FINGER_SEAT`).
- Motor screws (clock 0): recesses (r 2.9) centred at (+/-7.94, +/-19.17) and (+/-19.17, +/-7.94).

## Owner decisions

| # | Decision |
|---|---|
| D1 | Two alignment blocks on the carrier, one behind each rack, between the level pairs of motor screws. Running gap to the rack's back: 0.2 mm. |
| D2 | Fairing: in the outline seen from above, the straight tapers become arcs tangent to the ring and to the arms. |
| D3 | End blocks cover the whole of the jaw's outer face; TPU, as the covers are. |
| D4 | The carrier carries a nub that slots into the end block (the snap ribs and grooves go); one screw per block, parallel to the rail screws: M2x10 into an M2x5 heat-set insert in the nub. |
| D5 | Design as shown to the owner 2026-12-12 (sizes below), built on `gripper-clock`. |

## Figures (shown to the owner 2026-12-12; mine unless marked)

| # | Figure | Why |
|---|---|---|
| A1 | Guide block: x -4.5 .. +4.5 (0.54 mm wall to each motor screw's head recess, whose edge is at 5.04); from 0.2 mm (owner) behind the rack's back, \|y\| = 16.2, out to the ring's outline; z from the ring plate (5.0) to the rack's top (11.6). One at +y, one at -y. | The rack blocks come no nearer than x = 5.0 (closed): 0.5 mm. |
| A2 | Fairing arc radius 35.625: tangent to the ring (R 25) and to the arm's side (y = 5) at x = 45, where the taper ends today. `(45^2 - (25^2 - 5^2)) / (2 (25 - 5))`. Owner sees the render before it is final. | Leaves 3.13 mm of plate outside the recesses at (19.17, 7.94) (measured 2026-12-13; "about 5 mm" as first written was the straight taper's figure). |
| A3 | Nub: the arm carried on past the rail's end, x 80 .. 88, y +/-5, z 0 .. 17.4 (today's stop is x 80 .. 83 at that height). Insert bore (M2, 5 long) in its top face at x = 84, relief hole of `F.M2.clear_d` below it through to the underside, as under the rail. | Walls round the 2.9 bore: 3.55 mm to the nub's sides, 2.55 to its end. |
| A4 | End block: x 80.0 .. 90.5 (2.4 mm end wall beyond the nub and its fit; "2.5" as first written did not add up), y +/-16, z 0 .. 29.8; vertical edges rounded `JAW_CORNER_R`; a socket the nub's shape plus 0.1 mm fit, open towards the carrier and underneath; pushed on along the rail. | Face at x = 80.0: the jaw meets it at the nominal 105 mm opening, as it meets the cover today. |
| A5 | Screw seat at z = 20.9 (3.4 mm of TPU and 0.1 fit over the nub's top), head in an access hole of `F.M2.cbore_d` from the seat up through the block's top. Joint: M2x10, `insert:5`, grip 3.5, of which 0.1 is fit that the screw closes (first declared as a gap that stays; review, 2026-12-13). Expected: 5.0 in the insert, tip 1.5 past it, in the relief hole. | As the rail's joint, with 1 mm more under the head. |
| A6 | Label and STL become `grip_end_block_a/b`, `grip_end_block` (no longer a cover). `parts/gripper_mech.py` keeps its own `end_cover` (not in the arm). | Name follows the part. |

## Requirements

| # | Requirement |
|---|---|
| R1 | `carrier()`: two guide blocks (A1), fused with the ring plate; the pinion's bore and the motor screws' recesses and driver access (straight up from each recess) stay clear. Rack to guide block: 0.2 mm at every opening tested (0, 52.5, 105), overlap 0. |
| R2 | `carrier()` outline: arcs (A2) replace the four straight tapers; the outline is tangent-continuous at both ends of each arc; the fairing leaves every motor screw recess at least 2 mm of plate (3.13 measured). The four recesses on the ring's own circle keep the 1.35 mm they had (ring 2 mm larger than the motor: not this change's). |
| R3 | `carrier()`: nubs (A3) replace the end stops; snap grooves removed; an M2 insert bore and relief hole in each nub; the rail's eight insert bores unchanged. |
| R4 | `end_block()` (A4, A5) replaces `end_cover()`; valid, one solid; no overlap with carrier, rail, carriages, rack blocks or fingers at openings 0 .. 105; jaw to end block 0.00 mm at 105 (touching, as today), air before that. |
| R5 | Joint `end_block` declared (2 screws) and tested by `checks/fastener_check.py`: 0 failures; BOM M2 x 10 qty 18, inserts M2 x 5 qty 10. No fastener figure in the part file. |
| R6 | `export/export_arm.py`, `views/gripper_rack_view.py`, `checks/loads.py` and anything else that names `grip_end_cover` follow the new label; the old STL is removed, the new one written. |
| R7 | `arm.py` 0 clashes; all `checks/*.py` exit 0; changed records explained (the gripper is 181 mm long, was 174.2: `j2_range_check`, `rest_contact`, `j6_sweep_check` may move). |

## Tasks

### Task 1: carrier (guide blocks, fairing, nubs)
- [ ] Record `carrier()` before: valid, solids, volume, bounding box.
- [ ] Constants beside the others, each with where it comes from: `GUIDE_GAP = 0.2` (owner), `GUIDE_HALF_L = 4.5`, `FAIR_X = 45.0`, `FAIR_R` computed from `R_RING`, `ARM_HALF_W`, `FAIR_X` (35.625), `NUB_L = 8.0`, `X_NUB_SCREW = X_STOP + NUB_L / 2`, `END_INSERT_L = 5`. `STOP_T` and the `SNAP_*`, `COVER_*` constants go when nothing uses them.
- [ ] Outline: build the plan as a face from the ring circle, the arm strip out to `FAIR_X` and four fillet patches (or one polyline-and-arc wire); verify tangency numerically (normals at the joins within 0.01 deg) and that the old polygon's area differs only in the four patches.
- [ ] Guide blocks: `_box(-GUIDE_HALF_L, GUIDE_HALF_L, s * (BLOCK_HALF_W + GUIDE_GAP), ..., Z_RING, Z_GEAR1)` intersected with the ring's cylinder; added before the bore and recess cuts so those still cut through.
- [ ] Nubs with the M2 insert bore and relief (`F.insert_bore(END_INSERT_L, size=F.M2)`, `F.clearance(F.M2, ...)`), mouths from one `_end_insert_mouths()`.
- [ ] Measure and report: rack back to guide block at openings 0 / 52.5 / 105; rack block to guide block (least, along x); guide block to recess cutters; plate outside each recess; walls round the nub's bore; carrier valid, one solid.
- [ ] Commit.

### Task 2: end block and its joint
- [ ] `end_block()` per A4 / A5; `parts()` places it as `grip_end_block_{name}`; `_end_block_seats()`; joint `end_block` in `joints()` with `head_part` per side (two joints, `end_block_a` / `_b`, if one head part per joint is required), `gap=COVER_FIT`-equivalent 0.1 declared.
- [ ] Rename users (R6); `git rm exports/stl/grip_end_cover.stl` happens at export time.
- [ ] Measure: block valid, one solid; overlaps with every other part at 0 / 26.25 / 52.5 / 78.75 / 105 (0 wanted); jaw to block distance at 105 and at 104; block volume.
- [ ] Run `views/gripper_rack_view.py` (its own overlap check) and `checks/fastener_check.py`: both clean; quote the `end_block` lines and the BOM.
- [ ] Commit.

### Task 3 (not for the implementer): reviews, `arm.py`, all checks, exports, renders, `DESIGN_NOTES.md`.
