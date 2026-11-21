# J1 thrust bearing (experiment): requirement

Branch `explore/j1-thrust-bearing`, worktree `.worktree/j1-thrust-bearing`, base `main` 954d60b.
Owner decisions 2026-11-21. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Experiment: not merged into `main` until the owner has seen it and decided.

## Why

Without a bearing the J1 motor's own output bearing carries the whole arm's tipping moment, about
12 N.m at full reach with 500 g in the gripper (hand sum: motors 6.0, payload 3.3, printed parts
guessed at 2.4). A thrust race beside the rotor turns most of that into a push on the race and a
pull on the rotor of about moment / 22.5 mm = 530 N. RobStride's allowable axial and moment loads
for the RS00 are not in `lib/`; not looked up.

## Scope

`params.py` (J1 block), `shoulder.py`, `shoulder_exploded.py`. The J2 axis rises; nothing above the
turret fork changes shape.

## Requirements

| # | Requirement | Source |
|---|---|---|
| R1 | Bearing: AXK3552 needle cage (35 x 52 x 2) between two AS3552 washers (1 mm), 4 mm stack. Same bearing as the J4 experiment, one size to buy. | owner |
| R2 | The bearing sits in a pocket that holds it properly, and that pocket is bolted to the J1 motor's front face. | owner |
| R3 | Pocket diameter 52.0 or 52.1 (52.1 modelled); not 52.2. | owner |
| R4 | The motor goes into the base sleeve from underneath. The sleeve has an inward flange on top; the motor's front face seats under it. | owner |
| R5 | Flange to motor: 6 x M3 countersunk on the stator's 50 mm circle, heads 0.2 mm below the pocket floor, under the lower washer. Flange 3.5 mm, M3x8 goes 4.3 mm into the stator (limit 5.0). | agent, owner chose "3552 over the screws" |
| R6 | The motor's rear cap touches nothing (3 mm above the board), so the motor's length tolerance (51 +/- 1) does not reach the bearing. | agent |
| R7 | Pocket 2.5 mm deep: holds the lower washer and 1.5 mm of the cage; 1.5 mm of air between its rim and the fork. Six scallops in the rim give access to the screw heads, which sit 1 mm inside the pocket wall. | agent |
| R8 | `j1_spacer` 6.5 mm, stepped: 34 mm through the flange and the lower washer, 34.9 mm in the cage and the upper washer, which it centres. Print 6.4 / 6.5 / 6.6 and pick the fit. | agent |
| R9 | Fork floor 9 mm (was 6): the trough for J2's plug cut 0.8 mm through the 6 mm floor, under the bearing's track. 2.2 mm is left. | agent |
| R10 | Rotor screws M3x16, heads sunk 4 mm in the fork floor, 4.5 mm into the rotor (limit 5.0). | agent |
| R11 | J2 axis height 104.6 mm (99.1 on `main`). | follows |

## Not in scope / not done

- Print orientation of the sleeve is not settled (see `DESIGN_NOTES.md`).
- Nothing is sized for load. No screws modelled.
- Bearing sizes are catalogue values; no part measured.
