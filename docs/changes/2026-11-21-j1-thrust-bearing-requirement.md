# J1 thrust bearing (experiment): requirement

Branch `explore/j1-thrust-bearing`, worktree `.worktree/j1-thrust-bearing`, base `main` 954d60b.
Owner decisions 2026-11-21. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Merged into `main` on 2026-11-22 on the owner's word (after the folder reorganisation c759a6d), as a print-and-try design.

## Why

Without a bearing the J1 motor's own output bearing carries the whole arm's tipping moment, about
12 N.m at full reach with 500 g in the gripper (hand sum: motors 6.0, payload 3.3, printed parts
guessed at 2.4). A thrust race beside the rotor turns most of that into a push on the race and a
pull on the rotor of about moment / 22.5 mm = 530 N. RobStride's allowable axial and moment loads
for the RS00 are not in `lib/`; not looked up.

## Scope

`params.py` (J1 block), `parts/shoulder.py`, `views/shoulder_exploded.py`, `views/j1_stack_view.py`, `views/j1_stack_exploded.py`. The J2 axis rises; nothing above the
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
| R9 | Fork floor 9 mm (was 6). | agent |
| R10 | Rotor screws M3x16, heads sunk 4 mm in the fork floor, 4.5 mm into the rotor (limit 5.0). | agent |
| R11 | No trough in the fork floor. J2 is raised until its outward plug clears the floor, assuming the bent XT30 (2+2) plug and cable stand 15 mm off the barrel, plus 1.5 mm. | owner |
| R12 | The four sloping edges of the fork's two walls have the same slope (both walls one outline, 21 mm round end), for rest blocks later. | owner |
| R13 | Fork walls are full floor width up to the floor's top; the inside fillet follows the wall's outline (no ledge at the wall ends). | owner |
| R15 | Sleeve is square outside with rounded vertical edges (11 mm, agent's radius); the foot extends from the square into a rectangle; one 24 mm wide rib per side, square on the flat +/-Y face, between the foot's two screws. | owner |
| R14 | J2 axis height 116.3 mm (99.1 on `main`). | follows |

## Not in scope / not done

- Print orientation of the sleeve is not settled (see `DESIGN_NOTES.md`).
- Nothing is sized for load. No screws modelled.
- Bearing sizes are catalogue values; no part measured.
