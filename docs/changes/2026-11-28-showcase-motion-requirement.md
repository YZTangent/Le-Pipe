# A motion that shows all six joints: requirement

Branch `mujoco-sim`, on top of f94eb97. Owner request 2026-11-28: "lets also do a motion that can
show off all 6 dof". Built without a design review; the choices below are ASSUMED, not the owner's.

## Requirements

| # | Requirement |
|---|---|
| R1 | `sim/showcase.py`, on `sim/scene.xml` (arm and floor, no cube): headless, `--viewer`, `--video`, as `pick_place.py`. No change to the model files. |
| R2 | Part 1: each joint in turn to both ends of its range (J1 +/-210, J2 0..180, J3 0..270, J4, J5, J6 +/-90), starting and ending in the rest pose. J2 and J3 share two moves, because with either alone at its far end the forearm would go through the floor. J4 and J6 are shown with J5 at 45 deg and J6 with the jaws open, so the turning can be seen. |
| R3 | Part 2: all six joints at once. The fingertips hold one point while the tool axis runs twice round a 20 deg cone about straight down. Then the tool, straight down, goes twice round a level 160 mm circle. |
| R4 | No joint asked to turn faster than 110 deg/s in part 1 (ASSUMED). |
| R5 | The video names each part on screen and marks the held point. |

## Checks (printed, and in `sim/showcase.txt`)

| # | Check |
|---|---|
| C1 | Every joint gets within 1 deg of both ends of its range. |
| C2 | No contact of the arm with itself or the floor at any step. |
| C3 | No motor above 90 % of its peak torque. |
| C4 | Joints never more than 3 deg behind their commanded values. |
| C5 | Cone: fingertips within 3 mm of the point; every joint swings more than 5 deg. Circle: fingertips within 3 mm of the circle. |
| C6 | Arm ends in the rest pose. |

## Not in it

The circle does not use J4 (tool straight down needs no forearm roll); only the cone is an
all-six move. The point (200 mm out, 60 mm up) and the 20 deg cone keep every joint 10 deg inside
its range; larger cones, or the point further out or higher, leave less or have no solution
(numbers in `DESIGN_NOTES.md`): J5's +90 deg end and the +/-90 deg of J4 and J6 are what limits it.
