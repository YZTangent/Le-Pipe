# Plate screws into heat-set inserts (prototype): requirement

Branch `explore/plate-inserts`, base `main` c70de15.
Owner, 2026-12-02. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).

## Purpose

Owner: "if we used heat sets life would be a lot simpler"; "lets create a new worktree and prototype this"; the insert
is narrower than a nut and goes into the outer face, so "nudge it away from the dovetail ... if possible"; wants
example renders and STLs.

This reverses, as a prototype, the owner's 2026-11-21 rule for these screws ("no heat-set inserts ... M3 through the
body's side wall into a hex nut"). The accessory pads already use inserts (2026-11-22).

## Before (main c70de15)

- Each plate, leg pair and bracket on the two bodies: 4 x M3 per side at x = +/-16, through the body's 9.5 mm seat wall
  into a hex nut in a pocket cut into the wall's inside face.
- The two side ribs have an 8 mm gap beside each lower nut so the nuts can be put in.

## Owner decisions

| # | Decision |
|---|---|
| D1 | Prototype on its own worktree; main keeps nuts until the owner has tried it. |
| D2 | Inserts go in from the body's outer (seat) face. |
| D3 | Move the screws away from the dovetail if there is room. |

## Assumptions (not owner figures)

| # | Assumption | Why |
|---|---|---|
| A1 | Insert and bore as on the accessory pads: M3, 5.7 mm long; bore 4.05 x 6.2 mm with a 0.5 mm x 45 deg lead-in. | One insert size in the arm. Which insert the owner has is not known. |
| A2 | Screws at x = +/-17.5 (were 16). | Bore to dovetail socket 4.8 mm (screw hole to socket was 3.6); bore to the body's floor / lid face 4.5 mm; head counterbore to the tongue's edge 3.6 mm. First built at 18: the hole of A3 left a 0.3 mm web against the recess for the lid's plug (0.8 mm at 17.5). |
| A3 | Behind each bore a 3.4 mm hole through the rest of the wall into the cavity, ending 0.8 mm short of the side rib. | A screw that is too long passes through instead of bottoming and jacking the insert out. First built 14 mm long: it drilled through the side ribs (found by `body_check`). |
| A4 | Rib gaps removed: side ribs run end wall to end wall again. | They were only there for the nuts. |
| A5 | Seat wall stays 9.5 mm. | Not asked. It could be thinner now. |
| A6 | Only the two bodies. The elbow housing has no plate screws; the dormant J4 cup code keeps nuts. | |

## Requirements

| # | Requirement |
|---|---|
| R1 | A switch `links.PLATE_INSERTS`; `False` builds main's nuts unchanged. |
| R2 | With the switch on: per A1 to A4, on both bodies, all four seats each. Plates, `forearm_roll_end_j4` legs and `wrist_j5_bracket` legs follow the screw position. |
| R3 | No nut pockets, no rib gaps with the switch on. |
| R4 | A test piece: one end of the upper-arm body and the tongue of a pivot plate, as two STLs, to tighten until something gives. |

## Checks and records

- `checks/body_check.py`, `checks/dovetail_check.py` adapted to the switch and run.
- `arm.py`, `j4_elbow_check`, `loads` rerun (also outstanding on main since the 8 mm J4 end plate).
- Renders shown to the owner; STLs of every printed part exported on the branch, plus the test piece.
- `DESIGN_NOTES.md` entry.

## Out of scope

- Pull-out strength: not calculated; the test piece is for that.
- Merge to main.
