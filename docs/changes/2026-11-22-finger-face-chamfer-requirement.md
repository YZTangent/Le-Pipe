# Finger: face plate down to the foot, joined by a chamfer: requirement

Branch `explore/finger-face-chamfer`, worktree `.worktree/finger-face-chamfer`, base `main` 456e8b5.
Owner decisions 2026-11-22. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Built; results are in the `DESIGN_NOTES.md` entry "2026-11-22, finger face plate".

## Purpose

Owner: "slightly change the gripper tip such that the big face is directly connected to the mount via a chamfer."

## Now

`finger()` in `parts/gripper_mech.py`. Heights are above the jaw block's top face; x is along the rail in the jaw's frame.

- Foot: 40 mm wide, 0 .. 6.4 mm, front edge at x = -11.25 (flush with the block).
- 6.4 .. 16 mm: only the 25 mm spine, front at x = -11.25.
- 16 .. 21.4 mm: the front slopes out 5 mm to the gripping face (x = -16.25). The 40 mm face plate (two wings beside the spine) starts at 16 mm.
- Under each wing, over the foot's corner: a gap 9.6 mm high, 7.5 mm wide.

## Owner decisions

| # | Decision |
|---|---|
| D1 | "Big face" = the 40 mm face plate; "mount" = the finger's foot. The face plate comes down to the foot at full width; the gap under the wings goes. |
| D2 | One chamfer joins the foot's front to the gripping face: 45 deg, 5 mm out over 5 mm of height. First round: starting at the foot's top (commit e7056f8). |
| D3 | Second round, on the render: "can the chamfer start from midway of the foot instead? so theres more connection with the foot". Read as midway up the foot's height: the chamfer starts 3.2 mm above the block, on the foot's front face. |
| D4 | Third round: "stop the fillet halfway so the part that touch the face is unfilleted". The rounding of the foot's two front corners stops where the chamfer starts; above that the corners are square. |
| D5 | Fourth round, on the sheet: a fillet in the sharp inside corner between the face plate's back and the foot's top ("big ol fillet"). The agent first misread this as the ledge at the foot's front corner and faded that out (commit 2ba4b1b, reverted in 1ec91f1). Told that the front screw heads stand 0.25 mm from that wall, the owner chose the fillet with a round relief at each head; shown at 6 mm, then: "lets do 15mm fillet actually this is purely aesthetic". |

## Requirements

| # | Requirement |
|---|---|
| R1 | Side outline of the finger's front: x = -11.25 from 0 to 3.2 mm (half the foot's height), straight to x = -16.25 at 8.2 mm, then the flat gripping face to the tip. The slope at 16 .. 21.4 mm goes. |
| R2 | The wings start where the chamfer does (3.2 mm) instead of 16 mm, 40 mm wide, back face at x = -9 as now. The chamfer runs the full 40 mm. |
| R3 | The flat gripping face is 40 mm wide from 8.2 mm up (21.4 mm before this change). Its outline above that, the 20 mm tip, the pad and its step do not change. |
| R4 | Foot (but for its two front corners, D4), the four screw positions, the spine, the back slope and the slot in the back do not change. The four screws stay reachable straight from above: the wings stay in front of x = -9, the edge of the room round the screw heads. |
| R5 | Jaw block, linkage, opening (105 mm) and every other part do not change. |

## Foot corners (D4)

The foot's two front corners are rounded 3.5 mm over its lower half (0 .. 3.2 mm) and square over its upper half (3.2 .. 6.4 mm), where the face plate and the chamfer lie against it. Both rear corners stay rounded over the full height. At each front corner there is a ledge at 3.2 mm, where the square half sits on the rounded half: 1.45 mm wide at the corner (3.5 x (sqrt 2 - 1); "up to 1.0 mm" was written here first, wrong). Commit 2ba4b1b faded the rounding out to remove the ledge; that came from the agent misreading an owner comment about another corner and is reverted (owner).

Second round, before D4 (commit bd002fd): the wings filled those corners only as far back as x = -9, which left 0.2 mm of the rounding standing behind them.

## Root fillet (D5)

15 mm fillet along the corner between the face plate's back (x = -9) and the foot's top, in the two wing regions beside the spine. It reaches 15 mm up the face plate's back and back along the foot to x = 6. A 3 mm radius pocket (the room the heads had before) goes straight up through it at each of the four screws; the rear screws' heads would otherwise touch its last 0.2 mm (hand sum). For looks only: not sized, and most of it near the screws is pocket.

## Checks and records

| # | Requirement |
|---|---|
| C1 | `views/gripper_mech_view.py` `check()`: no overlaps at the five openings. |
| C2 | `arm.py` clash list re-run; `checks/skeleton_check.txt` regenerated if it changes. |
| C3 | Close-up renders of the finger (side and iso) looked at before reporting. Every whole-arm render in `renders/` that shows the fingers re-rendered in the same commit (project rule). |
| C4 | `DESIGN_NOTES.md`: dated entry. Comments on the finger's constants in `parts/gripper_mech.py` updated. |

## Out of scope

- Strength sizing, print orientation, STL export.
- `explore/grip-mount-pads` (unmerged; does not touch the finger).
