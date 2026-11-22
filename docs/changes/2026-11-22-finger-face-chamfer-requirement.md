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

## Requirements

| # | Requirement |
|---|---|
| R1 | Side outline of the finger's front: x = -11.25 from 0 to 3.2 mm (half the foot's height), straight to x = -16.25 at 8.2 mm, then the flat gripping face to the tip. The slope at 16 .. 21.4 mm goes. |
| R2 | The wings start where the chamfer does (3.2 mm) instead of 16 mm, 40 mm wide, back face at x = -9 as now. The chamfer runs the full 40 mm. |
| R3 | The flat gripping face is 40 mm wide from 8.2 mm up (21.4 mm before this change). Its outline above that, the 20 mm tip, the pad and its step do not change. |
| R4 | Foot (but for its two front corners, see below), the four screw positions, the spine, the back slope and the slot in the back do not change. The four screws stay reachable straight from above: the wings stay in front of x = -9, the edge of the room round the screw heads. |
| R5 | Jaw block, linkage, opening (105 mm) and every other part do not change. |

## Known consequence

The foot's plan corners are rounded 3.5 mm; the wings and the chamfer are square (owner rule: nothing on the finger but the foot is rounded). With the chamfer starting halfway up the foot, the wings fill the foot's two front corners square over its upper half (3.2 .. 6.4 mm); the lower half stays rounded, as do both rear corners. At each front corner that leaves a ledge up to 1.0 mm wide at 3.2 mm. Agent's choice, for the owner to judge on the render: without the fill, each end of the chamfer was a thin tooth standing in front of the rounded corner with a gap behind it (drawn first, not committed).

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
