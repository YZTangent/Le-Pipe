# Finger with a solid core: requirement

Branch `explore/finger-looks`, base `main` 9220f85.
Owner decisions 2026-11-29. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Built; results are in the `DESIGN_NOTES.md` entry "2026-11-29, finger with a solid core".

## Purpose

Owner: "still not very satisfied" with the gripper; "just the looks on the finger and maybe the mounting block"; then "i dont like how thin the connection between the face and the base is".

## Before

- `grip_finger`: full-width foot, a 25 mm spine with an 11 mm slot down its back (two 7 mm ribs), and a full-width face plate.
- A 15 mm fillet between the face plate's back and the foot's top, with a 3 mm pocket through it at each of the four screw heads.
- The 45 deg face chamfer ran from 3.2 to 8.2 mm above the block; the foot's front corners were rounded below it and square above.

## How the look was chosen

Six looks were drawn on the current mechanism and shown as renders (not kept in `renders/`; the code was `parts/finger_looks.py` on this branch, removed before the commit).

| Look | What | Outcome |
|---|---|---|
| A | Thin blade, 5 mm foot, one solid fin | Rejected with B and C: thinner connection, the opposite of what was wanted |
| B | Block and finger one print, curved fin, paddle with rounded top | Rejected |
| C | 4 mm plate, two struts, open window | Rejected |
| D | Today's finger with the slot filled: solid 25 mm core | Chosen ("still the cleanest") |
| E | Full-width blade and back member, 8 mm each, window between | Not chosen. All four screws need bores through the back member, which break out through the tapered sides |
| F | Block and finger one print, solid full-width wedge | Not chosen. The carriage screws need four bores through the back and the rod pin can no longer go in from above |

References looked at for D, E and F (owner): Maker Arm jaw (local meshes: a solid wedge, 40 x 27.5 mm at the root, screws in scallops at the corners), YAM tips (i2rt repo: members about 10 mm thick, wide root; the crank version is a wedge with a full side wall), SO-101 moving jaw (TheRobotStudio repo: a solid tapered beam; the repo has no separate v2 jaw).

## Owner decisions

| # | Decision |
|---|---|
| D1 | Look D. |
| D2 | The face chamfer starts from the bottom of the finger. |
| D3 | One fillet round the screw, not a fillet with a hole cut through it. |

## Requirements

| # | Requirement |
|---|---|
| R1 | Only `grip_finger` changes. Block, screw positions, pad, linkage, opening, finger length and the gripping face plane stay. |
| R2 | The core is solid: 25 mm wide (y = -12.5 .. 12.5), from the gripping face to the back slope, the full depth of the block at the foot. No slot. |
| R3 | The face plate is full width and 7.25 mm thick (its back at x = -9 in the jaw's frame) until the back slope meets it. |
| R4 | The 45 deg chamfer runs from the finger's underside at the block's front face to the gripping face, 5 mm up. The gripping face is flat and full width from there to the tip. |
| R5 | The corner between the face plate's back and the core's side, on each side, is one 3 mm fillet centred on the front screw, from the foot's top up to the back slope. 3 mm is the head's room and the largest fillet that clears the head with R2 and R3 as they are. |
| R6 | The 15 mm root fillet and the four screw-head pockets are removed. The four screws are reached straight from above. |
| R7 | The finger's two rear corners are rounded 3.5 mm, like the block's, over its whole height. |

## Known and accepted

The finger's two front corners are square down to the block (R4), and the block's are rounded 3.5 mm, so each overhangs the block by 1.45 mm. This ledge sat halfway up the foot before. Shown to the owner with the offer to square the block's front corners; not taken up.

## Checks and records

Owner, while the checks were running: skip the renders and the clash checks and merge.

| # | Item | State on this branch |
|---|---|---|
| C1 | `views/gripper_mech_view.py` `check()` at the five openings | Run: nothing involving the fingers; only `grip_crank / el05_grip` (12 .. 113 mm3), which was there before. |
| C2 | `arm.py` clash list | Not run. |
| C3 | Renders | `grip_finger_sheet.png` and `grip_mech_open_iso.png` redone and looked at. The ten `arm_*.png` redone (2400 x 1600, `--distance 1150`, white); only `arm_home_gripper_open_iso.png` was looked at. |
| C4 | `checks/loads.py` | Not run. `checks/loads.txt` and the README's payload and moving mass are for the old, lighter finger. |
| C5 | `export/export_arm.py` | Not run. `exports/stl/grip_finger.stl` and `exports/step/arm_home.step` hold the old finger. |
| C6 | `DESIGN_NOTES.md` entry, README "Fingers" highlight | Done (the notes entry is added on `main` with the merge). |

`main` moved to 67e6226 while this branch was open (cap screws in counterbores, gripper mechanism 1.5 mm higher, 55 x 55 bodies). Everything above was run and rendered on base 9220f85, so the renders show the new finger on the arm as it was before those changes.

## Out of scope

- Strength sizing and print orientation.
- The mounting block.
- `checks/j6_sweep_check.py` and `checks/d405_check.py`: not re-run. The finger only gains material inside its old outline and in front of the foot, between the jaws.
