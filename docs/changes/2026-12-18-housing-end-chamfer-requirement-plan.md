# Elbow housing: far end corners chamfered 8 mm: requirement and plan

Branch `housing-corner`, base `main` ed051fc; rebased on 8f51178 for the merge. Owner decisions 2026-12-18.

## Purpose

Owner, 2026-12-18: "chamfer the top of the j4 joint as well, like top as in at rest position the face is pointing straight up";
option A of three (the elbow housing's far end face, its two long edges). "i dont need the cable channel and clip anymore; the
chamfer is enough" (branch `cable-channel`, never merged, deleted). "lets do a chamfer 8".

## Owner decisions

| # | Decision |
|---|---|
| D1 | The two corners where the housing's far end face (forearm x = -32.5) meets its sides, cut at 45 deg, 8 mm, the whole height. Picked from renders of 4 / 8 / 12, then of chamfer 8 against an arc about the J4 axis at the J4 end piece's corners' radius (40.84; 0.4 mm off the chamfer over the 11 mm it spans) and an R 8 fillet. |
| D2 | No cable channel, no clip. |
| D3 | Merge the source on the rebased tree before the records are regenerated (2026-12-18: "rebase on top of main, merge this in now"). |
| D4 | From here, small changes get a reduced run: `arm.py`, the checks that touch the changed part, no sim videos. |

## Figures

`links.HOUSING_END_CHAMFER = 8.0`, in `_housing_plan()`: the outline runs from (-32.5, +/-24.5) to (-24.5, +/-33.24); the sides open
toward J3 by 5 in 54, so the cut is 8 along the end face and 8 along x. It ends 0.5 mm short of the J4 end piece's corners above it
(24.0, 33.05). 11.7 mm of wall left to the motor's bore. Flat left on the end face: 49 of 65 mm.

## Requirements and what was run

| # | Requirement | Result |
|---|---|---|
| R1 | `forearm_elbow_housing` one valid solid, same bounding box. | 142.5 cm3 (144.4), on ed051fc and on 8f51178. |
| R2 | `arm.py` 0 clashes; all 18 checks exit 0. | On ed051fc: 0 clashes in 7 poses; 18 of 18 exit 0, FAILURES 0 where printed. Not rerun on 8f51178 (turret fork pads, RS10P spacer boss: neither touches the housing). |
| R3 | Records, exports, renders, sim on the merged tree. | Not in this commit: to be regenerated on main after the merge (reduced run, D4). |

No ADR: one figure, reversible.
