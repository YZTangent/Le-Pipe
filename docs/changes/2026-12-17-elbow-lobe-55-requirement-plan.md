# Elbow housing lobe Ø55, J4 5 mm lower, end piece plate 12: requirement and plan

Branch `elbow-lobe-55`, base `main` 749abe7. Owner decisions 2026-12-17. Decision log: `DESIGN_NOTES.md`.
Replaces, for the elbow housing only, the owner's 2026-12-02 rule in `params.py` ("the housing's top is level with the
cheeks' round ends about the J3 axis (`links.R_LOBE`)"): the top stays level with the housing's own round ends, which
are no longer `R_LOBE`. Replaces `J4_JOINT_T = 7` (owner, 2026-12-11).

## Purpose

Owner, 2026-12-17: "make the J4 carrier's plate to J3 smaller ... rn its the same diameter as the J3 plate, what if we
cut the dia by 10mm (while keeping all others (tangent line to J4 face etc) unchanged), and compensated by adding the
5mm to the J4 to body connector".

## Owner decisions

| # | Decision |
|---|---|
| D1 | Elbow housing's two round ends on the J3 axis: Ø55 (R 27.5), was Ø65. The upper arm's J3 plates stay Ø65. |
| D2 | The housing's top face stays flat and tangent to its round ends: it drops 5 mm, and J4 with it. |
| D3 | The 5 mm goes into the J4 end piece's plate: 12 mm (was 7). Forearm body stays 41 .. 179 from J3 (the upper arm's print); J3 to J5 stays 220. |
| D4 | The upper arm's J3 plates standing 5 mm proud of the housing is intended ("yes, J3 standing proud is the intended effect", from the elbow renders). |
| D5 | Rotor screws stay 6 x M3x16. 4.5 mm of plate under the heads (was 3.8), 3.6 mm in the rotor's thread tightened (was 4.3), wells 7.5 deep (was 3.2). Picked from a table of five splits ("Keep 0.5 back"). |

## Figures (mine unless marked)

| # | Figure | Why |
|---|---|---|
| A1 | `params.ELBOW_LOBE_R = 27.5` (new); `params.J4_CUP_H = ELBOW_LOBE_R`; `links.HOUSING_LOBE_R = P.ELBOW_LOBE_R`. | D1, D2 as one figure, so the top cannot drift off the round ends. `params.py` cannot import `links`. |
| A2 | `links.J4_JOINT_T = 12.0`. | D3. `_fa_body_z()` then still returns 41.0, 179.0. |
| A3 | `links.ROLL_END_UNDER_HEAD = 4.5` (new). `_roll_end_rotor_seats()`: seat at z = `J4_JOINT_T - ROLL_END_UNDER_HEAD` (7.5) from the body-side face; `_roll_end()` cuts the wells with `F.counterbore(F.M3, sink=7.5)` and the through holes 4.5 + 1 long. | D5. |
| A4 | Follows from A1 with no edit: `J4_STATOR_Z` 20.0, `J4_ROTOR_Z` 21.0, `J4_HUB_Z` 29.0; the dog pocket, the bearing seat and rim; the J3 fold pad's top (`z1 = P.J4_CUP_H`). J4's rear end stands 5 mm further out under the housing. | Derived. |

Unchanged: `R_LOBE` (upper arm plates, fork, `HOUSING_HX`, `J3_SWEEP_R`), `ELBOW_OFFSET`, the housing's plan outline and
underside (`J4_CUP_FLOOR`), the thrust stack and spacer (same print as J1's), every other part.

## Requirements

| # | Requirement |
|---|---|
| R1 | `forearm_elbow_housing`: one valid solid; round ends R 27.5 about the J3 axis; top face at z = 27.5, flat from the rim to the round ends. |
| R2 | `forearm_roll_end_j4`: one valid solid, plate 12.0; `forearm_body` identical to main's (volume and bounding box). J5 axis, wrist and gripper where they are on main. |
| R3 | `checks/fastener_check.py`: FAILURES: 0; `roll_end_rotor` M3x16, seat to hole face 12.50, thread 3.50 drawn / 3.60 tightened. `elbow_j4_stator` and `elbow_j3_rotor` as on main. BOM unchanged. |
| R4 | `checks/joint_stop_check.py`: FAILURES: 0 (J3 0 .. 180 on the pads, J4 +/-90 in the pocket). |
| R5 | `arm.py`: 0 clashes over `params.POSES`. All 18 `checks/*.py` exit 0; each changed record explained. |
| R6 | Reported, not fixed: nothing sized for load. The 3.0 mm minimum thread in `fasteners.py` is not calculated. The fold pad is shorter by 5 mm. The housing's round end (R 27.5) is smaller than the J3 motor's barrel (R 28.5): the barrel shows past it. |

## Plan

1. `params.py`, `parts/links.py`: A1 .. A3 in place of the three PREVIEW lines; comments say what is and why (owner, date).
2. Build: `forearm_parts()`, `forearm_roll_parts()` valid, one solid each; R1, R2 figures printed and compared with main.
3. `arm.py`; then all 18 checks. Stop and report on any clash or failure (no silent fix).
4. `views/elbow_view.py` (new, the elbow alone): side and iso renders into `renders/`; `renders/j4elbow_forearm_*.png` and the whole-arm renders the README shows, re-rendered.
5. `export/export_arm.py`: STLs, `arm_home.step`, `export_arm.txt`.
6. `sim/`: rebuilt and its checks and three motions rerun (main's is in step with the CAD since 749abe7).
7. Records: `DESIGN_NOTES.md` entry, `README.md` if a figure in it changes, `checks/*.txt`.
8. Commit on `elbow-lobe-55`. Merge to `main` only on the owner's word.

No ADR: three figures, reversible by setting them back.
