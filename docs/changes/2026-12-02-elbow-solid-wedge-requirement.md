# Elbow housing solid under the old floor: requirement

Branch `elbow-solid-wedge`, base `main` e1788f1.
Owner decision 2026-12-02. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Built; results below.

## Purpose

Owner, on the housing's STL in the slicer: "why? this decreases our integrity, lets fix this random gap".

## Before

- `forearm_elbow_housing` had a hollow under the old cup floor (z < -6 from the J3 axis), open toward J3, inside a 4 mm skin.
- Two pockets beside the bore on the J3 side ran from that hollow up to the plate on J4's stator face.
- Both were left from rounds 1 to 7, when J4 sat in a cup above that floor. Commit 95d70a5 moved J4 22.6 mm back and cut its bore through the floor and the skin; the hollow stayed.
- The plug slot split the skin's edge at the J3 end into two stubs, each held only at its cheek.

## Options shown

| Option | What | Outcome |
|---|---|---|
| A | Fill it solid: no hollow, no pockets, plug channel kept | Chosen |
| B | Close the open end with a 4 mm wall, keep the hollow and the pockets | Not chosen |
| C | Cut the wedge off flat at the old floor's underside | Not chosen |

## Requirements

| # | Requirement |
|---|---|
| R1 | Only `forearm_elbow_housing` changes, and only inside its outline. Outline, bore, bearing seat, cheeks and every screw hole stay. |
| R2 | The block is solid round the J4 bore from the old floor's underside down to the outline's lower edge. No hollow. |
| R3 | No pockets beside the bore: with R2 they would be closed voids. |
| R4 | The 20 mm cut for J4's plug on the J3 side stays as it was. It is now a channel through the solid, open underneath and toward J3. |
| R5 | `HOUSING_SKIN` and `HOUSING_POCKET_WALL` are removed. |

## Checks and records

All run in the sandbox on this branch.

| # | Item | Result |
|---|---|---|
| C1 | `checks/elbow_housing_mass.py` | Housing 160.1 -> 177.8 cm3, 142 -> 158 g (70 % solid PETG guess); with the spacer 162 g. |
| C2 | `checks/j4_elbow_check.py` | 0 overlapping pairs. J4 plug box on the J3 side 2.00 mm from the housing, as before. J3 sweep unchanged (housing 1.50 mm from the upper arm's motor plate). The 15 mm straight plug still overlaps the J3 motor barrel by 71.3 mm3 (known, not part of this change). |
| C3 | `arm.py` | 8 poses clear, 0 clashes. |
| C4 | `checks/loads.py` | Moving mass 3161 -> 3176 g. J2 at reach 8.94 -> 8.97 N.m unloaded; payload at reach still 0.76 kg. |
| C5 | `export/export_arm.py` | Run. `forearm_elbow_housing.stl` valid, one solid, 131.5 x 90.0 x 68.5; `arm_home.step` rewritten. |

## Not done (both changes)

- Dovetail, body, roll, joint, J5, J6, D405 and rest-contact checks: not rerun. The housing only gains material inside its old outline, between its own cheeks.
- `renders/`, `README.md` and `DESIGN_NOTES.md`: not updated. `main` has no notes entry for the housing yet.
- Nothing is sized for load.

## Second change, same day: flat face on J4's output side

Owner: "make the face facing forward flat ... a tangent line to the circle on the motor face that is perfectly perpendicular when the arm is at rest"; then "we can move j4 backwards (so we shift the face backwards to meet the circle) ... lengthening forearm instead of shortening upper arm or uncentering".

Before: the housing's top (rim round the bearing) was 36.0 mm from the J3 axis and the cheeks' round ends reach 32.5, so the face between them leaned 5 deg.

Options shown: round ends R36 about the J3 axis; R34.25 moved 1.75 mm off the axis. Neither taken; the owner's own is R7.

| # | Requirement |
|---|---|
| R6 | The cheeks' round ends stay R32.5, centred on the J3 axis. |
| R7 | `params.J4_CUP_H` = `RS10P_R + WALL` = 32.5 (was 36.0): the housing's top is level with the round ends, so that face is flat and square to the forearm. |
| R8 | J4 and everything on its stator face move 3.5 mm back with it (stator face 28.5 -> 25.0). The turning forearm body is 3.5 mm longer (137.0 -> 140.5); J3 to J5 stays 220. |

Checks, run in the sandbox after both changes:

| # | Item | Result |
|---|---|---|
| C6 | `checks/elbow_housing_mass.py` | Housing 169.6 cm3, 151 g; 131.5 x 90.0 x 65.0. J4 rear cap at -26.1, plug shroud 10.6 mm below the housing's underside. |
| C7 | `checks/j4_elbow_check.py` | 0 overlapping pairs. J4's J3-side plug against the J3 motor barrel: 10 mm bent plug 2.43 -> 4.07 mm; 15 mm straight plug from 71.3 mm3 overlap to touching (0.00 mm). Plug box 2.00 mm from the housing. |
| C8 | `arm.py` | 8 poses clear, 0 clashes. |
| C9 | `checks/body_check.py`, `checks/dovetail_check.py` | 0 failures each. |
| C10 | `checks/roll_check.py`, `checks/rest_contact.py`, `checks/joint_check.py`, `checks/assembly_check.py` | Run; their .txt files did not change. |
| C11 | `checks/loads.py` | Moving mass 3173 g. J2 at reach 8.95 N.m unloaded; payload at reach 0.76 kg. J4 face bending unloaded 3.18 -> 3.23 N.m. |
| C12 | `export/export_arm.py` | Run. Changed: `forearm_elbow_housing`, `forearm_body`, `forearm_lid`, `forearm_roll_end_j4` STLs and `arm_home.step`. |

Not rerun: `j5_fit_check`, `j6_sweep_check`, `d405_check` (wrist frame unchanged). With `links.ELBOW_HOUSING = False` the old cup is 3.5 mm shorter than its plates' feet; that layout was not rebuilt or checked.
