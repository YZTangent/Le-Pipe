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

## Not done

- Dovetail, body, roll, joint, J5, J6, D405 and rest-contact checks: not rerun. The housing only gains material inside its old outline, between its own cheeks.
- `renders/`, `README.md` and `DESIGN_NOTES.md`: not updated. `main` has no notes entry for the housing yet.
- Nothing is sized for load.
