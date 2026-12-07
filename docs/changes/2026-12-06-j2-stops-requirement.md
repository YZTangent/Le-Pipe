# J2 end stops, fork outline, 80 mm base: requirement

Branch `explore/j2-stops`, base `main` ee52ef0. Owner decisions 2026-12-01 to 2026-12-07.
Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/` on main). Built; results are in the
`DESIGN_NOTES.md` entry "2026-12-06 / 07, J2 end stops on the turret fork".

## Purpose

Owner: physical stops so that J2 is limited to 0 .. 180 deg, which also hold the arm when it is unpowered.
During the work the owner added the fork's outline and an 80 mm base for 20 mm slot profiles.

## Owner decisions

| # | Decision |
|---|---|
| D1 | J2 range 0 .. 180 with 0 = rest pose (q2 = -90 .. +90 in `params.frames`). |
| D2 | Stops on the turret fork, one piece with it, designed with no overhangs. (First: bolt-on tiles on the J2 plate tongues.) |
| D3 | Direct PETG on PETG; exactly 0.0 mm at 0 and at 180 deg, no overtravel. |
| D4 | Fork floor 78 mm long; walls start from the full 78 and cover the stops from the side. |
| D5 | Wall edge rounded R3, from the floor's corners up and over the top. |
| D6 | Wall outline: "bell", picked from four renders. No corner of a stop may show past the wall. |
| D7 | Base sleeve 80 x 80 outside. Foot 8 mm. M4 cap screws, heads sunk 3.2 mm. |
| D8 | Foot screws: the two beside each rib 60 mm apart and 10 mm from the edge; one more row of four per side, further out, 20 mm apart. |
| D9 | Remove the `folded` pose. |

## Assumptions (not owner decisions)

| # | Assumption | Why |
|---|---|---|
| A1 | The stops meet the J2 plates' sloping flank, 22 .. 39 mm from the axis. | The tongue's straight edge starts 42.7 mm out, where the wrist hangs when folded; the plates' round end gives nothing to stop on. |
| A2 | Fork printed floor down. | "No overhangs" needs an orientation; none was recorded. |
| A3 | Bell: R21 round end, hollow arc level at each end (R18.5 follows), R6 end corners. | Drawn as an option; owner picked it as drawn. |
| A4 | Foot rows at 50 and 70 mm from the centre, foot 160 mm long, rib ends at 60 mm. | Owner gave pitches, not positions; the outer row's inner screws are in line with the rib. |
| A5 | Sleeve corners R3. | As the fork's floor above it. |

## Requirements

| # | Requirement |
|---|---|
| R1 | At q2 = -90 and +90 both J2 plates touch the fork: 0 mm gap, 0 overlap. One degree short: clear. One degree past: overlap. |
| R2 | `turret_fork` is one valid solid; every face the stops add is vertical or faces up. |
| R3 | No part of the upper arm other than the two J2 plates comes nearer the fork than `params.RUN_CLEAR` over q2 = -90 .. 90. |
| R4 | `upper_arm_parts()` is unchanged. |
| R5 | `arm.py`: 0 clashes over `params.POSES`. |
| R6 | Where the new fork is within `RUN_CLEAR` of a part beyond the elbow inside the joint ranges, the position is listed with whatever else stops the arm there. The reach lost was shown to the owner; trimming the fork for it was asked and not answered. |

## Checks

| # | Item | State |
|---|---|---|
| C1 | `checks/j2_stop_check.py` (new): R1, R2 (validity), R3 | Run on the final fork. |
| C2 | `checks/j2_range_check.py` (new): R6 | Run on the bell fork before the stops were cut to the wall's outline (material removed only). |
| C3 | `arm.py`: R5 | As C2: 7 poses, 0 clashes. |
| C4 | `checks/rest_contact.py`, `checks/loads.py` | Run on the final fork. |
| C5 | R2's "vertical or faces up" | By construction and on the renders; not measured. |

## Out of scope

- Strength of the stops, the fork and the plates' flanks.
- A stop for J3 (the fold contact in `DESIGN_NOTES.md` "Open" is still missing).
- README, `renders/`, `exports/`.
- The joint-zero mapping itself (mujoco-sim branch).
