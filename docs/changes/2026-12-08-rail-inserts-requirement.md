# Gripper rail on M2 heat-set inserts: requirement

Branch `rail-inserts`, base `main` 4da116b.
Owner decisions 2026-12-08. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Builds on `docs/changes/2026-12-04-fasteners-requirement.md` (the fastener table, declared joints, checked BOM).

## Purpose

Owner: the MGN7 rail's screws into the carrier's arms "need to be using heat sets". Today they cut their own thread
in printed plastic and the joint is declared `free:`, so nothing tests it.

## Before (main 4da116b)

- `parts/gripper_rack.py` `carrier()`: 8 holes of `F.M2_PILOT_D` (2.0 mm) through the arms at x = +/-30, 45, 60, 75,
  y = 0, from below the arm to above the rail seat (z = 12.4).
- Joint `rail`: `size=F.M2, length=None, into="free:..."`, head in `mgn7_rail`.
  `checks/fastener_check.txt`: "declared free, NOT TESTED for fit"; BOM line "M2, length not declared, qty 8".
- `fasteners.py` knows one insert: M3, bore 3.8 (`INSERT_M3_BORE_D`), lengths 3 / 5 / 8. `insert_bore()` cuts that
  bore only. `checks/fastener_check.py` rule 1 and rule 5 fail any insert joint that is not M3.
- `M2_LENGTHS = (10,)`.

## Owner decisions

| # | Decision |
|---|---|
| D1 | The rail's screws go into heat-set inserts in the carrier's arms. |
| D2 | Insert: M2, 3.0 mm outside diameter, 5 mm long "if it fits the current rail carrier, else 3 mm long". |
| D3 | Bore for that insert: 2.9 mm. (Proposed: 2.8, by the M3 rule of outside diameter less 0.2.) |
| D4 | Screw: M2x10, kept as the only M2 length; a 2.4 mm relief hole below the insert lets the tip run past it. |
| D5 | Approach A: inserts become a per-size entry in `fasteners.py`; the rail becomes a tested `insert:5` joint. |

## Assumptions (not owner figures)

| # | Assumption | Why |
|---|---|---|
| A1 | The 5 mm insert fits, so the 3 mm fallback of D2 is not used. Bore 5.5 deep from z = 12.4 in an arm that is solid from z = 0 to 12.4; walls on paper 3.55 mm to the arm's sides, about 3.6 mm to the snap grooves (x = +/-70, y = +/-5, r 2.0) and to the arm's end. Not yet built or checked. | Arithmetic from `gripper_rack.py`'s constants. R4 tests it. |
| A2 | Bore depth = insert length + `INSERT_EXTRA` (0.5); lead-in `INSERT_LEAD` (0.5 x 45 deg): the M3 figures, reused for M2. | No M2 figure given. The mouth is then 3.9 mm wide under a 7 mm rail. |
| A3 | Inserts are pressed in from the rail seat face (z = 12.4). | The only face open above each hole; the rail (hole 2.4) then covers the insert (3.0), so the screw cannot draw it out. |
| A4 | The relief hole is `F.M2.clear_d` (2.4) and runs through to the arm's underside, as the pilot does now. | No blind bottom for the tip or for plastic pushed down by the insert. |
| A5 | M2 insert lengths allowed: (5,) only. | D2; 3 is added if A1 fails. |
| A6 | Engagement needed stays `F.M2.min_engage` (2.0). | Unchanged; not the owner's, not calculated. |

## Requirements

| # | Requirement |
|---|---|
| R1 | `fasteners.py` holds inserts per screw size: bore and allowed lengths for M3 (3.8; 3 / 5 / 8, unchanged) and M2 (2.9; 5). `insert_bore()` takes the size; every existing M3 call site cuts the same bore as before. `Joint` validates an insert's length against its own size's lengths. |
| R2 | `carrier()`: at each of the 8 rail seats, an M2 insert bore (2.9 x 5.5, lead-in) from the rail seat face, and below it a 2.4 mm relief hole through to the underside. The 2.0 mm pilot holes go. No fastener size is defined in `gripper_rack.py`. |
| R3 | Joint `rail`: `size=F.M2, length=10, into="insert:5", grip=2.5` (rail height 4.8 less its counterbore 2.3). Expected as drawn: 5.0 mm in the insert, tip 2.5 mm into the relief hole. |
| R4 | `checks/fastener_check.py`: insert joints may be M2 or M3; pin, bore and sleeve widths come from the joint's size; rule 9 looks for stray bores of every insert size; a blind insert bore with a relief hole below it is a named case: the shank past the bore must lie in a hole of at least the size's clearance and meet nothing. The M3 results do not change. |
| R5 | BOM (`exports/bom_fasteners.txt`): inserts listed by size and length (adds 8 x M2 x 5, 3.0 mm outside); the rail's 8 x M2x10 are counted and tested. |
| R6 | `grip_carrier` is still valid and one solid; only holes change (volume difference reported). |

## Checks and records

- `checks/fastener_check.py`: 0 failures; `rail` no longer "not tested".
- `arm.py`: 0 clashes. `checks/joint_check.py` (uses `INSERT_M3_BORE_D`) rerun.
- Re-export `grip_carrier` STL, `exports/step/arm_home.step`, `exports/export_arm.txt`.
- `DESIGN_NOTES.md` entry. No ADR: the choice is cheap to reverse and the repo keeps none.

## Out of scope

- Finger screws (4 x M2x10 into each MGN7C carriage) and `carrier_stator` (8 x M3x6 into the motor).
- `parts/gripper_mech.py` (not part of the arm since 2026-12-06): keeps its 2.0 mm pilots; `F.M2_PILOT_D` stays for it.
- Other M2 lengths; M2 insert pull-out strength; torque figures.
- `renders/`, `README.md`.
