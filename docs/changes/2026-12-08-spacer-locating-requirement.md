# Locating features on the J1 to J4 rotor spacers: requirement

Branch `spacer-locating`, base `main` 4da116b. Owner decisions 2026-12-08.
Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/` on main).

## Purpose

Owner: the spacer discs at J1, J2, J3 and J4 should fit to the face of the motor's output as the J5 spacer does
(three lugs in the RS00 rotor's relief pockets). Today they are plain discs, centred and clocked only by the
screws that pass through them.

## Owner decisions

| # | Decision |
|---|---|
| D1 | J1 and J4 (RS00): the same lugs as the J5 spacer. |
| D2 | J2 and J3 (RS10P): a printed centre boss in the rotor's pilot bore and three printed nubs in its three dowel holes. |
| D3 | Sizes as proposed by the agent (A1 to A3 below), approved as a set. |
| D4 | Work in the worktree `.worktree/spacer-locating`. |

## Assumptions (not owner decisions)

| # | Assumption | Why |
|---|---|---|
| A1 | Lugs at J1 and J4: the pocket's outline 0.2 mm smaller all round, 2.0 mm tall. | J5's figures (`wrist.LUG_CLEAR`, `wrist.LUG_H`); the pocket is 3.3 mm deep, so the disc's face seats, not the lugs. |
| A2 | Centre boss: 17.6 mm dia, 3.0 mm tall, 0.4 mm chamfer on its end. | Bore 18.0 x 5.0 with a 0.3 mm chamfer at its mouth; 0.2 mm per side as the lugs. |
| A3 | Nubs: 2.6 mm dia, 2.5 mm tall, 0.3 mm chamfer on the end, on a 27.3 mm circle at 0 / 120 / 240 deg in the motor's own frame. | Holes 3.0 x 3.5; 0.2 mm per side as the lugs. They clock roughly; the screws clock finally. |
| A4 | The lug code moves to `parts/links.py` and is used by J1, J4 and J5. | One thing (a spacer on an RS00 rotor), three places. |
| A5 | In the assembly the J1 and J4 motors have the ring their pockets sweep cut away, and the J2 and J3 motors the ring their dowel holes sweep. | The motor models do not turn their rotors (as J5 today, and the EL05 pins). The fit is checked against the uncut motor. |
| A6 | All spacers print with the features up, flat face on the bed. | As J5. |

## Requirements

| # | Requirement |
|---|---|
| R1 | `j1_spacer` and `forearm_roll_spacer` carry three lugs on their rotor side; each spacer is one valid solid. |
| R2 | `j2_spacer` and `forearm_j3_spacer` carry the centre boss and three nubs on their rotor side; each is one valid solid. |
| R3 | Each of the five spacers against its own uncut motor, as designed: 0 overlap; the features' smallest gap to the motor is 0.2 mm; the disc's face touches the rotor's face. |
| R4 | Each of the five spacers turned 60 deg about the joint's axis overlaps its motor (the features fit only where meant). |
| R5 | `wrist_j5_spacer` is unchanged (same volume). |
| R6 | Screw holes, screw lengths and the fastener BOM are unchanged; `fastener_check` 0 failures. |
| R7 | `arm.py`: 0 clashes over `params.POSES`; every other check in `checks/` exits 0 with no new failures. |
| R8 | The four spacers' STLs and the arm's STEP are exported again. |

## Checks

| # | Item |
|---|---|
| C1 | `checks/spacer_fit_check.py` (replaces `j5_fit_check.py`, keeps its J5 sleeve lines): R1 to R5. |
| C2 | `arm.py` and all of `checks/*.py`: R6, R7. |

## Out of scope

- Strength of lugs, boss and nubs; nothing is sized for load. The screws carry the torque.
- Printed fit: clearances are untested on a printer.
- Renders and `README.md`.
