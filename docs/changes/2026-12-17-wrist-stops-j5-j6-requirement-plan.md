# Hard stops at J5 and J6: requirement and plan

Branch `wrist-stops-j5-j6`, base `main` 1a4b833. Owner decisions 2026-12-17. Decision log: `DESIGN_NOTES.md`.
Follows `2026-12-17-joint-stops-j1-j3-j4-requirement-plan.md`. Prototyped on `explore/wrist-stops` (`parts/hard_stops.py`, not committed).

## Purpose

Owner: the stops are for end seeking: "the arm can very gently sweep across the range of motion and stop when there's strong
resistance ... this gives it the calibration for the upper and lower bound". Not fully load bearing.

## Owner decisions

| # | Decision |
|---|---|
| D1 | J5: tabs "inside the U-shape of the J6 bracket", "a very clean 120 degrees on both ends" (+/-120 is where main's carrier glanced on the bracket). The 0.5 mm left to the forearm at the limits was shown and accepted ("that is good"). |
| D2 | J6: +/-180 ("i kinda want 180 on J6"), by a small printed shuttle; as little bought hardware as possible. Shuttle 2.8 mm tall as drawn ("that's fine ... not fully load bearing"). |
| D3 | J6's disc flange is flush with the motors' barrel, the step under it open to the outside (2026-12-16). |

## Figures (mine, shown on renders 2026-12-17; none sized for load)

| # | Figure |
|---|---|
| A1 | J5 tabs: under the bridge of `wrist_j6_carrier`, one over each wall of the J5 bracket and on to the carrier's leg (9 mm along the J5 axis), cut to what the bracket sweeps up to +/-120; nothing within 36.4 mm of the J5 axis (1.5 mm outside the rest blocks' corners). The bracket at +/-120 is also cut out of the carrier itself (about 3 mm3 off the bridge's lower edges, which touched first at 119.5). |
| A2 | J6: everything on the J6 rotor 3.0 mm further out: `GRIP_BOSS_H` 1.0 -> 4.0, `GRIP_GAP_TO_J6` 9.0 -> 12.0, `PAD_INSERT_Z` + 3.0. |
| A3 | J6 disc: flange r 14.5 .. 23.0, z 0.5 .. 4.0; step under it from r 17.85 out, to z 1.7, all round; pocket r 17.85 .. 21.15 to z 3.1, +/-24.145 deg about 247.5 deg. |
| A4 | New printed part `j6_shuttle`: L-section, foot r 18.0 .. 22.4 z 0.15 .. 1.55, tongue r 18.0 .. 21.0 to z 2.95, +/-10 deg (4.7 x 7.8 x 2.8 mm). Rides in the pocket. |
| A5 | New bought part `j6_stop_screw`: M3 x 6 set screw in J6's front stator hole at 67.5 deg, 1.5 mm proud (4.5 mm in; the hole's limit is 4.7). Drawn as its proud part only. |

## Requirements

| # | Requirement |
|---|---|
| R1 | `j6_carrier()`, `j6_disc()`, `j6_shuttle()`: one valid solid each. `ring()` differs only by its place (3 mm further out). |
| R2 | J5: at q5 = -120 and +120 carrier on bracket 0.000 mm / 0 overlap; at +/-119 clear; at +/-121 overlap; no overlap between. Home pose at q5 = +/-120: nothing on J5's output overlaps anything else. |
| R3 | J6: at q6 = -180 and +180 shuttle on screw and shuttle on the pocket's end, 0.000 mm / 0 overlap; at +/-179 the shuttle is clear of the screw; at +/-181 overlap; disc, shuttle, screw and `el05_j6` overlap nowhere between. |
| R4 | `checks/joint_stop_check.py` gains R2 and R3; FAILURES: 0. |
| R5 | `arm.py`: 0 clashes over `params.POSES`. Every existing `checks/*.py` exits as on main; each changed record explained. |
| R6 | Reported, not fixed: 0.5 mm from carrier to forearm at q5 = +/-120; in the rest pose J5 reaches +35 only; hand-sum stress on the shuttle (about 72 MPa at the EL05's 6 N.m peak, 22 at rated); cables and J5's upper plug beyond +/-90 not looked at; `sim/` stale (its ranges still J5, J6 +/-90); tool 3 mm longer. |
| R7 | STLs (`grip_j6_disc`, `grip_ring`, `j6_shuttle`, `d405_mount` if changed, wrist STLs by `export_wrist.py`), STEP, `export_arm.txt`, `BOM.md` (set screw), renders, `README.md`, `DESIGN_NOTES.md`. |

## Out of scope

`sim/`; strength; cable routing; the J6 concepts B, two pins and ball.

## Tasks

1. `params.py` (A2); `parts/gripper.py` (A3 .. A5); `parts/wrist.py` (A1, the screw placed on the carrier's link).
2. `checks/joint_stop_check.py` J5 and J6; run.
3. `arm.py`, every check; explain each changed record. A clash in a pose: stop and report.
4. `export_arm.py`, `export_wrist.py`; renders; BOM, README, notes.
5. Commit; merge into `main` only if R1 .. R5 hold.
