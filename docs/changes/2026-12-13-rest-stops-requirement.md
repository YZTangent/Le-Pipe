# Rest stops at the wrist (J6 carrier tabs, TPU ring on J5) and a raised carrier bridge: requirement

Branch `rest-stops`, base `main` ddde2d0. Owner decisions 2026-12-13.
Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/` on main).

## Purpose

1. Owner: in the rest pose, unpowered, the end effector points straight forward (roll, pitch, yaw 0): tabs on the
   J6 carrier that rest on the J2 plates.
2. Owner: in the rest pose the forearm is level with the floor: a TPU ring round J5 that fills the gap to J2.
3. Owner (raised while scoping, "more important"): the carrier's bridge must clear the XT30 (2+2) plug and wire
   on J5's upper port.

## State on main ddde2d0

Read from `params.py`, `parts/links.py`, `parts/wrist.py`, `checks/rest_contact.txt` and `DESIGN_NOTES.md`. Nothing
was built for this document; the build confirms or corrects each figure.

| Item | Value |
|---|---|
| Rest pose | `q2 = -90, q3 = 180, q5 = 0`; J5 axis 66.5 mm (`ELBOW_OFFSET`) straight above the J2 axis |
| `wrist_j5_bracket` to the J2 plates | 5.50 mm (`rest_contact.txt`): 66.5 - 32.5 plate lobe - 28.5 bracket lobe |
| `rs00_j5` to `rs10p_j2` | 9.50 mm (`rest_contact.txt`): 66.5 - 28.5 - 28.5 |
| `wrist_j6_carrier` to the J2 plates | 12.05 mm (`rest_contact.txt`) |
| J5 barrel | y -25.55 .. +25.55, r 28.5; plug shrouds at y 16.1 .. 22.4 |
| J5 bracket walls | \|y\| 25.55 .. 33.05, lobe r 28.5 |
| Carrier legs | \|y\| 34.55 .. 42.55, lobe r 22 |
| J2 plates | \|y\| 27.5 .. 35.5, lobe r 32.5, 2 mm chamfer on the outside face |
| Carrier bridge | underside 32.0 mm from the J5 axis: 3.5 mm above the barrel; 6 mm thick |
| Bracket floor | 3.0 mm under the barrel (`SADDLE`) |
| J5's upper plug | points along the tool axis at the bridge; a bent plug is assumed to stand 10 mm off the barrel (`J5_PLUG_H`, not measured). `DESIGN_NOTES.md`: "nothing can be plugged there" |

## Owner decisions

| # | Decision |
|---|---|
| D1 | Raise the bridge: `params.J6_GAP_TO_J5` 9.5 to 18.0, that is 12 mm of air off the J5 barrel plus the 6 mm bridge. |
| D2 | Tabs on the J6 carrier, one at each leg, land on the J2 plates. Each tab's foot steps inward in Y onto the plate's lobe and passes outside the ring. |
| D3 | A TPU ring on the J5 motor's barrel, slid on before the motor goes into the bracket. |
| D4 | The design as presented on 2026-12-13 ("lgtm"), including A1 to A5 below. |

Costs of D1 (arithmetic, the build confirms): `J6_FACE_Z` 82.0 to 90.5; J5 axis to fingertips 237.6 to 246.1 mm;
carrier legs 8.5 mm longer; more holding torque at J5, J3 and J2, payload at reach lower (`loads.py` gives the figures).

Rejected: tabs on the turret fork's walls (they would not land on the J2 plates); leaving J5's upper port empty
with a split harness; J5 turned back with its plugs sideways (bridge sweeps over them beyond about 45 deg);
a ring over the bracket's lobes (cannot be closed; the owner's ring is on the motor).

## Assumptions (not owner decisions unless listed in D4)

| # | Assumption | Why |
|---|---|---|
| A1 | The ring's pad lands on the J2 motor's casing (`rs10p_j2`), 9.5 mm, not on the J2 plates. | The J5 barrel ends at \|y\| 25.55 and the plates start at 27.5. |
| A2 | The ring is a thin band (about 2 mm) all round with one 9.5 mm pad on the side that faces the upper arm at rest. | The bracket's floor is 3.0 mm under the barrel. |
| A3 | The band sits beside the plug shrouds (y 16.1 .. 22.4), with no cut-outs. Its width and place along the barrel are set in the build. | Both ports stay usable. |
| A4 | Tabs are part of the carrier print, bare PETG on PETG, 0.0 mm at `q5 = 0` in the rest pose. | As the J2 stops (2026-12-06, D3). |
| A5 | The ring is drawn at exactly 9.5 mm: no preload, and the TPU's squash under the forearm's weight is not modelled. "Level" is nominal. | Nothing to size it from. |
| A6 | Each tab's contact is forward of the J5 axis (toward the tool): 25.5 to about 31 mm forward, on the front of the plate's round end (52 to 73 deg from its top), so the foot is a hook, on a strut about 35 mm long off the leg. Set in the plan, after the 15 to 20 mm first expected was found to cost `wrist_down`. | A tab pointing straight at the J2 axis stops no rotation. A foot nearer than 25.5 mm (24 mm half body + `RUN_CLEAR`) swings into the bracket and forearm before `q5 = 90`. |
| A7 | The plug on J5's upper port is checked as a box: 2 x `PLUG_HALF_W` across, as long as the shroud, `J5_PLUG_H` = 10 mm off the barrel. No cable beyond it. | The size `j4_elbow_check.py` already uses for the lower plug. |
| A8 | New part label `wrist_j5_rest_ring`, placed with the J5 bracket (it does not turn with q5); STL `wrist_j5_rest_ring.stl`, material TPU in `export_arm.txt`. | The ring is on J5's body, which is fixed to the bracket. |
| A9 | No ADR: an entry goes in `DESIGN_NOTES.md`. | Project convention. |

## Requirements

| # | Requirement |
|---|---|
| R1 | `J6_GAP_TO_J5` = 18.0. The bridge's underside is 12.0 mm from the J5 barrel. The plug box of A7 on J5's upper port clears every part of the carrier by at least `RUN_CLEAR` (1.5 mm) over the whole q5 range checked in R5. |
| R1a | Owner, 2026-12-15: 12 mm of air stays; the plug box clears the carrier by 1.18 mm, accepted in place of R1's `RUN_CLEAR`. The check holds it to 1.15. |
| R2a | Owner, 2026-12-15: one centre tongue on the carrier's bridge that lands on the J2 motor replaces D2's two tabs on the J2 plates (A4, A6 and R2 read "the tab" and "`rs10p_j2`"). Reason: folded lift clear of the fork to 85 deg (plate tabs: 50). |
| R2 | Rest pose, `q5 = 0`: both tabs touch their J2 plate, 0 mm gap, 0 overlap. At `q5` one degree toward tool-up: clear. One degree toward tool-down: overlap. Which sign of q5 is tool-down is taken from the built model and stated. |
| R2b | Owner, 2026-12-16: no TPU ring (D3, A1, A2, A3, A5, A8, R3, R4's ring are withdrawn). The J5 bracket's walls grow to a 32.5 round end with a 1.5 mm rest block each that lands on the J2 plates at `q3 = 180` (0 mm, no overlap; clear at 179, cutting at 181). The tab is a bent strap with no sharp inside corner, and `q5 = 90` stays clear. Both parts mesh to a closed surface. |
| R3 | Rest pose, `q3 = 180`: the ring's pad touches `rs10p_j2`, 0 mm gap, 0 overlap. At `q3 = 179`: clear. At `q3 = 181`: overlap. |
| R4 | `wrist_j6_carrier` and `wrist_j5_rest_ring` are each one valid solid. The ring passes the bracket's floor, walls and both plug shrouds with no overlap when seated. |
| R5 | A q5 sweep, at `q4 = 0` and in the rest pose and the home pose, lists the range over which the tabs, the ring and the plug box are clear of the bracket, the forearm and each other. Any range lost against today's is reported with the part that stops it; it is not accepted silently. `wrist_up` and `wrist_down` (q5 = -90, +90) stay clear, or the loss is shown to the owner before anything else is changed. |
| R6 | `arm.py`: 0 clashes over `params.POSES`. Every check in `checks/` exits 0 with no new failures. |
| R7 | Every part that changed is listed with its volume before and after. Parts not meant to change (all but `wrist_j6_carrier` and the new ring) keep their volume; one that changes is reported. |
| R8 | `loads.py` rerun: moving mass, holding torques and payload at reach before and after. |
| R9 | Exports written again: `wrist_j6_carrier.stl`, `wrist_j5_rest_ring.stl` (new), `arm_home.step`, `export_arm.txt`. |
| R10 | `DESIGN_NOTES.md` entry; its "Open" items on the missing rest contact and on J5's upper plug are updated; comments that state 9.5, 82.0, 237.6 or "3.5 mm of air" for these are corrected. `rest_contact.py`'s docstring no longer says the J5 bracket lands on the shoulder plate. |

## Checks

| # | Item |
|---|---|
| C1 | `checks/rest_stop_check.py` (new): R2, R3, R4, in the manner of `j2_stop_check.py`. |
| C2 | `checks/j5_sweep_check.py` (new): R1, R5. |
| C3 | `arm.py` and all of `checks/*.py` (R6); volumes of all parts before and after (R7); `loads.py` (R8). |

## Not in scope

- Strength of the tabs, the carrier's longer legs and the J2 plates' lobes.
- The TPU's stiffness and how far the forearm sinks into it.
- The cable's route from J5's upper port to J6 and the gripper motor, beyond the plug box.
- Renders, README (its 237.6 mm and 670 mm figures go stale and are listed in the `DESIGN_NOTES.md` entry), `BOM.md`.
- The `mujoco-sim` branch.
