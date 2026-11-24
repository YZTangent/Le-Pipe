# Socket cap screws in place of every countersunk screw: requirement

Branch `explore/hex-head-screws`, worktree `.worktree/hex-head-screws`, base `main` 9220f85.
Owner decisions 2026-11-24. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).

## Purpose

Owner: "i notice we have several counter sunk screwheads. i want hex head only".

## Owner decisions

| # | Decision |
|---|---|
| D1 | "Hex head" = ISO 4762 socket head cap screw (hex key), head in a round counterbore, as in `forearm_j4_cap`. |
| D2 | Heads stay flush: thicken each part that needs it and carry the change into its neighbours. |
| D3 | Only the screws this project draws. The motors' own factory countersinks (RS00 rear cap) stay. |

## Now (countersunk)

| Site | Screws | Part | Why flush |
|---|---|---|---|
| S1 | 6 x M3x8, J1 front face, 50 mm circle | `base_sleeve` flange, 3.5 mm | heads under the AS3552 lower washer |
| S2 | 6 x M4, RS10P stator, 51 mm circle | upper-arm motor plates (J2, J3), 6 mm | 1.5 mm to the fork wall / elbow plate |
| S3 | 4 x M3, RS10P rear cap, 38 mm circle | upper-arm pivot plates (J2, J3), 6 mm, 1.5 mm rear-cap pocket | same 1.5 mm |
| S4 | 8 x M3x8, EL05 front face, 41.5 mm circle | `grip_carrier` ring, 4.6 mm | the crank sweeps 1 mm over the ring |

## Requirements

Project counterbores: M3 head 3.0 mm radius x 3.2 deep, M4 head 3.8 mm radius x 4.2 deep (heads 0.2 below the face).

| # | Requirement |
|---|---|
| R1 | S1: flange `J1_SEAT_T` 3.5 -> 5.0 mm (same as `J4_CAP_T`: 3.2 counterbore + 1.8 under the head). M3x6, 4.2 mm into the stator. The rim scallop above each head stays. Everything above the flange (J1 rotor stack, turret, J2 axis) rises 1.5 mm; `j1_spacer` 6.5 -> 8.0. J1 rotor screws: head sink 4.0 -> 3.5, M3x16 -> M3x18, still 4.5 mm into the rotor. |
| R2 | S2 + S3: upper-arm side plates 6 -> 8 mm (new `UA_PLATE_T`). Motor plate: 3.8 mm under each M4 head. Pivot plate: 8 - 1.5 pocket - 3.2 = 3.3 mm under each M3 head. `PIVOT_IN` 36.3 -> 38.3, so the turret fork walls, the elbow plates, the J4 cup's seats and the elbow hub follow (+2 mm each side). The forearm's own plates and every other `PLATE_T` stay 6 mm. Running clearance stays 1.5 mm. |
| R3 | S4: carrier ring 4.6 -> 6.1 mm, 2.9 mm under each M3 head (the countersink's straight part was 2.9). Everything above the ring (crank, rods, rail seat, carriages, jaw blocks, fingers, end covers) rises 1.5 mm: `GRIP_RAIL_SEAT` 12.6 -> 14.1. The tool tip moves 1.5 mm further from J6. |
| R4 | No countersunk cutter (`Cone` head) is left in `parts/` for a screw. |
| R5 | All checks rerun with no new interference; loads and payload updated; README, DESIGN_NOTES, renders and exports redone. |

## Consequences

- J2 axis 116.3 -> 117.8 mm above the table; fork and elbow 4 mm wider overall; gripper 1.5 mm longer.
- Thinner plastic under the heads than the countersinks had at S1 (1.8 vs 2.0 straight) and S2 (3.8 vs 4.0); same at S4. S1 matches J4, which the owner already accepted.
