# Carrier screws levelled, side screw moved, pinion on countersunk M4x8: requirement

Branch `gripper-clock`, stacked on `rail-inserts` 7eb414e (itself on `main` 4bd6150; `main` is at f45ce5a on 2026-12-12).
Owner decisions 2026-12-09 and 2026-12-12. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).

## Purpose

Owner: turn things "so that the 8 screws are aligned (top 2 screws are parallel to the floor basically) instead of
slightly offset", so that "we can use the small space in between them to put a little side slide stopper for the
racks" (the stopper is a later change). And on the pinion: "make the pinion extend all the way to the plate (the
tooth all hang loose in the air rn and is a massive pain to print), and change these to countersunk".

## Before (`rail-inserts` 7eb414e)

- `params.GRIP_MOTOR_CLOCK = 8.0`: the gripper motor is turned 8 deg in L6 so its four rear screws (37 + 90k in
  the motor) fall at 45 + 90k in `grip_ring`. Its eight front holes (22.5 + 45k in the motor) therefore sit 8 deg
  off in `grip_carrier`: 30.5 + 45k from the rail.
- `parts/gripper.py`: `REAR_ANGLES = (45, 135, 225, 315)` written out; `SIDE_ANGLES = (0, 120, 240)`; the disc's
  3 x M4 and three pin holes at the J6 rotor's own angles (holes 1, 3, 5: 90.4 / 210.4 / 330.4; pins 60.4 / 180.4 /
  300.4).
- `parts/gripper_rack.py` `pinion()`: flange to z = 3.5, a 5.7 mm radius stem to the teeth, teeth z = 6.0 .. 11.6
  (they overhang the stem by 2.7 mm over 2.5 mm of height); 3 x M4x6 button heads (`F.M4_BUTTON`) standing on the
  flange, a tooth pointing at each (tooth tips at 8.4 mm, the heads' inner edge at 8.2: they overlap in plan).

## Owner decisions

| # | Decision |
|---|---|
| D1 | The gripper motor turns, not the rail: `GRIP_MOTOR_CLOCK` 8 -> 0. Rail, ring, pads and camera stay where they are on the wrist. "the back 4 screws wont be nice, but thats fine". |
| D2 | "we can move the side screw if needed". |
| D3 | The J6 disc keeps its 3 x M4x6 cap-head screws. The disc "is so freely editable, since its rotating on the J6 face so 'true up' literally dont matter to it". |
| D4 | Pinion: teeth down to the flange. |
| D5 | Pinion screws: countersunk, DIN 7991, M4x8 ("lets try to fit a x8"), flange 5.5 mm. |
| D6 | Stacked on `rail-inserts`. |

## Assumptions (not owner figures)

| # | Assumption | Why |
|---|---|---|
| A1 | Side screws at 0, 105, 240 deg (only the 120 one moves). | Probe, motor at 0: at 120 the side screw meets the rear screw at 127 in ring and disc. With 0 and 240 kept, 105 leaves 1.83 mm to the rear screw in the ring; freeing all three gains under 0.1 mm on the thinnest wall. |
| A2 | The disc's rotor pattern (3 x M4, 3 pins) is turned -15 deg against the ring (same holes 1, 3, 5): `DISC_CLOCK = -15`. So with the J6 motor at its zero the gripper sits 15 deg from where it does today; J6's zero is set to suit (D3). | Probe: thinnest wall in the disc 0.69 mm (an M4 head recess to a rim scallop); side hole to an M4 recess 0.77 (as today), to a pin hole 1.33, nut slot to nut slot 2.56. Other clocks tried were no better than 0.78. The M4 recesses are 0.90 mm from the disc's rim at any clock, as today. |
| A3 | DIN 7991 M4 head: 8.0 mm across (7.64 min), 2.3 tall, 90 deg cone, 2.5 mm hex. | Supplier tables found by web search 2026-12-12, not the standard itself. |
| A4 | Countersink 8.4 mm across at the flange's top, 90 deg; made smaller only if, as built, it cuts a tooth. | Probe: with a tooth gap centred on the screw a cylinder of 8.0 clears the teeth by 0.21 mm, 8.4 by 0.01, 9.0 cuts two teeth. |
| A5 | The pinion's screw and pin holes are turned against its teeth so that a tooth gap is centred on each screw (about 15 deg). The racks do not change. | The pinion sits on a rotor, as the disc does (D3). |
| A6 | The pinion's three pin holes become blind pockets from the underside, 3.6 mm deep (as the disc's `PIN_DEPTH`; pins stand 3.0). | Through holes would now cut the teeth: the pin holes span radius 6.7 .. 11.0, the teeth 5.7 .. 8.4. |
| A7 | Engagement in the rotor stays 2.5 mm (limit 2.7): a countersunk screw's length includes its head, 8 - 5.5. | Arithmetic. |
| A8 | `F.M4_BUTTON` leaves the table if nothing else uses it. | No button head left in the arm. |

## Requirements

| # | Requirement |
|---|---|
| R1 | `params.GRIP_MOTOR_CLOCK = 0.0`. The carrier's eight stator screws are at 22.5 + 45k deg from the rail (symmetric about it); nothing else of the carrier changes. |
| R2 | `parts/gripper.py`: the ring's rear screws are derived from `E.STATOR_REAR_MOUNT_ANGLES_DEG` and `P.GRIP_MOTOR_CLOCK` (37 / 127 / 217 / 307), not written out. `SIDE_ANGLES = (0, 105, 240)`. Pads, inserts and the 0 deg head bore through the +X pad unchanged. |
| R3 | `grip_j6_disc`: rim scallops follow the rear screws; side holes and nut slots follow `SIDE_ANGLES`; M4 holes, head recesses and pin holes turned by `DISC_CLOCK` (-15). Screws stay 3 x M4x6 cap head, 2.5 mm into the rotor. |
| R4 | `pinion()`: flange z = 0 .. 5.5; teeth z = 5.5 .. 11.6, no stem, no overhang; a tooth gap centred on each screw; blind pin pockets (A6); 3 x M4x8 DIN 7991, heads flush with the flange's top, in 90 deg countersinks (A4) that cut no tooth. Flange top to the racks' underside (6.0): 0.5 mm. |
| R5 | `fasteners.py`: an M4 countersunk size (A3), a countersink cutter, a head of that shape for `Joint.head()`; seat = the face the head is flush with, length counted from there. No countersink figure in a part file. |
| R6 | `checks/fastener_check.py`: a countersunk head is tested as a cone (it overlaps nothing; the plastic it bears on, round the cone, is the declared part's); shank, thread match, engagement and tip limit as for any thread joint; BOM line `M4 x 8 countersunk head qty 3`. Every other joint's lines unchanged but for what the 8 deg turn changes (`carrier_stator`, `ring_rear`, `ring_side`, `j6_disc_rotor`, `pinion_rotor`). 0 failures. |
| R7 | `checks/roll_check.py` turns the disc by `DISC_CLOCK` so that it still reports "q6=0: no overlap" with the pins; `checks/joint_check.py` and any view that names the 0 deg / 120 deg side screw or the rear angles follow the code. |
| R8 | All changed parts valid, one solid: `grip_carrier`, `grip_ring`, `grip_j6_disc`, `grip_pinion`. Walls of A1, A2 and A4 measured on the built parts and reported. |

## Checks and records

- `arm.py`: 0 clashes (7 poses, jaws closed and open). All `checks/*.py` exit 0.
- Re-export: `grip_carrier`, `grip_ring`, `grip_j6_disc`, `grip_pinion` STLs, `exports/step/arm_home.step`, `export_arm.txt`, `bom_fasteners.txt`.
- `DESIGN_NOTES.md` entry, with the J6 zero's 15 deg shift and the thin walls named.

## Out of scope

- The racks' side stopper between the levelled screws.
- `parts/gripper_mech.py` (not in the arm): it follows `GRIP_MOTOR_CLOCK` by itself; not checked.
- `parts/d405_mount.py`; `renders/`, `README.md`; rebasing onto `main` f45ce5a (after this, with `rail-inserts`).
- Strength of the 0.7 to 0.9 mm walls in the disc; they are between pockets, as today's 0.77 and 0.90 are.
