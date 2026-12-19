# Bill of Materials (Non-3D-Printed Parts)

All bought parts required to build **Le-Pipe**, derived from `arm.py`, `params.py`, `fasteners.py`, `parts/`, and [`exports/bom_fasteners.txt`](exports/bom_fasteners.txt).

> **Note:** Fastener totals are cross-checked against the CAD by `checks/fastener_check.py`. Printed parts are listed separately in [`exports/export_arm.txt`](exports/export_arm.txt) (plus the wrist parts from `export/export_wrist.py`).

---

## Actuators

| Item | Spec | Qty | Where used |
|---|---|---:|---|
| RobStride RS00 | Quasi-direct-drive actuator | 3 | J1 (base yaw), J4 (forearm roll), J5 (wrist pitch) |
| RobStride RS10P | Quasi-direct-drive actuator | 2 | J2 (shoulder pitch), J3 (elbow pitch) |
| RobStride EL05 | Quasi-direct-drive actuator | 2 | J6 (wrist roll), gripper |

---

## Bearings & Linear Motion

| Item | Spec | Qty | Where used |
|---|---|---:|---|
| AXK3552 needle thrust bearing | 35 × 52 × 2 mm needle cage | 2 | J1 (base), J4 (forearm roll) |
| AS3552 thrust washer | 35 × 52 × 1 mm hardened raceway washer (2 per bearing; often sold as a set with AXK3552) | 4 | J1 (2), J4 (2) |
| 608 ball bearing | 8 × 22 × 7 mm (608-2RS or 608ZZ) | 3 | Off-side pivots at J2 (shoulder), J3 (elbow), J5 (wrist pitch) |
| MGN7 linear rail | 160 mm length, 7 × 4.8 mm, 15 mm hole pitch, 5 mm end offset (HIWIN MGN7R profile) | 1 | Gripper |
| MGN7C linear carriage | 22.5 × 17 mm, 8 mm stack height, 4× M2 mounting holes | 2 | Gripper jaws A & B |

---

## Fasteners

### Socket Head Cap Screws (SHCS, DIN 912 / ISO 4762)

| Size | Qty | Where used |
|---|---:|---|
| M2 × 8 | 16 | `rail` (8) — MGN7 rail onto `grip_carrier`, into M2 heat-set inserts; `finger_a` (4), `finger_b` (4) |
| M3 × 6 | 40 | `j1_stator` (6), `ua_rear_j2` (4), `ua_rear_j3` (4), `ua_lid` (6), `elbow_j4_stator` (6), `fa_lid` (6), `carrier_stator` (8) |
| M3 × 8 | 21 | `ua_pivot_j2` (1), `ua_pivot_j3` (1), `j5_stator` (6), `j5_rear` (4), `j5_pivot` (1), `j6_rear` (4), `ring_rear` (4) |
| M3 × 12 | 16 | `roll_end_legs` (8), `j5_plate_motor_legs` (4), `j5_plate_pivot_legs` (4) |
| M3 × 16 | 37 | `j1_rotor` (6), `ua_plate_j2_motor` (4), `ua_plate_j2_pivot` (4), `ua_plate_j3_motor` (4), `ua_plate_j3_pivot` (4), `roll_end_rotor` (6), `j5_rotor` (6), `ring_side` (3) |
| M4 × 6 | 15 | `ua_stator_j2` (6), `ua_stator_j3` (6), `j6_disc_rotor` (3) |
| M4 × 16 | 12 | `j2_rotor` (6), `elbow_j3_rotor` (6) |

### Countersunk Socket Screws (DIN 7991 / ISO 10642)

| Size | Qty | Where used |
|---|---:|---|
| M3 × 6 set screw (grub screw) | 1 | `j6_stop_screw` — J6's end stop: in J6's front stator hole at 67.5°, 4.5 mm in (limit 4.7), 1.5 mm proud. Not a declared joint; not in `exports/bom_fasteners.txt` |
| M4 × 8 countersunk | 3 | `pinion_rotor` (3) — flush in the pinion's 5.5 mm flange; 2.5 mm into the EL05 rotor (limit 2.7) |

### Unchecked / Length-to-Suit Screws

Lengths are not declared in code (only head clearance is checked in `fastener_check.py`):

| Size | Qty | Notes |
|---|---:|---|
| M4 SHCS (length to suit, e.g. M4 × 8 or M4 × 10) | 10 | `base_to_profile` — `base_sleeve` foot (4.8 mm under head) into M4 T-nuts in 20-series profile |

### Heat-Set Inserts & Nuts

| Item | Spec | Qty | Where used |
|---|---|---:|---|
| M3 × 5 heat-set brass insert | 4.0 mm OD × 5 mm long (pressed into 3.8 mm bore) | 27 | `ua_pivot_j2` (1), `ua_pivot_j3` (1), `ua_lid` (6), `fa_lid` (6), `j5_pivot` (1), wrist accessory pads (12: 4 used by D405 mount, 8 spare; 15 min without pads) |
| M2 × 5 heat-set brass insert | 3.0 mm OD × 5 mm long (pressed into 2.9 mm bore) | 8 | `rail` (8), in the `grip_carrier` arms |
| M3 hex nut | DIN 934 (5.5 mm AF × 2.4 mm thick) | 35 | `ua_plate_j2_motor` (4), `ua_plate_j2_pivot` (4), `ua_plate_j3_motor` (4), `ua_plate_j3_pivot` (4), `roll_end_legs` (8), `j5_plate_motor_legs` (4), `j5_plate_pivot_legs` (4), `ring_side` (3) |
| M4 T-nut | 20-series aluminium extrusion slot | 10 | `base_to_profile` |

---

## Base Mount & Consumables

| Item | Spec | Qty | Notes |
|---|---|---:|---|
| 60 × 20 aluminium extrusion | 20-series profile (3 slots at 20 mm pitch) lying along Y under the whole foot; or two 40 × 20 lying across, one under each end of the foot (rows 20 mm apart); length to suit rig/bench | 1 (or 2) | Bolts to `base_sleeve` foot (`60 × 150 mm`) |
| 2 mm rubber sheet / grip pad | Cut to 24.4 × 12 mm (or print `grip_pad.stl` in TPU) | 2 | Flush fingertip pads |
| PETG filament | — | — | Structural printed parts |
| TPU filament (optional) | — | — | optional `grip_pad.stl` (×2) |

---

## Optional: Wrist Camera (Intel RealSense D405)

Excluded from the main fastener totals above:

| Item | Spec | Qty | Where used |
|---|---|---:|---|
| Intel RealSense D405 | Short-range depth camera (+ USB-C cable) | 1 | `d405_mount` on upper (`-X`) wrist pad |
| M3 × 10 SHCS | DIN 912 | 4 | `d405_to_pad` (into upper accessory pad inserts) |
| M3 screw (length to suit) | Through 1.5 mm cup floor into camera rear M3 threads | 2 | `d405_camera` |

---

## Electronics & Wiring (Not Modeled in CAD)

Not sized or drawn in the CAD, but required to run the arm:
- DC power supply sized for the 7 RobStride actuators
- USB-to-CAN adapter(s) and CAN bus / power cabling & connectors for RS00, RS10P, and EL05
- Cable sleeving / zip ties for routing through the hollow link trays
