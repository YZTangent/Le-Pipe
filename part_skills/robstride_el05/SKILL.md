---
name: fc-part-robstride-el05
description: >-
  Integration reference, verified dimensions, EL05 vs RS05 variant comparison,
  mounting bolt and dowel pin specifications, explicit AMASS XT30PB(2+2)
  connector clearances, and build123d usage guide for the RobStride EL05
  (EduLite 05) 6.0 Nm quasi-direct-drive BLDC actuator modeled in
  lib/robstride_el05.py and specified in lib/robstride_el05_spec.json. Read on
  demand via view_file; not a registered Jetski skill.
---

<!-- not-a-registered-skill -->

# RobStride EL05 / EduLite 05 (`lib/robstride_el05.py`)

Parametric model: `lib/robstride_el05.py` | Authoritative spec:
`lib/robstride_el05_spec.json`

## 1. Overview & Verified Specifications

- **Manufacturer & Part Number**: RobStride Dynamics (Beijing Lingzu Times
  Technology Co., Ltd.) `EL05` (`EduLite 05` 6.0 N·m QDD Integrated Actuator).
- **Source Spec Sheet & STEP Reference**: Official RobStride `EL05User
  Manual260713.pdf` (v1.0, Sections 1.1–2.3, pp. 8–12) and official B-Rep CAD
  assembly `Product Literature/CAN2.0/EL05/el05.stp` (SHA-256
  `9c1b24183bbf1dfce6a03e03e2484e6589874cc30a5179122a9eea21d0656033`).
- **Verification**: **100% Datasheet + STEP Verified** (`0` unverified/guessed
  dimensions).
- **Envelope Dimensions**:
  - Cylindrical stator housing: `STATOR_HOUSING_OD` (`Ø46.0 mm`) ×
    `HOUSING_LENGTH` (`44.0 mm`, `Z` from `0.0` down to `-44.0 mm`).
  - Protruding output rotor locating pins: `ROTOR_DOWEL_COUNT` (`3×`) ×
    `ROTOR_DOWEL_PIN_D` (`Ø4.0 mm`) protruding `DOWEL_PIN_PROTRUSION` (`3.0 mm`)
    to `DOWEL_PIN_TIP_Z` (`+3.0 mm`), giving overall axial length `TOTAL_LENGTH`
    (`47.0 mm`, overall bbox `46.0 × 46.0 × 47.0 mm`).
- **Mass & Key Ratings**:
  - Mass: `MASS_G` (`242.0 g ± 3 g`, `MASS_KG = 0.242 kg`).
  - Supply: `RATED_VOLTAGE_V` (`48.0 VDC`, operating range `VOLTAGE_RANGE_V`
    `15–60 VDC`).
  - Reduction & Torque: `GEAR_RATIO` (`9.0:1`), `RATED_TORQUE_NM` (`1.8 N·m` @
    `RATED_SPEED_RPM` `100 rpm`), `PEAK_TORQUE_NM` (`6.0 N·m`),
    `NO_LOAD_SPEED_RPM` (`430 rpm`).
  - Control & Encoders: Dual `ENCODER_BITS` (`14-bit`) absolute magnetic
    encoders; onboard FOC driver supporting RobStride private CAN 2.0B (29-bit
    extended ID), CANopen, and MIT dynamic impedance mode at `1 Mbps`.
- **Canonical Coordinate Frame & Datum Convention**:
  - **Origin `(0, 0, 0)`**: Centered on the output rotation axis (`Axis.Z`),
    flush with **both** the stationary front stator mounting face
    (`STATOR_FRONT_Z = 0.0 mm`) and the coplanar rotating output rotor face
    (`ROTOR_FACE_Z = 0.0 mm`).
  - **`+Z` axis**: Points outward from the output rotor into the driven link
    (`3× Ø4.0 mm` dowel pins span `Z in [0.0, +3.0] mm`; motor body spans
    `Z in [-44.0, 0.0] mm` down to `REAR_CAP_Z = -44.0 mm`).
  - **`-Y` axis**: Radial exit direction (`WIRE_EXIT_DIRECTION = (0.0, -1.0,
    0.0)`) of the recessed side AMASS `XT30PB(2+2)-M.G.B` power + CAN receptacle
    window (`Z in [-39.30, -33.40] mm`).

### EL05 (EduLite 05) vs. RS05 (Flagship) Variant Comparison

> [!WARNING]
> While **EL05** and **RS05** share the same `Ø46 × 44 mm` housing envelope and
> the same M3/M4 bolt circle diameters (`Ø41.5`, `Ø38.5`, `Ø24.0 mm`), **their
> 3× Ø4.0 mm rotor dowel pin BCDs are NOT interchangeable (`Ø17.70 mm` on EL05
> vs. `Ø19.00 mm` on RS05)**! Always use `ROTOR_DOWEL_BCD` and
> `robstride_el05_dowel_pin_locations()` from `lib/robstride_el05.py`.

Feature | RobStride EL05 (`robstride_el05`) | RobStride RS05 (Flagship)
:--- | :--- | :---
Gearbox & Ratio | Powder-metallurgy planetary, **`9.0 : 1`** | Machined-steel planetary, **`7.75 : 1`**
Peak / Rated Torque | **`6.0 N·m`** / **`1.8 N·m`** | `5.5 N·m` / `1.6 N·m`
No-Load Speed (48 V) | **`430 rpm`** | `480 rpm`
Mass | **`242 g ± 3 g`** | `191 g ± 3 g`
Front Stator Pattern | `8× M3` on **`Ø41.5 mm`** BCD (manual Depth 6 / STEP 5.0) | `8× M3` on **`Ø41.5 mm`** BCD (Depth 7)
Rear Stator Pattern | `4× M3` on **`Ø38.5 mm`** BCD @ `37°` (Depth 8) | `4× M3` on **`Ø38.5 mm`** BCD @ `37°` (Depth 10)
Output Rotor Bolts | `6× M4` on **`Ø24.0 mm`** BCD (**Depth 3.0 mm**) | `6× M4` on **`Ø24.0 mm`** BCD (Depth 3.5 mm)
Output Dowel Pins | `3× Ø4.0 × 3.0 mm` on **`Ø17.70 ± 0.03 mm` BCD** | `3× Ø4.0 × 3.0 mm` on **`Ø19.00 ± 0.02 mm` BCD**
Rotor vs. Stator Step | **Coplanar (`0.0 mm` step)** at `Z = 0.0 mm` | Rotor proud by `+0.5 mm` above front stator

---

## 2. Salient Mechanical Features & Mounting Interfaces

Reference the **named constants and helper functions** from `lib/robstride_el05.py`
rather than hard-coding numeric literals. For general FDM screw head seats,
counterbores, and clearance rules, consult `fc-cad-best-practices` and
`part_skills/fasteners/SKILL.md`.

- **Output Rotor Interface (`Z = ROTOR_FACE_Z = 0.0 mm`)**:
  - **6× M4 Tapped Bolt Circle**: `ROTOR_MOUNT_HOLES_XY` /
    `robstride_el05_rotor_mount_holes()` (`ROTOR_MOUNT_HOLE_COUNT = 6` on
    `ROTOR_MOUNT_BCD`, bolt size `ROTOR_MOUNT_BOLT = "M4"`).
  - **As-modeled tap bore vs. printed clearance hole**: `ROTOR_MOUNT_BORE_D` is
    the internal M4 tap bore in the rotor; drill `ROTOR_MOUNT_BOLT_CLEARANCE_D`
    in the printed driven link/crank!
  - **SHALLOW BLIND THREAD WARNING**: Rotor M4 thread depth is only
    `ROTOR_MOUNT_DEPTH` (`3.0 mm`). Per the RobStride manual (*"When fixing, the
    screw depth should not exceed the depth of the casing thread"*), size the
    driven flange web thickness under the M4 screw head so screw tip protrusion
    into the rotor never exceeds `ROTOR_MOUNT_MAX_SCREW_PROTRUSION` (`2.7 mm`;
    e.g., an `M4×8` SHCS requires a `5.5 mm` flange web).
  - **3× Protruding Ø4.0 mm Steel Dowel Pins**: Centered at
    `ROTOR_DOWEL_PINS_XY` / `robstride_el05_dowel_pin_locations()` on
    `ROTOR_DOWEL_BCD`, protruding `DOWEL_PIN_PROTRUSION` (`+3.0 mm`) along `+Z`.
    Every part bolting to the output rotor MUST bore `3×` matching pockets of
    diameter `ROTOR_DOWEL_SLIP_BORE_D` and depth ≥ `ROTOR_DOWEL_MIN_POCKET_DEPTH`
    so the driven link seats flush on `Z = 0.0 mm` and transfers shear torque
    through the 3 steel dowels!
  - **Center Pilot Bore**: `ROTOR_PILOT_BORE_D` × `ROTOR_PILOT_BORE_DEPTH`
    (`Ø9.0 × 1.0 mm` counterbore at `Z = 0.0 mm`, coaxial `ROTOR_CENTER_RELIEF_D`
    below) available for optional concentric registration bossing.

- **Front Stator Interface (`Z = STATOR_FRONT_Z = 0.0 mm`)**:
  - **8× M3 Tapped Bolt Circle**: `STATOR_FRONT_MOUNT_HOLES_XY` /
    `robstride_el05_stator_mount_holes(rear=False)` on `STATOR_FRONT_MOUNT_BCD`
    (`22.5° + k × 45°`, bolt size `STATOR_FRONT_MOUNT_BOLT = "M3"`).
  - Drill `STATOR_MOUNT_BOLT_CLEARANCE_D` in the printed bracket, and keep M3
    screw protrusion ≤ `STATOR_FRONT_MAX_SCREW_PROTRUSION` (STEP blind depth
    `STATOR_FRONT_MOUNT_STEP_DEPTH`, manual `STATOR_FRONT_MOUNT_DATASHEET_DEPTH`).
  - **MANDATORY CENTRAL CLEARANCE BORE**: Because `ROTOR_FACE_Z` (`Ø30.0 mm`
    rotating rotor) is **coplanar** with `STATOR_FRONT_Z` (`Z = 0.0 mm`) and
    carries `3× Ø4.0 mm` protruding pins, any stationary front stator plate MUST
    have a central through-bore ≥ `FRONT_STATOR_MIN_CLEARANCE_BORE_D` (`Ø36.0 mm`)
    to prevent rubbing against the rotor!

- **Rear Stator Cap Interface (`Z = REAR_CAP_Z = -44.0 mm`)**:
  - **4× M3 Stepped Bolt Circle**: `STATOR_REAR_MOUNT_HOLES_XY` /
    `robstride_el05_stator_mount_holes(rear=True)` on `STATOR_REAR_MOUNT_BCD` at
    `STATOR_REAR_MOUNT_ANGLES_DEG` (`37°, 127°, 217°, 307°`).
  - Drill `STATOR_MOUNT_BOLT_CLEARANCE_D` in the rear bracket, and keep M3 screw
    protrusion past `Z = -44.0 mm` between `3.5 mm` (past the `1.8 mm` rear-cap
    entry counterbore) and `STATOR_REAR_MAX_SCREW_PROTRUSION`.
  - **Do NOT drill at `(53°, 143°, 233°, 323°)`**: those 4 positions on
    `REAR_CASE_SCREW_BCD` are occupied by factory M2.5 rear-cap assembly screws!

---

## 3. Connectors, Wire Egress & Explicit Clearances (Rule 2C)

- **Connector Type**: Single recessed right-angle **AMASS `XT30PB(2+2)-M.G.B`**
  male 2+2 DC power + CAN bus receptacle on the **`-Y`** side of the rear
  housing (`CONN_WINDOW_X`, `CONN_WINDOW_Z`), mating with **AMASS
  `XT30(2+2)-F.G.B`** female line plugs (daisy-chained across wrist/gripper
  joints via T-splitter harnesses).
- **Pinout**: `VBAT+` (`+48 V`), `GND` (`2× Ø2.0 mm` gold split bullet pins at
  `XT30PB_PWR_PIN_X`) + `CAN-L`, `CAN-H` (`2× 0.4 mm` square signal pins at
  `XT30PB_CAN_PIN_X`, `XT30PB_CAN_PIN_Z`).
- **Explicit Clearances**:
  - Radial housing pocket clearance: `DEFAULT_CLEARANCE_MM` (`+0.3 mm` per side).
  - **Opt-In Connector & Harness Corridor**: `cutout_robstride_el05()` defaults
    to `connector_clearance=0.0` (cylindrical body + rotor/dowel envelope only).
    Whenever a printed cradle, clamp, or wrist shell wraps `Z in [-39.5, -33.2]`
    on the `-Y` face, pass
    `connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM` (`1.0 mm`) or
    subtract `keepout_solids()["xt30pb_plug"]` and
    `keepout_solids()["xt30pb_cable"]`!
  - **Mandatory Rule 2C Egress Fillet**: `cutout_robstride_el05(connector_clearance=1.0)`
    carves a sharp-edged rectangular prism. You **MUST** fillet the resulting
    cable window opening edges to at least `WIRE_EXIT_MIN_FILLET_R` (`1.5 mm`) so
    insulation cannot chafe during wrist pitch/roll motion (`fc_cad_critic` Rule 2C).

| Keep-Out ID | Kind | Envelope (mm, canonical frame) | Purpose |
| :--- | :--- | :--- | :--- |
| `xt30pb_plug` | `box` | `[-8.5, -35.0, -39.5]` to `[+8.5, -21.5, -33.2]` | Mated AMASS `XT30(2+2)-F.G.B` plug housing & overmold along `-Y` |
| `xt30pb_cable` | `box` | `[-8.0, -45.0, -39.5]` to `[+8.0, -35.0, -33.2]` | `10 mm` straight power + CAN harness egress before minimum bend radius |
| `rotor_dowel_swept` | `cylinder` | center `(0, 0, 0)`, `R = 15.0`, `H = 3.0` (`+Z`) | Rotating `Ø30.0 mm` rotor face + `3× Ø4.0 × 3.0 mm` dowel pins |

---

## 4. Step-by-Step CAD Integration Recipe (`build123d`)

```python
import build123d as bd
from lib.robstride_el05 import (
    DEFAULT_CLEARANCE_MM,
    FRONT_STATOR_MIN_CLEARANCE_BORE_D,
    RECOMMENDED_CONNECTOR_CLEARANCE_MM,
    ROTOR_DOWEL_MIN_POCKET_DEPTH,
    ROTOR_DOWEL_PINS_XY,
    ROTOR_DOWEL_SLIP_BORE_D,
    ROTOR_MOUNT_BOLT_CLEARANCE_D,
    ROTOR_MOUNT_HOLES_XY,
    ROTOR_MOUNT_MAX_SCREW_PROTRUSION,
    STATOR_MOUNT_BOLT_CLEARANCE_D,
    WIRE_EXIT_MIN_FILLET_R,
    cutout_robstride_el05,
    keepout_solids,
    robstride_el05,
    robstride_el05_stator_mount_holes,
)

# 1. Place the pristine stock actuator (NEVER boolean-cut the COTS solid!)
motor = robstride_el05()

# 2. Carve motor cradle pocket + opt-in -Y XT30PB(2+2) connector corridor:
cradle -= cutout_robstride_el05(
    clearance=DEFAULT_CLEARANCE_MM,
    connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM,
)
# Remember to fillet the cable egress window edges to R >= WIRE_EXIT_MIN_FILLET_R!

# 3. Stationary front-stator plate (Z >= 0.0): bore center >= FRONT_STATOR_MIN_CLEARANCE_BORE_D
#    and drill 8x M3 clearance holes (STATOR_MOUNT_BOLT_CLEARANCE_D) at:
for sx, sy in robstride_el05_stator_mount_holes(rear=False):
    ...

# 4. Driven rotor link / crank (mating at Z = 0.0):
#    - Drill 6x M4 clearance holes (ROTOR_MOUNT_BOLT_CLEARANCE_D) at ROTOR_MOUNT_HOLES_XY
#      (ensure M4 screw tip protrudes <= ROTOR_MOUNT_MAX_SCREW_PROTRUSION past Z = 0.0!)
#    - Bore 3x dowel pockets (ROTOR_DOWEL_SLIP_BORE_D, ROTOR_DOWEL_MIN_POCKET_DEPTH)
#      at ROTOR_DOWEL_PINS_XY to receive the 3x Ø4.0 x 3.0 mm steel dowel pins!
```

---

## 5. Pre-Export Verification Checklist (`fluentcad-py fluentcad_inspect.py`)

- `fluentcad-py fluentcad_inspect.py run lib/robstride_el05.py` — verifies the
  standalone COTS module builds as 1 manifold solid with valid cutouts and keepouts.
- `fluentcad-py fluentcad_inspect.py interference <script.py> <stator_bracket> <motor_label>`
  — assert `0.000 mm^3` clash volume against both stationary brackets and driven
  rotor links (verifies the `3× Ø4.0 mm` dowel pins and `Ø30.0 mm` rotor clear!).
- `fluentcad-py fluentcad_inspect.py tool_clearance <script.py> <fastener> <ox,oy,oz> <dx,dy,dz>`
  — verify unobstructed `2.5 mm` / `3.0 mm` hex-driver line-of-sight to every M3
  stator bolt and M4 rotor bolt.
- Confirm any `-Y` connector pass-through window cut with `connector_clearance > 0`
  is filleted to `R >= WIRE_EXIT_MIN_FILLET_R` (`1.5 mm`, Rule 2C) and has `0.000 mm^3`
  interference against `keepout_solids()["xt30pb_plug"]` and `keepout_solids()["xt30pb_cable"]`.
