---
name: fc-part-robstride-rs10p
description: >-
  Integration reference, STEP- and manual-verified dimensions, stator and rotor mounting interfaces, dual opposing AMASS XT30PB(2+2) daisy-chain connector clearances, and build123d usage guide for the RobStride RS10P (RobStride 10P / Lingzu RS10P) 48 V 42 Nm QDD BLDC robotic actuator modeled in lib/robstride_rs10p.py and specified in lib/robstride_rs10p_spec.json. Read on demand via view_file; not a registered Jetski skill.
---

<!-- not-a-registered-skill -->

# Part Skill: `robstride_rs10p` (`lib/robstride_rs10p.py`)

## 1. Overview & Verified Specifications

- **Manufacturer & Part Number**: RobStride Dynamics (Beijing Lingzu Times Technology Co., Ltd.) `RS10P` (`RobStride 10P` / `RS-10P`)
- **Authoritative Sources**:
  - Official 3D STEP model: `RobStride/Product_Information` — `Product Literature/CAN2.0/10P/RS10P-20261030.stp` (`sha256: 75ac28cb069353c85131fdd35877bf54b134c3cf8e5d4389cad010ed3c26426b`)
  - Official User Manuals & 2D Outline Drawing: `RS10P使用说明书261016.pdf` (v1.1, §1.1–§2.3) & `RS10PUser Manual260907.pdf` (`https://www.robstride.com/`)
  - 8-Gate STEP Fidelity Verification (`cots_glb_exporter.py verify`): **PASS (8/8 gates)** — `G1_containment = 98.79%`, `G2_no_bloat = 94.32%`, **`G3_iou = 97.36%`**, `G4_holes < 0.0007 mm`, `G5_spec_brep = 23/23 bores`, `G6_openings = 6.00 mm` on both ports.
- **Envelope Dimensions**:
  - Maximum stator housing diameter: `STATOR_HOUSING_OD` (`Ø57.0 ± 0.15 mm`)
  - Stator housing axial length: `HOUSING_LENGTH` (`59.1 ± 0.2 mm`, from `STATOR_FRONT_FACE_Z = 0.0` to `STATOR_REAR_FACE_Z = -59.1 mm`)
  - Output rotor flange protrusion: `ROTOR_PROTRUSION_H` (`+1.5 mm` proud of `Z = 0.0` to `ROTOR_FACE_Z = +1.5 mm`)
  - Total overall axial span: `TOTAL_LENGTH` (`60.6 mm`, `Z ∈ [-59.1, +1.5] mm`)
- **Mass & Dynamic Ratings**:
  - Mass: `MASS_G` (`460.0 ± 3.0 g`, `MASS_KG = 0.460 kg`)
  - Voltage: `RATED_VOLTAGE_V` (`48.0 V DC`; operating range `OPERATING_VOLTAGE_MIN_V`..`OPERATING_VOLTAGE_MAX_V` = `15–60 V DC`)
  - Reduction: `GEAR_RATIO` (`25:1` machined-steel planetary gearset)
  - Torque: `RATED_TORQUE_NM` (`14.0 N·m`), `STALL_RATED_TORQUE_NM` (`9.5 N·m`), `PEAK_TORQUE_NM` (`42.0 N·m`), `TORQUE_CONSTANT_NM_PER_ARMS` (`3.73 N·m/Arms`)
  - Speed & Encoders: `NO_LOAD_SPEED_RPM` (`125.0 rpm ± 10%`), dual `ENCODER_RESOLUTION_BITS` (`14-bit`) absolute magnetic encoders, 1 Mbps CAN 2.0 / CAN-FD (`MIT`, `CANopen`, and private protocols)
- **Coordinate Origin & Datum Convention**:
  - **Origin `(0, 0, 0)`**: Center of the stationary **front stator mounting flange datum plane** (`STATOR_FRONT_FACE_Z = 0.0 mm`) on rotation axis `Axis.Z`.
  - **`+Z` axis**: Points outward along the output rotation axis into the driven load (`ROTOR_FACE_Z = +1.5 mm`; stator housing extends along `-Z` to `STATOR_REAR_FACE_Z = -59.1 mm`).
  - **`-Y` and `+Y` axes**: Aligned with the **two opposing radial `AMASS XT30PB(2+2)-M.G.B` power + CAN receptacles** (`WIRE_EXIT_DIRECTION = (0.0, -1.0, 0.0)` and `DAISY_CHAIN_EXIT_DIRECTION = (0.0, +1.0, 0.0)`).
  - **`+X` axis**: Symmetric across the 6-bolt stator and rotor `M4` circles; passes through front stator dowel #1 `(25.5, 0.0)` and rotor dowel #1 `(13.65, 0.0)` at `0°`.
- **Verification Scope**:
  - All housing radii/tapers, axial Z levels, mounting BCDs, hole coordinates, tap-drill diameters, thread depths, dowel bores, pilot bore, and onboard `XT30PB(2+2)-M.G.B` shroud/cavity/pin coordinates are **100% verified from the official RobStride STEP B-Rep and §1.1 2D drawing**.
  - Only `XT30_PLUG_PROTRUSION_MM`, `CABLE_STRAIGHT_RUN_MM` (mated female cable overmold + 10 mm straight exit allowance), and `CENTER_OF_MASS_MM` (estimated from uniform B-Rep centroid) carry `# UNVERIFIED — approximate` in `lib/robstride_rs10p.py`.

---

## 2. Salient Mechanical Features & Mounting Interfaces

> **CRITICAL — Tap-Drill Bore vs. Bracket Clearance Hole**:
> `STATOR_FRONT_HOLE_D` (`3.3 mm`), `ROTOR_MOUNT_HOLE_D` (`3.3 mm`), and `STATOR_REAR_HOLE_D` (`2.5 mm`) are the **internal tap-drill bores** inside the metal actuator. Printed brackets and driven links MUST drill **bolt clearance holes** (`STATOR_MOUNT_BOLT_CLEARANCE_D` / `ROTOR_MOUNT_BOLT_CLEARANCE_D` for `M4`, or `STATOR_REAR_BOLT_CLEARANCE_D` for `M3`; see `fc-cad-best-practices` and `part_skills/fasteners/SKILL.md`), never `3.3 mm` or `2.5 mm`!
>
> **CRITICAL — Thread Depth Ceiling (Manual §1.1 Warning)**:
> *"When fixing, the screw depth should not exceed the depth of the casing thread."* Always verify `L_screw - t_flange` stays strictly below the rated casing thread depth!

### A. Primary Stator Front Flange (`Z = STATOR_FRONT_FACE_Z = 0.0 mm`)
- **Bolt Pattern**: `STATOR_MOUNT_HOLE_COUNT` (`6`) × `STATOR_MOUNT_BOLT` (`M4x0.7`) tapped holes on `STATOR_MOUNT_BCD` (`Ø51.0 ± 0.1 mm`) at `STATOR_FRONT_ANGLES_DEG` (`30°, 90°, 150°, 210°, 270°, 330°` — helper `robstride_rs10p_stator_mount_holes("front")` / `STATOR_MOUNT_HOLES_XY`).
- **Thread Depth**: `STATOR_FRONT_MIN_THREAD_DEPTH` (`4.5 mm` rated thread depth on §1.1 drawing; `STATOR_FRONT_STEP_BORE_DEPTH` = `5.5 mm` in STEP). Size `M4` SHCS length so thread engagement past the bracket face is **`3.8–4.4 mm`** (e.g. `5.8 mm` flange thickness with `M4x10`, or `7.8 mm` flange thickness with `M4x12`).
- **Precision Dowel Bores**: `STATOR_DOWEL_HOLE_COUNT` (`3`) × `STATOR_DOWEL_HOLE_D` (`Ø3.0 +0.03/+0.01 mm`, depth `STATOR_DOWEL_HOLE_DEPTH` = `5.0 mm`) on `STATOR_DOWEL_BCD` (`Ø51.0 mm`) at `STATOR_DOWEL_ANGLES_DEG` (`0°, 120°, 240°` — helper `robstride_rs10p_stator_dowel_holes()`).
- **Mandatory Central Rotor Clearance Bore**: Any front stator mounting plate sitting on `Z = 0.0 mm` MUST bore a central clearance opening **`>= ROTOR_CUTOUT_MIN_OD` (`Ø36.0 mm`, recommended `RECOMMENDED_STATOR_PLATE_BORE_D = Ø38.0 mm` to `STATOR_FRONT_ID = Ø42.16 mm`)** so the rotating `Ø35.0 mm` output rotor flange (`Z = 0.0` to `+1.5 mm`) spins freely without rubbing!
- **Do Not Confuse Perimeter Factory Screws**: The 12 scalloped `Ø4.3 mm` counterbores on `FACTORY_FRONT_SCALLOP_BCD` (`Ø53.0 mm` at `15°, 45°, ..., 345°`) retain the factory planetary ring gear and are NOT user mounting holes.

### B. Output Rotor Flange (`Z = ROTOR_FACE_Z = +1.5 mm`)
- **Flange & Concentric Pilot Bore**: `ROTOR_FLANGE_OD` (`Ø35.0 mm`, beveled to `ROTOR_TOP_FACE_OD = Ø34.3 mm` at `Z = +1.5 mm`) with a central concentric pilot bore `ROTOR_PILOT_BORE_D` (`Ø18.0 mm`) × `ROTOR_PILOT_BORE_DEPTH` (`5.0 mm` deep, floor at `Z = -3.5 mm`). Register a printed pilot boss (`Ø17.8 mm` × `2.5–4.0 mm` tall for FDM slip fit) into this bore to carry radial shear loads concentrically.
- **Bolt Pattern**: `ROTOR_MOUNT_HOLE_COUNT` (`6`) × `ROTOR_MOUNT_BOLT` (`M4x0.7`) tapped holes on `ROTOR_MOUNT_BCD` (`Ø27.0 ± 0.05 mm`) at `ROTOR_MOUNT_ANGLES_DEG` (`30°, 90°, 150°, 210°, 270°, 330°` — helper `robstride_rs10p_rotor_mount_holes()` / `ROTOR_MOUNT_HOLES_XY`).
- **Thread Depth**: `ROTOR_MOUNT_MIN_THREAD_DEPTH` (`5.0 mm` rated full thread depth on §1.1 drawing). Size `M4` SHCS length so protrusion past the driven hub face is **`4.0–4.8 mm`** (e.g. `5.5 mm` hub flange thickness with `M4x10`, or `7.5 mm` with `M4x12`).
- **Precision Dowel Bores (Watch the `27.3 mm` BCD!)**: `ROTOR_DOWEL_HOLE_COUNT` (`3`) × `ROTOR_DOWEL_HOLE_D` (`Ø3.0 +0.03/+0.01 mm`, depth `ROTOR_DOWEL_HOLE_DEPTH` = `3.5 mm`) at `ROTOR_DOWEL_ANGLES_DEG` (`0°, 120°, 240°` — helper `robstride_rs10p_rotor_dowel_holes()`). **Gotcha**: In the official STEP B-Rep, these 3 dowel holes sit on **`ROTOR_DOWEL_BCD` (`Ø27.3 mm`, `R = 13.65 mm`)**, `0.15 mm` radially outside the `Ø27.0 mm` M4 bolt circle! Always import `ROTOR_DOWEL_HOLES_XY` rather than assuming `R = 13.50 mm`.

### C. Auxiliary Stator Rear End-Cap (`Z = STATOR_REAR_FACE_Z = -59.1 mm`)
- **Bolt Pattern**: `STATOR_REAR_HOLE_COUNT` (`4`) × `STATOR_REAR_MOUNT_BOLT` (`M3x0.5`) tapped holes on `STATOR_REAR_MOUNT_BCD` (`Ø38.0 ± 0.1 mm`) at `STATOR_REAR_ANGLES_DEG` (`45°, 135°, 225°, 315°` — helper `robstride_rs10p_stator_mount_holes("rear")` / `STATOR_REAR_HOLES_XY`).
- **Thread Depth & Role**: `STATOR_REAR_MIN_THREAD_DEPTH` (`4.0 mm` rated thread depth on §1.1 drawing; `STATOR_REAR_STEP_BORE_DEPTH` = `7.1 mm` in STEP). Ideal for bolting a coaxial stationary rear bearing stub shaft (e.g. a `Ø30.0 mm` journal supporting an off-side `bearing_6806_2rs` in a double-shear clevis) or a rear stabilizer cap; may also be left completely open to air for convective cooling without failing `fastener.mount_utilization`.

---

## 3. Connectors, Daisy-Chain Wire Egress & Explicit Clearances

- **Connector Type (Manual §2.2 & §2.3)**: **TWO opposing recessed radial `AMASS XT30PB(2+2)-M.G.B` board receptacles** (`VBAT+`, `GND`, `CAN-L`, `CAN-H`), mating with **`AMASS XT30(2+2)-F.G.B`** female harness plugs:
  1. **Primary Port (`xt30_neg_y`)**: Exits radially along **`-Y`** (`WIRE_EXIT_DIRECTION = (0.0, -1.0, 0.0)`), mouth at `Y = PORT_NEG_Y_MOUTH_Y` (`-27.103 mm`), centered axially at `CONN_CENTER_Z` (`-52.793 mm`, window `Z ∈ [-55.393, -50.193] mm`).
  2. **Daisy-Chain Port (`xt30_pos_y`)**: Exits radially **`180°` opposite along `+Y`** (`DAISY_CHAIN_EXIT_DIRECTION = (0.0, +1.0, 0.0)`), mouth at `Y = PORT_POS_Y_MOUTH_Y` (`+27.201 mm`), centered at `CONN_CENTER_Z` (`-52.793 mm`).
- **Explicit Clearances**:
  - Radial housing pocket clearance: `DEFAULT_CLEARANCE` (`+0.3 mm` per side).
  - **Opt-In Connector & Daisy-Chain Corridor**: `cutout_robstride_rs10p()` defaults to `connector_clearance=0.0` (body-only envelope). Designers enclosing the rear driver ring (`Z ∈ [-57, -49] mm`) MUST pass `connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM` (`1.0 mm`) explicitly (`daisy_chain=True` by default carves **both** `-Y` and `+Y` plug + `10 mm` straight bend-radius corridors out to `|Y| ≈ 47.1 mm`).
  - **Mandatory Rule 2C Egress Fillet**: Because `cutout_robstride_rs10p(..., connector_clearance=1.0)` emits raw rectangular prisms for the `-Y` and `+Y` corridors, the consuming bracket MUST fillet the resulting cable exit portal edges to **`R >= WIRE_EXIT_MIN_FILLET_R` (`1.5 mm`)** or `fc_cad_critic` Rule 2C will fail the design.

<!-- BEGIN AUTO-GENERATED KEEPOUTS -->

### Synced Keep-Out Volumes (`keepout_solids()`)

| ID | Kind | Geometry (`mm`, canonical frame) | Reason |
| :--- | :--- | :--- | :--- |
| `rotor_swept` | `cylinder` | center `(0.0, 0.0, -1.5)`, `R=17.5`, `H=3.0` | Rotating `Ø35.0 mm` output rotor flange (`Z = -1.5..+1.5 mm`); stator plates on `Z = 0.0` must bore `>= Ø36.0 mm` (`Ø38.0 mm` recommended) |
| `xt30_neg_y_plug` | `box` | `[-8.0, -36.5, -56.0]` to `[8.5, -26.5, -49.5]` | Mated AMASS `XT30(2+2)-F.G.B` plug body & radial unplugging stroke exiting `-Y` |
| `xt30_neg_y_cable` | `box` | `[-8.0, -46.5, -56.0]` to `[8.5, -36.5, -49.5]` | `10 mm` straight 48 V + CAN cable egress before bend radius along `-Y` |
| `xt30_pos_y_plug` | `box` | `[-8.5, 26.5, -56.0]` to `[8.0, 36.5, -49.5]` | Mated AMASS `XT30(2+2)-F.G.B` daisy-chain plug body & radial unplugging stroke exiting `+Y` |
| `xt30_pos_y_cable` | `box` | `[-8.5, 36.5, -56.0]` to `[8.0, 46.5, -49.5]` | `10 mm` straight daisy-chain 48 V + CAN cable egress before bend radius along `+Y` |

<!-- END AUTO-GENERATED KEEPOUTS -->

---

## 4. Step-by-Step CAD Integration Recipe (`build123d`)

Import the exported constants and helpers from module `lib/robstride_rs10p.py`:
- **Solid & Cutouts**: `robstride_rs10p()`, `cutout_robstride_rs10p(clearance=DEFAULT_CLEARANCE, connector_clearance=0.0, daisy_chain=True)`, `keepout_solids()`
- **Coordinate Helpers**: `robstride_rs10p_stator_mount_holes("front")`, `robstride_rs10p_stator_mount_holes("rear")`, `robstride_rs10p_rotor_mount_holes()`, `robstride_rs10p_stator_dowel_holes()`, `robstride_rs10p_rotor_dowel_holes()`
- **Key Constants**: `STATOR_FRONT_FACE_Z`, `ROTOR_FACE_Z`, `STATOR_REAR_FACE_Z`, `STATOR_HOUSING_OD`, `RECOMMENDED_STATOR_PLATE_BORE_D`, `STATOR_MOUNT_BOLT_CLEARANCE_D`, `ROTOR_PILOT_BORE_D`, `ROTOR_MOUNT_BOLT_CLEARANCE_D`, `DEFAULT_CLEARANCE`, `RECOMMENDED_CONNECTOR_CLEARANCE_MM`, `WIRE_EXIT_MIN_FILLET_R`

```python
import build123d as bd
# In project scripts, import the symbols above from module `robstride_rs10p` in `lib/`:

# 1. Place the pristine visual/physical actuator solid (NEVER boolean-modify it)
actuator = robstride_rs10p()

# 2. Front stator mounting plate sitting on Z = STATOR_FRONT_FACE_Z (0.0 mm):
#    - Thickness t_stator = 5.8 mm so M4x10 SHCS threads 4.2 mm into casing (<= 4.5 mm limit!)
#    - Central bore >= RECOMMENDED_STATOR_PLATE_BORE_D (38.0 mm) clears Ø35.0 mm rotating rotor
t_stator = 5.8
stator_plate = bd.Pos(0.0, 0.0, STATOR_FRONT_FACE_Z) * (
    bd.Cylinder(
        (STATOR_HOUSING_OD + 8.0) / 2.0,
        t_stator,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    - bd.Cylinder(
        RECOMMENDED_STATOR_PLATE_BORE_D / 2.0,
        t_stator + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.CENTER),
    )
)
for hx, hy, hz in robstride_rs10p_stator_mount_holes("front"):
    stator_plate -= bd.Pos(hx, hy, hz) * bd.Cylinder(
        STATOR_MOUNT_BOLT_CLEARANCE_D / 2.0,
        t_stator + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )

# 3. Driven output rotor hub mating to Z = ROTOR_FACE_Z (+1.5 mm):
#    - Concentric Ø17.8 x 3.0 mm pilot boss registers into ROTOR_PILOT_BORE_D (Ø18.0 x 5.0 mm)
#    - Hub OD <= Ø34.0 mm below Z = +2.0 mm so it clears the Z = 0.0 stator flange!
#    - Thickness t_hub = 5.5 mm so M4x10 SHCS threads 4.5 mm into rotor (<= 5.0 mm limit!)
t_hub = 5.5
pilot_boss_d = ROTOR_PILOT_BORE_D - 0.2
rotor_hub = bd.Pos(0.0, 0.0, ROTOR_FACE_Z) * bd.Cylinder(
    17.0,
    t_hub,
    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
) + bd.Pos(0.0, 0.0, ROTOR_FACE_Z - 3.0) * bd.Cylinder(
    pilot_boss_d / 2.0,
    3.0,
    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
)
for rx, ry, rz in robstride_rs10p_rotor_mount_holes():
    rotor_hub -= bd.Pos(rx, ry, rz) * bd.Cylinder(
        ROTOR_MOUNT_BOLT_CLEARANCE_D / 2.0,
        t_hub + 4.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )

# 4. If a cradle encloses the stator housing / rear driver ring:
#    Pass connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM (1.0 mm) with daisy_chain=True
#    to carve BOTH -Y and +Y XT30(2+2) plug + cable egress corridors, then fillet portal edges
#    to R >= WIRE_EXIT_MIN_FILLET_R (1.5 mm) per Rule 2C!
cradle_cutout = cutout_robstride_rs10p(
    clearance=DEFAULT_CLEARANCE,
    connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM,
    daisy_chain=True,
)
```

---

## 5. Pre-Export Verification Checklist (`fluentcad-py fluentcad_inspect.py`)

- `fluentcad-py fluentcad_inspect.py run lib/robstride_rs10p.py` — confirms the module imports and builds 1 watertight solid and valid cutouts in the sandbox.
- `fluentcad-py fluentcad_inspect.py interference <script.py> <stator_bracket> <rs10p_part>` — reports clash **volume**; assert `0.000 mm^3` (use `interference`, NOT `clearance`, to assert zero overlap).
- `fluentcad-py fluentcad_inspect.py interference <script.py> <driven_link> <rs10p_part>` — assert `0.000 mm^3` across full joint ROM, verifying the driven link clears the `Z = 0.0 mm` stator face (`+1.5 mm` step; step out past `Ø35.0 mm` only above `Z >= +2.0 mm`!).
- `fluentcad-py fluentcad_inspect.py tool_clearance <script.py> <fastener> <ox,oy,oz> <dx,dy,dz>` — verify unobstructed `3.0 mm` hex key access (`>= Ø8.5 mm` shaft/head access bore for M4 SHCS) on all 6 stator M4 bolts and all 6 rotor M4 bolts.
- Verify neither the `-Y` nor `+Y` `keepout_solids()` (`xt30_neg_y_plug`, `xt30_neg_y_cable`, `xt30_pos_y_plug`, `xt30_pos_y_cable`) clashes with surrounding brackets, and any cable egress window carries a fillet of `R >= WIRE_EXIT_MIN_FILLET_R` (`1.5 mm`).
