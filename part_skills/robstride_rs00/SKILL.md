---
name: fc-part-robstride-rs00
description: >-
  Integration reference, STEP- and datasheet-verified dimensions, stator and rotor M3 mounting patterns, dual +X/-X XT30(2+2) CAN daisy-chain connector keep-outs, and build123d usage guide for the RobStride RS00 (Lingzu RS00 / RobStride 00) 14 Nm 48 V quasi-direct-drive BLDC robotic actuator modeled in lib/robstride_rs00.py and specified in lib/robstride_rs00_spec.json. Read on demand via view_file; not a registered Jetski skill.
---

<!-- not-a-registered-skill -->

# RobStride RS00 (`robstride_rs00` — `lib/robstride_rs00.py`)

`lib/robstride_rs00.py` reconstructs the official **RobStride Dynamics (Beijing Lingzu Shidai Technology Co., Ltd.) RS00** 3D STEP model (`RS00-20261030.stp`) and User Manual 2D engineering drawing (`RS00User Manual260713.pdf` §1.1 / `RS00使用说明书261009.pdf` §1.1) in pure `build123d` algebra mode. Always import the named constants and hole-coordinate helpers rather than hardcoding literals; consult `fc-cad-best-practices` and `part_skills/fasteners/SKILL.md` for general FDM fastener seat sizing.

---

## 1. Overview, Canonical Datum & Verification Status

- **Manufacturer & Part Number**: RobStride Dynamics (灵足时代) `RS00` (`ROBSTRIDE 00`, CAN 2.0 / CAN-FD)
- **Official Reference Sources**:
  - 3D STEP: `RobStride/Product_Information` → `Product Literature/CAN2.0/RS00/RS00-20261030.stp` (`sha256: 161ddbd84d04e7fa2731b0fb9a656e1c3a16cbcaba605d93f8805373cfc2c8c0`)
  - Manuals: `RS00User Manual260713.pdf` (EN v1.0) & `RS00使用说明书261009.pdf` (CN v1.1)
- **Envelope Dimensions**:
  - Stator & driver barrel outer diameter: `ROBSTRIDE_RS00_BODY_OD = STATOR_HOUSING_OD = 57.0 mm` (`R = 28.5 mm`)
  - Stator + integrated FOC driver stack length: `ROBSTRIDE_RS00_STATOR_LENGTH = STATOR_STACK_LENGTH = 51.1 mm` (`51 ± 1 mm` on 2D drawing)
  - Output rotor flange diameter & protrusion: `ROTOR_FLANGE_OD = 35.0 mm`, standing `ROTOR_PROTRUSION_H = 1.0 mm` proud of the front stator face
  - Overall axial envelope: `ROBSTRIDE_RS00_TOTAL_LENGTH = TOTAL_LENGTH = 52.1 mm` (`Z ∈ [-51.1, +1.0] mm`)
- **Mass**: `ROBSTRIDE_RS00_MASS_G = MASS_G = 310.0 g` (`±3.0 g`)
- **Coordinate Origin & Datum Convention**:
  - **Origin `(0, 0, 0)`**: Center of the **front stator mounting flange datum plane** (`STATOR_FRONT_FACE_Z = 0.0 mm`) on the output rotation axis (`Axis.Z`).
  - **`+Z` Axis**: Points **outward along the output rotation axis** into the driven link. The rotating `Ø35.0 mm` output flange face sits at `ROTOR_FACE_Z = +1.0 mm`, while the stationary `Ø57.0 mm` stator + FOC driver barrel extends along `-Z` down to `STATOR_REAR_FACE_Z = -51.1 mm`.
  - **`+X` / `-X` Axes**: Aligned with front stator `M3` mounting holes #1 (`0°`) and #4 (`180°`), and with the **two diametrically-opposed radial `AMASS XT30PB(2+2)-M.G.B` power + CAN daisy-chain receptacles** recessed on the `+X` and `-X` sides near the rear cap (`Z ∈ [-48.2, -40.5] mm`).
- **Verification Audit**:
  - **STEP + Datasheet Verified**: All housing diameters/tapers, axial Z datums (`-51.1, 0.0, +1.0 mm`), all 16 `M3` hole BCDs/angles/depths, all 5 `Ø3.0 mm` locating dowel bores, the `Ø9.5 × 3.5 mm` center pilot bore, and both `XT30PB(2+2)-M.G.B` connector shroud/mouth coordinates.
  - **Marked `# UNVERIFIED — approximate` in `lib/robstride_rs00.py`**: External mating harness overmold protrusion past the `Ø57 mm` barrel (`PLUG_PROTRUSION_PAST_HOUSING_MM = 8.0 mm`), straight wire exit run before bending (`CABLE_STRAIGHT_RUN_MM = 12.0 mm`), dynamic cable bend radius (`MIN_DYNAMIC_CABLE_BEND_RADIUS_MM = 15.0 mm`), and axial center of mass (`APPROX_COM_XYZ_MM = (0.0, 0.0, -24.5) mm`).

---

## 2. Stator & Output Rotor Mounting Interfaces (`M3`)

> [!IMPORTANT]
> **As-Modeled Tap Bore vs. Bracket Clearance Hole**: `STATOR_FRONT_HOLE_D`, `STATOR_REAR_HOLE_D`, and `ROTOR_MOUNT_HOLE_D` (`2.5 mm`) are the internal `M3×0.5` tap-drill bores inside the aluminum actuator. Printed brackets and driven links MUST drill **`STATOR_MOUNT_BOLT_CLEARANCE_D` / `ROTOR_MOUNT_BOLT_CLEARANCE_D` (`3.4 mm`)** clearance holes and provide `≥ Ø8.0 mm` unobstructed axial hex-driver access (`2.5 mm` hex key for `M3` SHCS).

| Interface | Datum `Z` (mm) | BCD (mm) | Holes & Angular Positions | Max Thread Engagement | Helper / Constant |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Stator Front (Primary)** | `STATOR_FRONT_FACE_Z` (`0.0`) | `STATOR_FRONT_MOUNT_BCD` (`50.0`) | `6 × M3` at `0°, 60°, 120°, 180°, 240°, 300°` | `5.0 mm` (`STATOR_FRONT_MAX_ENGAGEMENT_MM`) | `robstride_rs00_stator_mount_holes("front")` |
| **Stator Front Dowels** | `0.0` | `STATOR_FRONT_DOWEL_BCD` (`50.0`) | `2 × Ø3.0 (+0.04/+0.02)` at `-15°` and `+165°` | `5.0 mm` blind (`STATOR_FRONT_DOWEL_DEPTH`) | `robstride_rs00_stator_dowel_holes()` |
| **Stator Rear Cap** | `STATOR_REAR_FACE_Z` (`-51.1`) | `STATOR_REAR_MOUNT_BCD` (`38.0`) | `4 × M3` at `45°, 135°, 225°, 315°` | `4.0 mm` (`STATOR_REAR_MAX_ENGAGEMENT_MM`; `3.9 mm` STEP bore) | `robstride_rs00_stator_mount_holes("rear")` |
| **Output Rotor Flange** | `ROTOR_FACE_Z` (`+1.0`) | `ROTOR_MOUNT_BCD` (`27.0`) | `6 × M3` blind at `30°, 90°, 150°, 210°, 270°, 330°` | `5.0 mm` (`ROTOR_MOUNT_MAX_ENGAGEMENT_MM`) | `robstride_rs00_rotor_mount_holes()` |
| **Rotor Pilot & Dowels** | `+1.0` | `ROTOR_DOWEL_BCD` (`24.46`) | Center bore `ROTOR_PILOT_BORE_D` (`Ø9.5 × 3.5 mm`) + `3 × Ø3.0 × 3.8 mm` dowels at `0°, 120°, 240°` | Non-threaded locating features | `ROTOR_PILOT_BORE_D`, `robstride_rs00_rotor_dowel_holes()` |

- **Mandatory Front Stator Center Clearance Bore**: Because the rotating `Ø35.0 mm` output rotor flange spans `Z = -1.5 mm` to `+1.0 mm` (`rotor_flange_swept` keep-out), any stationary plate mounted against `STATOR_FRONT_FACE_Z = 0.0 mm` MUST have a concentric center bore of at least **`STATOR_ROTOR_CLEARANCE_BORE_D` (`37.0 mm`)** so the rotor spins freely without rubbing.
- **Screw Length Rule (Manual §1.1 Warning)**: Select `M3` socket head cap screws (`lib.fasteners`) so screw penetration into the actuator stays within **`3.5–5.0 mm`** on the front stator and output rotor, and **`3.0–3.8 mm`** on the rear driver cap. Over-long screws bottom out and damage internal windings or the FOC PCB.
- **Factory Perimeter Screws (Do Not Use)**: The `10 × Ø4.3 mm` recessed bores on `Ø53.0 mm` front BCD and `4 × Ø4.8 mm` recessed bores on `Ø51.0 mm` rear BCD hold factory housing assembly screws and are NOT user mounting holes.

---

## 3. Dual Daisy-Chain Connectors, Keep-Outs & Cable Egress (Rule 2C)

- **Connector Type**: `2 × AMASS XT30PB(2+2)-M.G.B` recessed side receptacles (mating harness plug: `AMASS XT30(2+2)-F.G.B`), carrying `VBAT+` (`24–60 V`, `48 V` nominal), `GND`, `CAN-L`, and `CAN-H` (`1 Mbps` CAN 2.0 / CAN-FD).
- **Radial Exit Faces (`+X` and `-X`)**:
  - `power_can_port_pos_x`: Recessed in the **`+X` side window** (`Z ∈ [-48.2, -40.5] mm`, shroud mouth at `POS_X_CONN_MOUTH_X = +27.103 mm`, unplugging stroke toward `+X`).
  - `power_can_port_neg_x`: Recessed in the **`-X` side window** (`Z ∈ [-48.2, -40.5] mm`, shroud mouth at `NEG_X_CONN_MOUTH_X = -27.201 mm`, unplugging stroke toward `-X`).
- **Explicit Clearances & `cutout_robstride_rs00()`**:
  - `cutout_robstride_rs00(clearance=0.3, connector_clearance=0.0)` defaults to `connector_clearance=0.0` (body + proud rotor envelope only).
  - Whenever a pedestal, collar, or shroud encloses `Z ∈ [-49, -40] mm`, designers MUST pass **`connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM` (`1.5 mm`)** explicitly to carve radial plug insertion and cable bend corridors along both `+X` and `-X` (or leave the rear `15 mm` of the aluminum housing open for convective cooling + direct plug access).
  - **Mandatory Rule 2C Egress Fillet**: Because `cutout_robstride_rs00(connector_clearance > 0)` subtracts rectangular prism corridors, the consuming design MUST fillet every resulting cable pass-through opening edge to **`R >= WIRE_EXIT_MIN_FILLET_R` (`1.5 mm`)** to prevent harness chafing and pass `fc_cad_critic` Rule 2C.

<!-- BEGIN AUTO-GENERATED KEEPOUTS -->

### Synced Keep-Out Volumes (`keepout_solids()`)

| ID | Kind | Geometry (mm, CAD Z-up) | Reason |
| :--- | :--- | :--- | :--- |
| `power_can_pos_x_plug` | `box` | `[20.1, -7.2, -48.3]` to `[36.5, 8.3, -41.3]` | Mated `XT30(2+2)-F` plug protruding `+8.0 mm` radially on `+X` |
| `power_can_pos_x_cable` | `box` | `[36.5, -5.5, -48.0]` to `[48.5, 6.5, -41.6]` | `12.0 mm` straight wire bundle exit along `+X` before bend |
| `power_can_neg_x_plug` | `box` | `[-36.6, -8.3, -48.3]` to `[-20.2, 7.2, -41.3]` | Mated `XT30(2+2)-F` daisy-chain plug protruding radially on `-X` |
| `power_can_neg_x_cable` | `box` | `[-48.6, -6.5, -48.0]` to `[-36.6, 5.5, -41.6]` | `12.0 mm` straight wire bundle exit along `-X` before bend |
| `rotor_flange_swept` | `cylinder` | center `(0.0, 0.0, -1.5)`, `R=17.5`, `H=2.5` | Rotating `Ø35.0 mm` output flange (`Z = -1.5..+1.0 mm`); front plate must bore `>= Ø37.0 mm` |

<!-- END AUTO-GENERATED KEEPOUTS -->

---

## 4. Step-by-Step `build123d` Integration Recipe

```python
import build123d as bd
from lib.robstride_rs00 import (
    RECOMMENDED_CONNECTOR_CLEARANCE_MM,
    ROTOR_FACE_Z,
    ROTOR_MOUNT_BOLT_CLEARANCE_D,
    ROTOR_PILOT_BORE_D,
    STATOR_FRONT_FACE_Z,
    STATOR_MOUNT_BOLT_CLEARANCE_D,
    STATOR_ROTOR_CLEARANCE_BORE_D,
    WIRE_EXIT_MIN_FILLET_R,
    cutout_robstride_rs00,
    keepout_solids,
    robstride_rs00,
    robstride_rs00_rotor_mount_holes,
    robstride_rs00_stator_mount_holes,
)

# 1. Visual / collision COTS solid at canonical datum (stator front face at Z = 0.0):
actuator = robstride_rs00()

# 2. Stationary base plate bolted to front stator face (6.0 mm thick, Z = -6.0..0.0 mm):
stator_plate = bd.Pos(0.0, 0.0, STATOR_FRONT_FACE_Z - 3.0) * bd.Cylinder(36.0, 6.0)
stator_plate -= cutout_robstride_rs00(
    clearance=0.3,
    connector_clearance=RECOMMENDED_CONNECTOR_CLEARANCE_MM,
)
# Ensure >= Ø37.0 mm center clearance bore around the rotating Ø35.0 mm rotor flange:
stator_plate -= bd.Pos(0.0, 0.0, STATOR_FRONT_FACE_Z - 3.0) * bd.Cylinder(
    STATOR_ROTOR_CLEARANCE_BORE_D / 2.0, 8.0
)
for hx, hy, hz in robstride_rs00_stator_mount_holes("front"):
    stator_plate -= bd.Pos(hx, hy, hz - 3.0) * bd.Cylinder(
        STATOR_MOUNT_BOLT_CLEARANCE_D / 2.0, 8.0
    )

# 3. Driven turret hub bolted to output rotor face (Z = +1.0..+7.0 mm, with Ø9.3 mm concentric pilot boss):
turret_hub = bd.Pos(0.0, 0.0, ROTOR_FACE_Z + 3.0) * bd.Cylinder(22.0, 6.0)
turret_hub += bd.Pos(0.0, 0.0, ROTOR_FACE_Z - 1.25) * bd.Cylinder(
    (ROTOR_PILOT_BORE_D - 0.2) / 2.0, 2.5
)
for rx, ry, rz in robstride_rs00_rotor_mount_holes():
    turret_hub -= bd.Pos(rx, ry, rz + 3.0) * bd.Cylinder(
        ROTOR_MOUNT_BOLT_CLEARANCE_D / 2.0, 8.0
    )
# Fillet any cable egress window edges to >= WIRE_EXIT_MIN_FILLET_R (1.5 mm).
```

---

## 5. Electrical, Thermal & MuJoCo Summary

- **Electrical & Dynamic Specs**: `48 V` nominal (`24–60 V` range), `10:1` planetary gear ratio, `5.0 N·m` rated torque (`@ 100 rpm` with `90 × 85 mm` aluminum heatsink; `3.6 N·m` continuous stall without heatsink), `14.0 N·m` peak torque, `315 rpm` (`33 rad/s`) no-load speed, `Kt = 1.48 N·m/Arms`, `4.7 Apk` rated / `15.5 Apk` peak phase current, dual `14-bit` magnetic encoders.
- **Thermal & PETG Mounting Note**: Leave the `Ø57 mm` anodized aluminum barrel exposed to ambient air (open cradle / ventilated ribs) when mounting in 3D-printed `PETG` (`Tg ≈ 80°C`).
- **MuJoCo Actuator Defaults**: `position` actuator with `kp = 120`, `damping = 2.0`, `forcerange = [-14.0, 14.0]`.

---

## 6. Pre-Export Verification Checklist (`fluentcad-py fluentcad_inspect.py`)

- `fluentcad-py fluentcad_inspect.py run lib/robstride_rs00.py` — confirms clean build, watertight solid, and bounding-box assertions.
- `fluentcad-py fluentcad_inspect.py interference <assembly.py> <stator_bracket> robstride_rs00` — assert `0.000 mm^3` clash volume (use `interference`, not `clearance`, for overlap checks).
- Check `interference` between `<stator_bracket>` and `keepout_solids()["rotor_flange_swept"]`, `power_can_pos_x_plug`, `power_can_pos_x_cable`, `power_can_neg_x_plug`, and `power_can_neg_x_cable` (`0.000 mm^3`).
- `fluentcad-py fluentcad_inspect.py tool_clearance <assembly.py> <m3_bolt> <ox,oy,oz> <dx,dy,dz>` — verify unobstructed `2.5 mm` hex driver access (`>= Ø8.0 mm` head clearance bore) on all stator and rotor `M3` screws.
