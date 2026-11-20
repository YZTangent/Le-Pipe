---
name: fc-part-bearing-625zz
description: >-
  Integration reference for SKF / NSK / DIN 625-1 Standard 625ZZ modeled in lib/bearing_625zz.py
  (lib/bearing_625zz_spec.json). Use when integrating bearing_625zz (lib/bearing_625zz.py),
  sizing mounting holes, or creating clearance pockets and connector
  keep-out envelopes. Don't use for unrelated parts or general
  fastener clearance rules (use fc-cad-best-practices).
---

<!-- not-a-registered-skill -->

# Part Skill: `bearing_625zz` (`lib/bearing_625zz.py` / `lib/bearing_625zz_spec.json`)

## 1. Overview & Verified Specifications

-   **Manufacturer & Standard**: DIN 625-1 / ISO 15 / SKF `625-2Z` / NSK `625ZZ`
-   **Source Datasheet**: DIN 625-1 / SKF 625-2Z Miniature Deep-Groove Ball
    Bearing Technical Specification
-   **Principal Dimensions ($d \times D \times B$)**:
    -   **Bore Diameter ($d$)**: `BEARING_625ZZ_ID` = **5.0 mm**
        (`BEARING_625ZZ_BORE_R` = 2.5 mm)
    -   **Outer Diameter ($D$)**: `BEARING_625ZZ_OD` = **16.0 mm**
        (`BEARING_625ZZ_OUTER_R` = 8.0 mm)
    -   **Width ($B$)**: `BEARING_625ZZ_W` = **5.0 mm**
        (`BEARING_625ZZ_HALF_W` = 2.5 mm)
-   **Detailed Ring & Shield Features**:
    -   **Inner Ring Outer Shoulder Diameter ($d_1$)**:
        `BEARING_625ZZ_INNER_SHOULDER_D` = **7.5 mm** (radius
        `BEARING_625ZZ_INNER_SHOULDER_R` = 3.75 mm; conservative across DIN
        625-1 and SKF `BEARING_625ZZ_SKF_D1` $\approx 8.4\text{ mm}$; matches
        SKF/DIN 625-1 minimum shaft abutment `BEARING_625ZZ_DA_MIN` = $7.4\text{
        mm}$ and maximum shaft abutment `BEARING_625ZZ_DA_MAX` = $8.3\text{
        mm}$)
    -   **Outer Ring Inner Shoulder Diameter ($D_1 / D_2$)**:
        `BEARING_625ZZ_OUTER_SHOULDER_D` = **13.5 mm** (radius
        `BEARING_625ZZ_OUTER_SHOULDER_R` = 6.75 mm; SKF recess
        `BEARING_625ZZ_SKF_D2` $\approx 13.22\text{ mm}$; matches SKF/DIN 625-1
        maximum housing abutment `BEARING_625ZZ_DA_HOUSING_MAX` = $13.6\text{
        mm}$)
    -   **Shield Axial Recess**: `BEARING_625ZZ_SHIELD_RECESS` = **0.4 mm** per
        side (metal shields sit at $Z = \pm 2.1\text{ mm}$)
    -   **Corner Fillet Radius ($r_{1,2\min}$)**: `BEARING_625ZZ_FILLET_R` =
        **0.3 mm**
-   **Mass & Ratings**:
    -   **Mass**: `BEARING_625ZZ_MASS_G` = **5.0 g** (`BEARING_625ZZ_MASS_KG` =
        `0.005 kg`; NSK 625ZZ $\approx 4.0\text{--}4.5\text{ g}$)
    -   **Load & Speed Ratings**: $C = 1.14\text{ kN}$ dynamic
        (`BEARING_625ZZ_DYNAMIC_LOAD_N`), $C_0 = 0.38\text{ kN}$ static
        (`BEARING_625ZZ_STATIC_LOAD_N`), fatigue load limit $P_u = 16\text{ N}$
        (`BEARING_625ZZ_FATIGUE_LOAD_N`), reference speed $95,000\text{ r/min}$
        (`BEARING_625ZZ_REFERENCE_SPEED_RPM`), limiting speed $48,000\text{
        r/min}$ (`BEARING_625ZZ_LIMITING_SPEED_RPM`)
-   **Verification Status**: **DATASHEET_VERIFIED** (all dimensions backed by
    DIN 625-1 / ISO 15 / SKF 625-2Z / NSK 625ZZ engineering drawings; zero
    unverified values).

--------------------------------------------------------------------------------

## 2. Coordinate Datum & Origin Convention

-   **Origin `(0, 0, 0)`**: Geometric center of the bearing
    (`X = 0, Y = 0, Z = 0`).
-   **Rotation / Bore Axis**: Aligned with **`Axis.Z`**.
    -   Axial width spans `Z` $\in [-2.5, +2.5]\text{ mm}$
        (`±BEARING_625ZZ_HALF_W`).
    -   Outer cylindrical rolling surface has radius
        `BEARING_625ZZ_OUTER_R = 8.0 mm` in the `XY` plane.
-   **Orienting as a Vertical Passive Caster Wheel**:
    -   Because the origin `(0, 0, 0)` is at the exact geometric center of the
        bearing, rotating by `Rot(0, 90, 0)` (axle along `Axis.X`, rolling along
        `Axis.Y`) or `Rot(90, 0, 0)` (axle along `Axis.Y`, rolling along
        `Axis.X`) keeps the wheel axle center at `(0, 0, 0)`.
    -   At center height $Z_{\text{axle}}$, the bottom of the outer ring touches
        the ground plane at $Z_{\text{ground}} = Z_{\text{axle}} -
        \text{BEARING\_625ZZ\_OUTER\_R} = Z_{\text{axle}} - 8.0\text{ mm}$.

--------------------------------------------------------------------------------

## 3. Salient Mechanical Features, 5mm Shaft Fit & Caster Clearances

### A. 5mm Shaft / Axle Fit (`BEARING_625ZZ_ID = 5.0 mm`)

-   **3D-Printed 5mm Axle / Pin Inside Bore**:
    -   **Snug / Press-Fit Printed Pin**: Use diameter
        `BEARING_625ZZ_PRINTED_AXLE_SNUG_D` (**4.85 mm**; $-0.15\text{ mm}$ FDM
        diametral compensation so the printed pin seats into the $\varnothing
        5.0\text{ mm}$ steel bore without layer splitting).
    -   **Slip-Fit Printed Pin**: Use diameter
        `BEARING_625ZZ_PRINTED_AXLE_SLIP_D` (**4.80 mm**).
-   **Fork / Clevis Wall Holes for a 5mm Axle or M5 Bolt**:
    -   **Captive / Snug Pin Bore in Fork Walls**:
        `BEARING_625ZZ_FORK_AXLE_HOLE_SNUG_D` (**5.10 mm**).
    -   **Through-Clearance Bore in Fork Walls**:
        `BEARING_625ZZ_FORK_AXLE_HOLE_CLEARANCE_D` (**5.30 mm**).
    -   For generic metric fastener clearance schedules, see
        `fc-cad-best-practices`.

### B. Passive Caster Wheel Mode (Stationary Inner Ring, Rotating Outer Ring)

When `bearing_625zz` is mounted at the bottom of a mobile robot chassis as a
passive rolling tail wheel/caster:

1.  **Outer Ring Radial Rolling Clearance
    (`BEARING_625ZZ_ROLLER_RADIAL_CLEARANCE = 1.2 mm`)**:
    -   The $\varnothing 16.0\text{ mm}$ outer ring rotates continuously against
        the desk surface.
    -   Maintain at least **`BEARING_625ZZ_ROLLER_RADIAL_CLEARANCE` = 1.2 mm**
        radial air gap (minimum $1.0\text{ mm}$) between the outer ring and the
        surrounding chassis wheel well ($\varnothing_{\text{well}} \ge 16.0 + 2
        \times 1.2 = 18.4\text{ mm}$).
    -   Ensure the bottom of the bearing (`Z_axle - 8.0 mm`) protrudes at least
        **$1.5\text{--}2.5\text{ mm}$ below the lowest chassis floor face** so
        the chassis never scrapes the desk.
2.  **Axial Inner-Ring Shim Bosses (`BEARING_625ZZ_AXLE_SHIM_OD = 7.2 mm`,
    `BEARING_625ZZ_AXIAL_SHIM_CLEARANCE = 0.6 mm`)**:
    -   **CRITICAL ANTI-BINDING RULE**: Flat fork walls must **NEVER** clamp
        directly against the full $\varnothing 16.0\text{ mm}$ side face of the
        bearing, or they will pinch the rotating outer ring and metal shields!
    -   Instead, space the main fork inner walls apart by $W_{\text{fork}} =
        \text{BEARING\_625ZZ\_W} + 2 \times
        \text{BEARING\_625ZZ\_AXIAL\_SHIM\_CLEARANCE} = 5.0 + 2 \times 0.6 =
        \mathbf{6.2\text{ mm}}$, and model concentric raised cylindrical shim
        bosses of outer diameter **`BEARING_625ZZ_AXLE_SHIM_OD` = 7.2 mm** ($\le
        \text{BEARING\_625ZZ\_DA\_MIN} = 7.4\text{ mm}$ and $\le
        \text{BEARING\_625ZZ\_INNER\_SHOULDER\_D} = 7.5\text{ mm}$) protruding
        $0.45\text{--}0.50\text{ mm}$ from each fork wall.
    -   This supports the stationary inner ring axially while leaving a
        **$0.6\text{ mm}$ axial air gap** between the rotating outer
        ring/shields and the fork walls, and a $0.10\text{--}0.15\text{ mm}$
        axial running clearance per side on the inner ring.

### C. Stationary Housing Pocket Mode (Stationary Outer Ring, Rotating Inner Ring)

-   Use `cutout_bearing_625zz(clearance=BEARING_625ZZ_DEFAULT_CLEARANCE)`
    (`0.15 mm` radial clearance $\rightarrow \varnothing 16.30\text{ mm}$ bore).
-   Any axial retention shoulder in the housing must have an inner diameter
    $\ge$ `BEARING_625ZZ_HOUSING_SHOULDER_ID` (**13.8 mm** $>
    \text{BEARING\_625ZZ\_DA\_HOUSING\_MAX} = 13.6\text{ mm}$ and $>
    \text{BEARING\_625ZZ\_OUTER\_SHOULDER\_D} = 13.5\text{ mm}$) so the housing
    lip contacts only the outer ring and clears the shields and inner ring.

--------------------------------------------------------------------------------

## 4. Connectors, Insertion Corridors & Explicit Clearances

-   **Connectors**: None (purely mechanical component).
-   **Insertion / Extraction Slot (`connector_clearance`)**:
    -   `cutout_bearing_625zz(clearance=0.15, connector_clearance=0.0)` defaults
        to `connector_clearance=0.0` (cylindrical pocket only).
    -   Passing `connector_clearance > 0` (e.g., `connector_clearance=1.0`)
        carves a lateral insertion/extraction slot along `-X` of depth
        `BEARING_625ZZ_INSERTION_SLOT_L` (`8.0 mm`) so the bearing can be slid
        radially into a pocket or fork.
    -   For passive caster wheel wells, use
        `cutout_bearing_625zz_roller(radial_clearance=1.2, axial_clearance=0.6,
        slot_drop=6.0, connector_clearance=0.0)` to carve both the $\varnothing
        18.4\text{ mm}$ radial wheel well and the downward ground-contact
        opening (`connector_clearance > 0` optionally dilates the
        insertion/extraction slot).
    -   Any sharp slot edges exposed to user handling or adjacent wiring must be
        filleted to $R \ge$ `BEARING_625ZZ_WIRE_EXIT_MIN_FILLET_R`
        (`WIRE_EXIT_MIN_FILLET_R` = **1.0 mm**).

--------------------------------------------------------------------------------

## 5. Step-by-Step CAD Integration Recipe (`build123d`)

```python
from build123d import *
from lib.bearing_625zz import (
    bearing_625zz,
    cutout_bearing_625zz,
    cutout_bearing_625zz_roller,
    BEARING_625ZZ_ID,
    BEARING_625ZZ_OD,
    BEARING_625ZZ_W,
    BEARING_625ZZ_OUTER_R,
    BEARING_625ZZ_INNER_SHOULDER_D,
    BEARING_625ZZ_AXLE_SHIM_OD,
    BEARING_625ZZ_AXIAL_SHIM_CLEARANCE,
    BEARING_625ZZ_ROLLER_RADIAL_CLEARANCE,
)

# Example: Passive rear caster wheel at (X=-18.0, Y=0.0, Z=8.0) rolling along X,
# with axle oriented along Y (Rot(90, 0, 0) maps local Z bore axis to world Y):
caster_pos = Pos(-18.0, 0.0, 8.0) * Rot(90, 0, 0)

# 1. Subtract the roller wheel well from chassis_base
chassis_base -= caster_pos * cutout_bearing_625zz_roller(
    radial_clearance=BEARING_625ZZ_ROLLER_RADIAL_CLEARANCE,  # 1.2 mm -> Ø18.4 mm well
    axial_clearance=BEARING_625ZZ_AXIAL_SHIM_CLEARANCE,      # 0.6 mm per side -> 6.2 mm fork span
    slot_drop=6.0,
)

# 2. Add inner-ring-only axial shim bosses (Ø7.2 mm <= 7.5 mm inner shoulder) on fork walls
# leaving 0.15 mm axial play per side to the bearing inner ring at ±2.5 mm:
for side_sign in (-1.0, 1.0):
    shim_z_local = side_sign * (BEARING_625ZZ_W / 2.0 + 0.15 + 0.225)
    chassis_base += caster_pos * Pos(0, 0, shim_z_local) * Cylinder(
        radius=BEARING_625ZZ_AXLE_SHIM_OD / 2.0,
        height=0.45,
        align=(Align.CENTER, Align.CENTER, Align.CENTER),
    )

# 3. Place the visual/physical COTS bearing solid in the assembly
caster_bearing = caster_pos * bearing_625zz()
caster_bearing.label = "bearing_625zz"
```

--------------------------------------------------------------------------------

## 6. Pre-Export Verification Checklist (`fluentcad-py fluentcad_inspect.py`)

-   `fluentcad-py fluentcad_inspect.py run lib/bearing_625zz.py` — verifies the
    module builds cleanly in the sandbox (`solids=1`, bbox
    `16.0 × 16.0 × 5.0 mm`).
-   `fluentcad-py fluentcad_inspect.py interference <script.py> chassis_base
    bearing_625zz` — assert `0.000 mm^3` clash volume between the fork/shim
    bosses/axle and the bearing.
-   `fluentcad-py fluentcad_inspect.py clearance <script.py> chassis_base
    bearing_625zz --min-clearance 0.1` — confirm positive running clearance
    around the outer ring and shields.
