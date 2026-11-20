---
name: fc-part-bearing-6806-2rs
description: >-
  Integration reference for the ISO 15 / SKF 61806-2RS1 / NSK 6806DDU (6806-2RS,
  30x42x7 mm) thin-section deep-groove ball bearing modeled in
  lib/bearing_6806_2rs.py (lib/bearing_6806_2rs_spec.json). Covers verified
  boundary dimensions, inner vs outer race clamping rules, FDM press/slip
  tolerances, and central hollow-bore wire egress rules. Use when integrating
  bearing_6806_2rs (lib/bearing_6806_2rs.py), sizing bearing housing seats or
  hollow turret shafts, or routing wires through the bearing bore. Don't use for
  unrelated bearings or general fastener clearance rules (use
  fc-cad-best-practices).
---

<!-- not-a-registered-skill -->

# Part Skill: `bearing_6806_2rs` (`lib/bearing_6806_2rs.py` / `lib/bearing_6806_2rs_spec.json`)

## 1. Overview & Verified Specifications

-   **Manufacturer & Part Numbers**: ISO 15 / DIN 625-1 Dimension Series 18
    `6806-2RS` (SKF `61806-2RS1`, NSK `6806DDU`, steel shield variant `6806ZZ`)
-   **Source Spec Sheet**: ISO 15:2017 Boundary Plan & SKF `61806-2RS1` / NSK
    `6806DDU` Deep Groove Ball Bearing Technical Datasheets
-   **Boundary Dimensions**:
    -   Bore diameter (`BEARING_6806_ID`): **`30.0 mm`**
    -   Outer diameter (`BEARING_6806_OD`): **`42.0 mm`**
    -   Axial width (`BEARING_6806_B`): **`7.0 mm`**
    -   Minimum corner chamfer (`BEARING_6806_CHAMFER_R`): **`0.3 mm`**
        (`r_min`)
-   **Race Shoulder & Seal Geometry**:
    -   Inner ring shoulder OD (`BEARING_6806_D1_INNER`): **`33.7 mm`** (`d1`)
    -   Outer ring shoulder ID (`BEARING_6806_D1_OUTER`): **`38.3 mm`** (`D1`;
        SKF nominal `38.35 mm`)
    -   Outer ring seal groove recess (`BEARING_6806_D2_SEAL_RECESS`):
        **`39.4 mm`** (`D2`)
    -   Dual contact seal step (`BEARING_6806_SEAL_RECESS_DEPTH`): **`0.4 mm`**
        (`# UNVERIFIED — approximate` axial recess on both `Z = 0` and
        `Z = BEARING_6806_B` faces between `BEARING_6806_D1_INNER` and
        `BEARING_6806_D1_OUTER`)
-   **Load Ratings & Inertial Properties**:
    -   Basic dynamic load rating (`BEARING_6806_DYNAMIC_LOAD_CR_N`):
        **`4,700 N` (`4.7 kN`)** (NSK 6806DDU / ISO base; SKF sealed rating
        `4.1 kN`)
    -   Basic static load rating (`BEARING_6806_STATIC_LOAD_C0R_N`): **`3,650 N`
        (`3.65 kN`)**
    -   Limiting speed (`BEARING_6806_LIMITING_SPEED_RPM`): **`9,500 rpm`**
        (rubber contact seals)
    -   Component mass (`BEARING_6806_MASS_G`): **`26.0 g`** (`0.026 kg`), CoM
        at `(0.0, 0.0, 3.5) mm`
-   **Coordinate Origin & Datum Convention**:
    -   Origin `(0, 0, 0)` lies at the **bottom axial face center**
        (`X = 0, Y = 0, Z = 0.0 mm`).
    -   The single-manifold revolved solid spans
        **`Z in [0.0, BEARING_6806_B]` = `[0.0, 7.0] mm`** and
        **`r in [15.0, 21.0] mm`**.

--------------------------------------------------------------------------------

## 2. Salient Mechanical Features, Race Clamping Rules & FDM Tolerances

> [!CAUTION] **CRITICAL BEARING RULE — NEVER CLAMP BOTH RACES ON THE SAME
> FACE!** A flat housing ceiling or flat shaft flange spanning across
> `r = 15.0..21.0 mm` at `Z = 0` or `Z = 7.0` shorts the rotating inner race
> directly against the stationary outer race, locking the turret solid or
> shredding the `2RS` rubber seal!

### Mandatory Abutment & Shoulder Schedule (`lib/bearing_6806_2rs.py` Constants)

1.  **Inner-Race Clamping (Rotating Hollow Shaft / Spacer Collar / Preload
    Nut)**:

    -   Inner race land radial band: `Ø30.0 mm` (`BEARING_6806_ID`) to
        `Ø33.7 mm` (`BEARING_6806_D1_INNER`).
    -   **Rotating shaft shoulder OD** MUST satisfy **`BEARING_6806_DA_MIN`
        (`32.0 mm`) ≤ OD ≤ `BEARING_6806_DA_MAX` (`33.2 mm`)** (validated in
        `desktop_pan_mechanism`: `Ø31.30 / Ø33.00 mm`).
    -   Never exceed `33.2 mm` on any rotating part adjacent to `Z = 0` or
        `Z = 7.0`, ensuring ≥ `0.5 mm` radial margin inside
        `BEARING_6806_D1_INNER` (`33.7 mm`).

2.  **Outer-Race Clamping (Stationary Bulkhead Pocket / Bearing Retaining
    Cap)**:

    -   Outer race land radial band: `Ø38.3 mm` (`BEARING_6806_D1_OUTER`) to
        `Ø42.0 mm` (`BEARING_6806_OD`).
    -   **Stationary housing shoulder bore ID** MUST satisfy
        **`BEARING_6806_CAPITAL_DA_MIN` (`38.8 mm`) ≤ ID ≤
        `BEARING_6806_CAPITAL_DA_MAX` (`40.0 mm`)** (validated in
        `desktop_pan_mechanism`: `Ø39.20 mm`).
    -   Never make a stationary housing lip inner diameter smaller than
        `38.8 mm` so the stationary bulkhead completely clears the `2RS` seal
        and rotating shaft/inner race (`≤ Ø33.2 mm`).

3.  **Corner Relief Fillet (`ra_max`)**:

    -   Keep corner fillets at the root of shaft steps and housing seat pockets
        **`≤ BEARING_6806_RA_MAX` (`0.3 mm`)**, or add a `0.4 mm × 0.4 mm`
        undercut relief groove so the `0.3 mm` bearing corner chamfer
        (`BEARING_6806_CHAMFER_R`) seats flush at `Z = 0.0` without riding up a
        printed corner radius.

4.  **FDM Housing & Hollow Shaft Fit Clearances** (for general fastener
    clearances, see `fc-cad-best-practices`):

    -   **Stationary Housing Seat Bore**:
        -   Light press / snug fit: radial clearance
            **`BEARING_6806_HOUSING_PRESS_CLEARANCE` (`0.05 mm`)** → bore
            **`Ø42.10 mm`**.
        -   Slip / clamped-cap fit (recommended for dual-bearing preloaded
            stacks): radial clearance **`BEARING_6806_HOUSING_SLIP_CLEARANCE`
            (`0.15 mm`)** → bore **`Ø42.18–42.30 mm`**.
    -   **Rotating Hollow Shaft Post OD**:
        -   Snug fit on primary bearing: **`BEARING_6806_SHAFT_SNUG_OD`
            (`29.84–29.90 mm`)**.
        -   Sliding assembly fit on secondary/upper bearing:
            **`BEARING_6806_SHAFT_SLIP_OD` (`29.80 mm`)**.
        -   Central hollow shaft wire tunnel ID: **`Ø18.0–24.0 mm`** with
            `R ≥ 1.5–2.0 mm` bellmouth flares at both ends (`5.92 mm` solid
            continuous wall for `Ø18.0 mm` bore inside `Ø29.84 mm` journal).

--------------------------------------------------------------------------------

## 3. Central Hollow Bore Wire Egress & Explicit Clearances (`connector_clearance`)

-   **Routing Path**: In hollow-shaft pan turrets, inter-body power and signal
    lines (or a miniature capsule slip ring) pass concentrically along `Axis.Z`
    inside the `Ø30.0 mm` bearing bore (`BEARING_6806_ID`), completely isolated
    from the rolling elements.
-   **Opt-In `connector_clearance`**:
    -   `cutout_bearing_6806_2rs(clearance=0.15, connector_clearance=0.0,
        through_bore_d=None)` defaults to `connector_clearance=0.0` (pure
        cylindrical seat pocket `Ø42.30 × 7.15 mm` spanning
        `Z in [0.0, 7.15] mm`).
    -   Pass **`connector_clearance=1.0`** (or explicit
        `through_bore_d=BEARING_6806_CAPITAL_DA_MIN`) to fuse the axial central
        clearance cylinder (`Ø38.8 + 2*connector_clearance` mm, extending
        `±BEARING_6806_CENTRAL_HARNESS_EXTENSION_Z` beyond both bearing faces)
        into a single manifold negative envelope (`len(cutout.solids()) == 1`).
-   **Mandatory Rule 2C Wire Egress Fillet**:
    -   The central hollow shaft bore entrance and exit edges where wires enter
        (`-Z` in base bay) and exit (`+Z` into upper head payload) MUST carry a
        fillet or rounded bellmouth of radius
        **`R ≥ BEARING_6806_WIRE_EXIT_MIN_FILLET_R` (`1.0 mm`; `1.5–2.0 mm`
        recommended on rotating torsion-loop exits)** so `fc_cad_critic` Rule 2C
        passes with zero sharp 90° edges.

--------------------------------------------------------------------------------

## 4. Step-by-Step CAD Integration Recipe (`build123d`)

```python
from build123d import *
from lib.bearing_6806_2rs import (
    BEARING_6806_B,
    BEARING_6806_CAPITAL_DA_MIN,
    BEARING_6806_DA_MAX,
    BEARING_6806_HOUSING_SLIP_CLEARANCE,
    BEARING_6806_ID,
    BEARING_6806_OD,
    BEARING_6806_SHAFT_SLIP_OD,
    BEARING_6806_WIRE_EXIT_MIN_FILLET_R,
    bearing_6806_2rs,
    cutout_bearing_6806_2rs,
)

# Place lower bearing at Z = Z_LOWER_BEARING (e.g. 44.0 mm above base bottom)
LOWER_BRG_POS = Pos(0.0, 0.0, 44.0)

# 1. Cut stationary housing pocket + outer-race-only lip bore (Da_min = 38.8 mm + 2.0 mm)
bulkhead -= LOWER_BRG_POS * cutout_bearing_6806_2rs(
    clearance=BEARING_6806_HOUSING_SLIP_CLEARANCE,
    connector_clearance=1.0,
)
# Fillet any wire-egress lip edges to R >= BEARING_6806_WIRE_EXIT_MIN_FILLET_R (1.0 mm)!

# 2. Size rotating hollow shaft seat & inner-race clamping shoulder:
#    - Bearing seat journal OD: 29.84 mm (BEARING_6806_SHAFT_SLIP_OD .. BEARING_6806_SHAFT_SNUG_OD)
#    - Inner-race shoulder OD: 33.0 mm (<= BEARING_6806_DA_MAX = 33.2 mm <= 33.7 mm d1!)
#    - Central wire bore ID: 18.0..24.0 mm (filleted at top & bottom mouths with R = 2.0 mm)

# 3. Instantiate single-manifold bearing solid in the assembly:
lower_bearing = LOWER_BRG_POS * bearing_6806_2rs()
```

--------------------------------------------------------------------------------

## 5. Pre-Export Verification Checklist (`fluentcad-py fluentcad_inspect.py`)

-   `fluentcad-py fluentcad_inspect.py run lib/bearing_6806_2rs.py` — verifies
    single manifold solid (`solids=1`), exact `42.0 × 42.0 × 7.0 mm` bounding
    box (`Z in [0.0, 7.0]`), and clean cutouts.
-   `fluentcad-py fluentcad_inspect.py interference <assembly_script.py>
    stationary_bulkhead lower_bearing` — assert **`0.000 mm^3`** volumetric
    clash.
-   `fluentcad-py fluentcad_inspect.py interference <assembly_script.py>
    rotating_turret_shaft lower_bearing` — assert **`0.000 mm^3`** volumetric
    clash.
-   `fluentcad-py fluentcad_inspect.py clearance <assembly_script.py>
    stationary_bulkhead rotating_turret_shaft --min-clearance 0.4` — verify zero
    rubbing between stationary outer-race housing and rotating inner-race shaft
    across all pan angles.
