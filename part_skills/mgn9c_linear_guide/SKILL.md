---
name: fc-part-mgn9c-linear-guide
description: Integration reference, official HIWIN MG Series verified dimensions, COTS stock rail length schedule, M3 blind screw engagement limits, zero-clash rail/carriage clearances, and build123d usage guide for the HIWIN MGN9 / MGN9C miniature linear guideway (lib/mgn9c_linear_guide.py). Read on demand via view_file; not a registered Jetski skill.
---

<!-- not-a-registered-skill: reference document read on demand by fc_cad_designer Hard Rule 13. -->

# Part Skill: HIWIN MGN9 / MGN9C Miniature Linear Guideway (`lib/mgn9c_linear_guide.py`)

## 1. Overview & Verified Specifications
- **Manufacturer & Part Numbers**:
  - **HIWIN Technologies Corp.** MG Series Miniature Linear Guideway: **`MGN9C`** (Standard Rectangular Carriage Block) + **`MGN9R`** (`9 mm` Profile Rail; e.g. factory stock `MGN9R-175` or `MGN9R-195`).
  - **Misumi / Configurable Cut-to-Length COTS**: `1 mm`-increment configurable `MGN9` rails (`180 mm`, `200 mm` with symmetric `E = 10.0 mm` end margins).
- **Source Datasheet**: Official *HIWIN Linear Guideway Technical Information — MG Series (Miniature Linear Guideway)* (`MGN9C` / `MGN9R` table).
- **Verified Assembly & Component Dimensions**:
  - **Total Assembly Height (`MGN9C_H_MM`)**: $H = 10.0\text{ mm}$ (`Z = 0.0 mm` rail bottom mounting plane to `Z = 10.0 mm` carriage top mounting plane).
  - **Carriage Bottom Clearance (`MGN9C_H1_MM`)**: $H_1 = 2.0\text{ mm}$ (`Z = 2.0 mm` carriage skirt underside above `Z = 0.0 mm` rail base; note official HIWIN `MGN9C` is $2.0\text{ mm}$ whereas `MGN7C` is $1.5\text{ mm}$).
  - **Rail Cross-Section (`MGN9_WR_MM` $\times$ `MGN9_HR_MM`)**: $W_R = 9.0\text{ mm}$ (`Y in [-4.5, +4.5]`) $\times$ $H_R = 6.5\text{ mm}$ (`Z in [0.0, 6.5]`).
  - **Carriage Envelope (`MGN9C_L_MM` $\times$ `MGN9C_W_MM` $\times$ height)**: $L = 28.9\text{ mm}$ overall (`X in [-14.45, +14.45]`) $\times$ $W = 20.0\text{ mm}$ (`Y in [-10.0, +10.0]`, lateral overhang $N = 5.5\text{ mm}$ per side) $\times$ $8.0\text{ mm}$ (`Z in [2.0, 10.0]`).
  - **Carriage Steel Body Length (`MGN9C_L1_MM`)**: $L_1 = 18.9\text{ mm}$ precision-ground steel body (`X in [-9.45, +9.45]`) + $2 \times 5.0\text{ mm}$ (`MGN9C_ENDCAP_L_MM`) polymer end caps/seals $= 28.9\text{ mm}$ (note: $18.9\text{ mm}$ is the verified HIWIN catalog figure, correcting the common `19.8 mm` digit transposition).
- **Mass & Load Ratings (Datasheet Verified)**:
  - **Carriage Block (`MGN9C_CARRIAGE_MASS_G`)**: $16.0\text{ g}$ ($0.016\text{ kg}$ each).
  - **Profile Rail (`MGN9_RAIL_MASS_KG_PER_M`)**: $0.38\text{ kg/m}$ ($0.38\text{ g/mm}$ $\rightarrow$ $66.5\text{ g}$ at $175\text{ mm}$, $68.4\text{ g}$ at $180\text{ mm}$, $74.1\text{ g}$ at $195\text{ mm}$, $76.0\text{ g}$ at $200\text{ mm}$).
  - **Basic Load Ratings**: Dynamic $C = 1.86\text{ kN}$ (`MGN9C_DYNAMIC_LOAD_C_N = 1860.0`), Static $C_0 = 2.55\text{ kN}$ (`MGN9C_STATIC_LOAD_C0_N = 2550.0`).
  - **Static Rated Moments**: Roll $M_R = 11.76\text{ N}\cdot\text{m}$, Pitch $M_P = 7.35\text{ N}\cdot\text{m}$, Yaw $M_Y = 7.35\text{ N}\cdot\text{m}$.
- **Coordinate Origin & Datum Convention**:
  - `(0, 0, 0)` lies at the center of the rail's bottom mounting surface (`X = 0` mid-length, `Y = 0` rail centerline, `Z = 0.0` rail base).
  - `mgn9_rail(length_mm)` is a single manifold `Solid` (`len(solids()) == 1`) spanning `X in [-length_mm/2, +length_mm/2]`, `Y in [-4.5, +4.5]`, `Z in [0.0, 6.5]`.
  - `mgn9c_carriage()` is a single manifold `Solid` (`len(solids()) == 1`) already positioned in **rail-frame Z** (`Z in [2.0, 10.0]`), so placing a sliding jaw's carriage at coordinate `x` along the rail is simply `Pos(x, 0.0, 0.0) * mgn9c_carriage()`.
- **Verification Note**: All envelope, mounting pitch, counterbore, thread depth, shoulder, mass, and load/moment constants are backed by the official HIWIN MG Series catalog. Only the decorative ball-raceway groove profile (`MGN9_RACEWAY_*`) and top edge break (`MGN9_TOP_CHAMFER_MM`) are marked `# UNVERIFIED — approximate` in `lib/mgn9c_linear_guide.py`.

---

## 2. Stock Rail Length Schedule & Dual-Carriage 100 mm Gripper Stroke Sizing

HIWIN MGN9 rails use hole pitch `MGN9_PITCH_MM` ($P = 20.0\text{ mm}$) governed by $L = (n - 1)\cdot P + 2\cdot E$:

| Rail Length `length_mm` | COTS Sourcing Category | Hole Count $n$ | End Margin $E$ | Hole $X$ Coordinates (mm) | Max Carriage Center $\|x_{\max}\|$ (`L/2 - 14.45`) | Rail Mass |
| :--- | :--- | :---: | :---: | :--- | :---: | :---: |
| **`175.0 mm`** | **HIWIN Factory Stock (`MGN9R-175`)** | `9` | `7.5 mm` | `-80, -60, -40, -20, 0, +20, +40, +60, +80` | `±73.05 mm` | `66.5 g` |
| **`180.0 mm`** *(default)* | **Misumi / Cut-to-Length COTS** | `9` | `10.0 mm` | `-80, -60, -40, -20, 0, +20, +40, +60, +80` | `±75.55 mm` | `68.4 g` |
| **`195.0 mm`** | **HIWIN Factory Stock (`MGN9R-195`)** | `10` | `7.5 mm` | `-90, -70, -50, -30, -10, +10, +30, +50, +70, +90` | `±83.05 mm` | `74.1 g` |
| **`200.0 mm`** | **Misumi / Retail COTS Stock** | `10` | `10.0 mm` | `-90, -70, -50, -30, -10, +10, +30, +50, +70, +90` | `±85.55 mm` | `76.0 g` |

> [!TIP]
> **175 mm and 180 mm share the exact same 9 mounting holes (`-80 .. +80 mm`)!**
> For a **symmetric `100 mm` parallel gripper** (`50.0 mm` outward stroke per jaw):
> - With two `MGN9C` carriages ($L = 28.9\text{ mm}$, half-length $14.45\text{ mm}$) parked at **`x_closed = ±16.0 mm`** in the closed (`0 mm` jaw gap) pose (`3.1 mm` gap between inner carriage end seals; jaws overhang inward to meet at `X = 0`), full open (`100 mm` jaw gap) places the carriages at **`x_open = ±66.0 mm`**, with outer end caps at **`±80.45 mm`** — comfortably inside both **`175.0 mm`** (`±87.5 mm` rail ends, `7.05 mm` end margin) and **`180.0 mm`** (`±90.0 mm` rail ends, `9.55 mm` end margin)!
> - If a wider central mechanism gap between carriages is desired at closed pose (e.g. `x_closed = ±22.0..25.0 mm` $\rightarrow$ `x_open = ±72.0..75.0 mm`, outer end caps at `±86.45..89.45 mm`), select **`195.0 mm`** (HIWIN stock) or **`200.0 mm`** (Misumi/retail COTS).

---

## 3. Salient Mechanical Features, Mounting Interfaces & Fastener Stack Rules

Always import named constants and hole helpers from `lib/mgn9c_linear_guide.py` rather than hardcoding literals. For generic FDM clearance and heat-set insert bore tables, follow `fc-cad-best-practices` and `part_skills/fasteners/SKILL.md`.

### A. Stationary `MGN9R` Rail Mounting (`gripper_housing`)
- **Hole Coordinates**: `mgn9_rail_mount_holes(length_mm)` at `Y = 0.0`, pitch `MGN9_PITCH_MM` ($20.0\text{ mm}$).
- **As-Manufactured Rail Hole Geometry**:
  - Counterbore: `MGN9_CBORE_D_MM` ($\varnothing 6.0\text{ mm}$) $\times$ `MGN9_CBORE_H_MM` ($3.5\text{ mm}$ deep from `Z = 6.5 mm` down to screw seat **`Z = 3.0 mm`** = `MGN9_RAIL_WEB_H_MM`).
  - Through-hole: `MGN9_BOLT_THRU_D_MM` ($\varnothing 3.5\text{ mm}$).
- **Recommended Rail Fastener (`MGN9_RAIL_RECOMMENDED_BOLT = "M3x8"`)**:
  - Place `M3x8` SHCS seated at `(hx, 0.0, MGN9_RAIL_WEB_H_MM)` (`Z = 3.0 mm`).
  - The $3.0\text{ mm}$ tall M3 SHCS head (`Ø5.68 mm`) sits from `Z = 3.0 mm` to `Z = 6.0 mm` ($0.5\text{ mm}$ recessed below `Z = 6.5 mm` rail top), and the $8.0\text{ mm}$ shank protrudes **$5.0\text{ mm}$ below `Z = 0.0 mm`** (`Z_tip = -5.0 mm`), engaging cleanly inside a standard McMaster/Ruthex M3 brass heat-set insert ($L = 5.7\text{ mm}$, bore depth $6.2\text{ mm}$) with $1.2\text{ mm}$ bottom clearance and `0.000 mm^3` clash!
- **Housing Reference Alignment Trough (`cutout_mgn9_rail_slot`)**:
  - Keep any lateral alignment shoulder on `gripper_housing` strictly $\le$ `MGN9_MAX_RAIL_SHOULDER_H_MM` ($1.7\text{ mm}$, recommended `1.2 mm`) with corner fillet $\le$ `MGN9_MAX_RAIL_FILLET_R_MM` ($0.2\text{ mm}$). Because `mgn9c_carriage()` starts at `Z = MGN9C_H1_MM` ($2.0\text{ mm}$), a `1.2 mm` alignment trough leaves a **`0.80 mm` vertical air gap** underneath the sliding carriages across the entire stroke!

### B. Sliding `MGN9C` Carriage Mounting (`gripper_jaw_left` / `gripper_jaw_right`) — CRITICAL BLIND DEPTH LIMIT!
- **Hole Coordinates**: `mgn9c_carriage_mount_holes(carriage_x)` $\rightarrow$ 4 holes per carriage at `X = carriage_x ± 5.0 mm` (`MGN9C_C_MM = 10.0`) and `Y = ±7.5 mm` (`MGN9C_B_MM = 15.0`) on top mounting plane **`Z = MGN9C_H_MM` (`10.0 mm`)**.
- **Printed Jaw Clearance Holes**: Drill `MGN9C_MOUNT_BOLT_CLEARANCE_D` ($\varnothing 3.4\text{ mm}$ ISO 273 medium M3 clearance bore + SHCS counterbore) in the printed jaw base. Notice the polymer end caps (`|X - carriage_x| in [9.45, 14.45]`) are recessed $0.20\text{ mm}$ below `Z = 10.0 mm`, so the printed jaw's `Z = 10.0 mm` bottom face seats flat on the `L1 = 18.9 mm` precision-ground steel deck without crushing the end seals.
- **CRITICAL SCREW ENGAGEMENT LIMIT ($\le 3.0\text{ mm}$)**:
  - The 4x `M3` holes in `MGN9C` are **blind tapped to `MGN9C_THREAD_DEPTH_MM = 3.0 mm`** (`Z = 10.0 mm` down to **`Z = 7.0 mm`**). Exceeding $3.0\text{ mm}$ thread engagement bottoms the bolt against the hardened raceway return channel (and produces an immediate B-Rep clash below `Z = 7.0 mm`!).
  - Size the printed jaw's clamped web thickness $t_{\text{web}}$ under the M3 counterbore seat (`Z_seat = 10.0 + t_web`) to hit `MGN9C_RECOMMENDED_ENGAGEMENT_MM = 2.6 mm` ($2.4\text{--}2.8\text{ mm}$ engagement):
    - **`M3x6` SHCS (`length = 6 mm`)**: set $t_{\text{web}} = 3.4\text{ mm}$ (`Z_seat = 13.4 mm`) $\rightarrow$ $2.6\text{ mm}$ thread engagement (`Z_tip = 7.4 mm`, $0.4\text{ mm}$ tip clearance above `Z = 7.0 mm`).
    - **`M3x8` SHCS (`length = 8 mm`)**: set $t_{\text{web}} = 5.4\text{ mm}$ (`Z_seat = 15.4 mm`) $\rightarrow$ $2.6\text{ mm}$ thread engagement (`Z_tip = 7.4 mm`).
    - **`M3x10` SHCS (`length = 10 mm`)**: set $t_{\text{web}} = 7.4\text{ mm}$ (`Z_seat = 17.4 mm`) $\rightarrow$ $2.6\text{ mm}$ thread engagement (`Z_tip = 7.4 mm`).

---

## 4. Zero-Clash Internal Clearance & Service Egress (`connector_clearance`)
- **Guaranteed `0.000 mm^3` Rail-to-Carriage Interference**: `mgn9c_carriage()` models an inverted-U channel with `MGN9C_RAIL_CHANNEL_LATERAL_CLEARANCE_MM = 0.25 mm` per side (`Y in [-4.75, +4.75]`) and `MGN9C_RAIL_CHANNEL_TOP_CLEARANCE_MM = 0.30 mm` (`Z_roof = 6.80 mm`) around `mgn9_rail()` (`9.0 x 6.5 mm`). Thus `mgn9_rail()` and `Pos(x, 0, 0) * mgn9c_carriage()` have **`0.000 mm^3` boolean interference** and $\ge 0.25\text{ mm}$ minimum clearance at every slide coordinate `x`.
- **Service / End-Cap Lubrication Access (`Gn = Ø1.4 mm` at `Z = 8.2 mm`)**:
  - `cutout_mgn9c_linear_guide(clearance=0.2, connector_clearance=0.0, length_mm=180.0)` defaults to `connector_clearance=0.0` (stepped T-slot enclosing rail + full-stroke carriage sweep).
  - Pass `connector_clearance=1.0` explicitly when enclosing rail ends inside a shroud to carve `±X` axial carriage slide-on and grease-needle access corridors (`MGN9_SERVICE_EGRESS_L_MM = 12.0 mm`).
  - **Rule 2C Fillet Requirement**: Any opening carved by `cutout_mgn9c_linear_guide(connector_clearance > 0)` is a raw prism; fillet resulting enclosure wall edges to $R \ge$ `MGN9_WIRE_EXIT_MIN_FILLET_R` ($1.0\text{ mm}$).

---

## 5. Step-by-Step CAD Integration Recipe (`build123d`)

Import `MGN9C_H_MM`, `MGN9_RAIL_WEB_H_MM`, `cutout_mgn9_rail_slot`, `mgn9_rail`, `mgn9_rail_mount_holes`, `mgn9c_carriage`, `mgn9c_carriage_mount_holes`, and `cutout_mgn9c_linear_guide` from `lib/mgn9c_linear_guide.py` (alongside `fastener_boss`, `make_head_seat_cutter`, `make_heat_set_insert`, `make_screw`, and `place_fastener` from `lib/fasteners.py`):

```python
from build123d import Pos
from lib.fasteners import (
    fastener_boss,
    make_head_seat_cutter,
    make_heat_set_insert,
    make_screw,
    place_fastener,
)
from lib.mgn9c_linear_guide import (
    MGN9C_H_MM,
    MGN9_RAIL_WEB_H_MM,
    cutout_mgn9_rail_slot,
    mgn9_rail,
    mgn9_rail_mount_holes,
    mgn9c_carriage,
    mgn9c_carriage_mount_holes,
)

RAIL_LEN = 180.0  # Or 175.0 (HIWIN stock) / 195.0 / 200.0

# 1. Stationary MGN9 rail on gripper_housing (rail bottom at Z = 0.0)
rail = mgn9_rail(length_mm=RAIL_LEN)
gripper_housing -= cutout_mgn9_rail_slot(length_mm=RAIL_LEN, clearance=0.12, depth_mm=1.2)

for idx, (hx, hy) in enumerate(mgn9_rail_mount_holes(RAIL_LEN)):
    _, ins_cutter = fastener_boss("M3", retention="insert", height=7.5)
    gripper_housing -= Pos(hx, hy, 0.0) * ins_cutter
    rail_insert = place_fastener(
        make_heat_set_insert("M3"),
        seat_point=(hx, hy, 0.0),
        normal=(0.0, 0.0, 1.0),
    )
    # M3x8 SHCS seated on rail counterbore floor Z = 3.0 mm (engages 5.0 mm into insert)
    rail_screw = place_fastener(
        make_screw("M3", 8, kind="shcs", label=f"m3x8_screw_rail_{idx}"),
        seat_point=(hx, hy, MGN9_RAIL_WEB_H_MM),
        normal=(0.0, 0.0, 1.0),
    )

# 2. Two independent sliding MGN9C carriages for left & right gripper jaws
x_left, x_right = -16.0, +16.0  # Closed pose; ±66.0 mm at +50 mm per-jaw open stroke
carriage_left = Pos(x_left, 0.0, 0.0) * mgn9c_carriage()
carriage_right = Pos(x_right, 0.0, 0.0) * mgn9c_carriage()

# 3. Bolt printed jaw (bottom face at Z = MGN9C_H_MM = 10.0 mm) with M3x6 SHCS
#    and t_web = 3.4 mm -> 2.6 mm engagement (<= 3.0 mm blind thread limit!)
JAW_FLANGE_TOP_Z = MGN9C_H_MM + 3.4 + 3.5  # 16.9 mm (3.4 mm web + 3.5 mm M3 cbore)
for j_idx, (jx, jy) in enumerate(mgn9c_carriage_mount_holes(x_left)):
    jaw_left -= Pos(jx, jy, JAW_FLANGE_TOP_Z) * make_head_seat_cutter(
        "M3", kind="shcs", grip=JAW_FLANGE_TOP_Z - MGN9C_H_MM, recess=True
    )
    jaw_screw = place_fastener(
        make_screw("M3", 6, kind="shcs", label=f"m3x6_screw_jaw_left_{j_idx}"),
        seat_point=(jx, jy, MGN9C_H_MM + 3.4),
        normal=(0.0, 0.0, 1.0),
    )
```

---

## 6. Pre-Export Verification Checklist (`fluentcad-py fluentcad_inspect.py`)
- `fluentcad-py fluentcad_inspect.py run lib/mgn9c_linear_guide.py` — verifies single-solid B-Rep manifoldness and `0.000 mm^3` rail-to-carriage interference across the stroke.
- `fluentcad-py fluentcad_inspect.py interference <script.py> mgn9_rail mgn9c_carriage_left` (and `mgn9c_carriage_right`) — assert `0.000 mm^3` clash at both closed and `100 mm` open gripper poses (use `interference` for volume, never `clearance`).
- `fluentcad-py fluentcad_inspect.py interference <script.py> gripper_housing mgn9c_carriage_left` — confirms housing rail-alignment shoulders stay $\le 1.7\text{ mm}$ and never rub the `Z = 2.0 mm` carriage skirts.
- Verify every `M3` carriage mounting bolt has `Z_tip >= 7.05 mm` ($\le 2.95\text{ mm}$ engagement into the `3.0 mm` blind hole) and `0.000 mm^3` interference against `mgn9c_carriage`, plus unobstructed `+Z` hex-driver access (`fluentcad-py fluentcad_inspect.py tool_clearance ...`).
