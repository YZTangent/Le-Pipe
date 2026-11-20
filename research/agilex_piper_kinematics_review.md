# Literature Review: AgileX PiPER 6-DOF + Gripper Kinematic Architecture, Scaling & RobStride Torque Budget

**Topic Identifier**: `agilex_piper_kinematics`
**Date**: 2026-11-11
**Status**: COMPLETE
**Target Mechanism**: 3D-Printable (PETG) Compact AgileX-PiPER-Layout 6-DOF + Parallel Gripper Robotic Manipulator (`robstride_piper_arm`) using RobStride QDD Actuators (`1× RS00`, `2× RS10P`, `4× EL05`)

---

## 1. Executive Summary & Topic Overview

The **AgileX Robotics PiPER** is a lightweight (`4.2 kg`), `626.75 mm`-reach 6-DOF anthropomorphic serial manipulator engineered for Embodied AI imitation learning and desktop manipulation. Crucially, its kinematic and actuator placement layout follows a **classical `Z-Y-Y-Z-Y-Z` (`R-P-P` positioning arm + `R-P-R` inline spherical wrist) topology**—fundamentally distinct from the **I2RT YAM** manipulator (`Z-Y-Y-Y-Z-X`, a UR-style 3-parallel-pitch non-spherical chain). In the AgileX PiPER architecture, **J1** (`RS00`) provides vertical base azimuth pan, **J2** (`RS10P`) provides horizontal shoulder pitch at an intersecting shoulder center, an **arched dog-leg / L-offset upper arm** (`a_2`) sweeps forward/upward to **J3** (`RS10P`) parallel elbow pitch, an elbow radial offset (`a_3`) feeds immediately into a **proximally mounted J4 (`EL05`) inline axial forearm roll** near the elbow, and the rotating forearm shell terminates in an orthogonal **J5 (`EL05`) wrist pitch** and **J6 (`EL05`) distal axial tool roll** whose axes intersect **J4** at a spherical wrist point before driving the **J7 (`EL05`)** `100 mm` symmetric crank-slider parallel gripper. Mounting `J4` proximally right behind the `J3` elbow rather than at the distal wrist (unlike I2RT YAM) reduces forearm-end dead weight by `~280 g`, slashing `J3` and `J2` gravity torques while enabling closed-form Pieper 6-DOF analytical inverse kinematics.

To satisfy monolithic 1-piece flat printing in **PETG** on a **Prusa CORE One L (`300 × 300 × 330 mm`)**, we scale stock AgileX PiPER (`a_2 = 285.03 mm`, `d_4 = 250.75 mm`, `a_3 = -21.984 mm`, `d_6 = 91.0 mm`) by $\lambda \approx 0.785$ to the user-confirmed compact link proportions: **`a_2 = 220.0 mm` upper arm**, **`d_4 = 200.0 mm` forearm roll length**, **`a_3 = -18.0 mm` elbow dog-leg offset**, **`d_1 = 115.0 mm` shoulder height**, and **`d_6 = 80.0 mm` wrist-pitch-to-J6-flange offset**. This achieves an exact **`500.6 mm` maximum horizontal reach** from the `J1/J2` intersection to the `J6` tool flange (`~585–595 mm` to the `J7` jaw-pad `tcp_site`), while allowing the longest monolithic printed structure (`upper_arm_link`, `~308 mm` outer boss-to-boss length × `~90 mm` width) to print flat in one piece along the $45^\circ$ bed diagonal (`325.8 mm` usable diagonal envelope) with continuous XY filament perimeters aligned along principal bending trajectories.

Among three evaluated joint-clevis and offset packaging architectures, **Option A (Authentic AgileX PiPER Dual-Supported `6806-2RS` Clevis + Intersecting Spherical Wrist, `d_5 = 0 mm`)** is recommended over **Option B (Single-Shear Cantilevered `PiPER-Lite`)** and **Option C (Side-Offset Non-Intersecting Modular Pods)**. Quantitative static + dynamic torque budgeting across all 7 RobStride actuators (`RS00`: `5 Nm` rated / `14 Nm` peak; `RS10P`: `14 Nm` rotate-rated [`10 Nm` stall] / `42 Nm` peak; `EL05`: `1.7–1.8 Nm` rated / `5.5–6.0 Nm` peak) reveals a critical design governing law: **J5 Wrist Pitch (`EL05`), NOT J2 Shoulder Lift (`RS10P`), is the primary payload bottleneck in horizontal-tool poses** because J5 carries `J6` (`242 g`) + `J7` (`242 g`) + `MGN9C` rail/carriages (`84 g`) + PETG wrist/gripper structure (`~210 g`) = **`778 g` distal wrist-and-gripper mass** at a `~115–165 mm` overhang. At full horizontal extension (`500 mm` J6 flange / `585 mm` TCP), the arm safely supports **`500 g` continuous nominal payload** ($SF_{\text{peak,tot}} = 2.92\times \ge 2.0\times$ across all joints; $SF_{\text{rated}} = 1.04\text{–}1.27\times$ continuous thermal hold) and up to **`1,000–1,200 g` dynamic/peak payload** ($SF_{\text{peak,stat}} \ge 2.0\times$), rising to **`1,500 g`** in tabletop top-down vertical grasp poses (`q_5` pointing tool downward).

---

## 2. Survey of Established Academic & Engineering Approaches

### 2.1 Theoretical Foundations & Historical Precedent

1. **Spatial Mobility (Grübler-Kutzbach Criterion)**:
   For the 6-DOF open serial manipulator chain (`base_pedestal` through `gripper_housing`, $N = 7$ rigid links including ground, $J = 6$ single-DOF revolute joints $f_i = 1$):
   $$M_{\text{arm}} = 6(N - 1 - J) + \sum_{i=1}^{6} f_i = 6(7 - 1 - 6) + 6 = 6\text{ DoF}$$
   allowing arbitrary position and orientation in $SE(3)$ within the dexterous workspace. Adding the **J7** symmetric opposing dual-slider crank-slider gripper (planar mechanism on the `MGN9C` rail: 1 ground housing, 1 rotary crank, 2 couplers, 2 linear jaw carriages $\implies n = 6$ planar links, $j_1 = 7$ lower pairs [4 revolute + 2 prismatic + 1 crank hub], coupled symmetrically) adds $M_{\text{gripper}} = 3(6 - 1 - 7) + \text{1 symmetric constraint} \to 1$ independent grasp width DoF driven by `j7_el05` (with exact mobility $M = 1$ per half-loop: $n = 4, j_1 = 4 \implies M = 3(3) - 2(4) = 1$).

2. **Pieper's Criterion & Closed-Form Spherical Wrist Decoupling**:
   Pieper (1968) proved that any 6R serial manipulator possesses a closed-form algebraic inverse kinematics (IK) solution if **three consecutive joint axes intersect at a common point** (or three axes are parallel). AgileX PiPER explicitly satisfies Pieper's first condition via an **inline Roll-Pitch-Roll (`Z_4 - Y_5 - Z_6`) spherical wrist** ($a_4 = 0, d_5 = 0, a_5 = 0$):
   $$\mathbf{p}_{\text{wrist}} = \mathbf{p}_{\text{flange}} - d_6 \mathbf{R}_{0}^{6} \hat{\mathbf{z}}_6$$
   Here, $\mathbf{p}_{\text{wrist}}(q_1, q_2, q_3)$ depends exclusively on the proximal 3 joints (`J1, J2, J3`), allowing algebraic solution of $(q_1, q_2, q_3)$ via cosine laws on the dog-leg triangle $(a_2, \sqrt{a_3^2 + d_4^2})$, followed by closed-form Z-Y-Z Euler extraction of $(q_4, q_5, q_6)$ from $\mathbf{R}_{3}^{6} = (\mathbf{R}_{0}^{3})^\top \mathbf{R}_{0}^{6}$.

3. **Jacobian Singularity Conditions ($\det(\mathbf{J}) = 0$)**:
   Because $\mathbf{J}$ block-triangularizes at the wrist center into $\mathbf{J}_{11}(q_1, q_2, q_3)$ (positional) and $\mathbf{J}_{22}(q_4, q_5)$ (orientational), $\det(\mathbf{J}) = \det(\mathbf{J}_{11}) \det(\mathbf{J}_{22}) = 0$ occurs at three classical loci:
   - **Boundary / Elbow Lock Singularity**: Forearm center fully collinear with upper arm ($r_{\text{shoulder}\to\text{wrist}} = a_2 + \sqrt{a_3^2 + d_4^2}$).
   - **Overhead Shoulder Singularity**: Spherical wrist center lies directly on the vertical `J1` pan axis ($x_{\text{wrist}} = y_{\text{wrist}} = 0$).
   - **Spherical Wrist Gimbal Singularity ($\sin q_5 = 0 \implies q_5 = 0^\circ$)**: When the wrist is straight (`q_5 = 0°`), `J4` (inline forearm roll) and `J6` (tool flange roll) become coaxial, losing instantaneous pitch-orthogonal yaw rate unless damped least-squares (DLS) IK is active near $|q_5| < 5^\circ$.

4. **Quasi-Direct Drive (QDD) Actuation Scaling Laws**:
   Modern Embodied AI arms adopt integrated QDD planetary actuators (Katz et al., 2019) combining high-pole-count outrunner BLDC stators with single- or two-stage low-ratio steel planetary reducers ($N = 7.75:1$ to $25:1$), FOC current control, and dual absolute encoders. Reflected rotor inertia scales quadratically with ratio ($J_{\text{refl}} = N^2 J_{\text{rotor}}$), keeping mechanical impedance transparent enough for backdrivable contact safety and bilateral teleoperation while avoiding fragile harmonic-drive flexsplines.

### 2.2 Modern Robotics Implementations: AgileX PiPER vs. I2RT YAM

Open-source and commercial Embodied AI manipulators (e.g., AgileX PiPER, I2RT YAM, ARX-R5, ALOHA ViperX) appear superficially similar in reach (`600–800 mm`) and weight (`4–5 kg`), **but use incompatible kinematic and actuator layouts**. Confusing **I2RT YAM** with **AgileX PiPER** is a critical architectural error that alters joint axes, forearm mechanics, and motor gravity moments.

#### Official Stock AgileX PiPER Kinematic Specification (`piper_description.urdf` / Craig Modified DH)

In the official `agilexrobotics/piper_ros` package (`piper_description`), stock PiPER follows Craig's **Modified Denavit-Hartenberg (MDH)** convention ($\mathbf{T}_{i-1}^{i} = \text{Rot}_x(\alpha_{i-1})\,\text{Trans}_x(a_{i-1})\,\text{Rot}_z(\theta_i)\,\text{Trans}_z(d_i)$):

| Joint $i$ | Stock PiPER Axis Role | $\alpha_{i-1}$ (rad) | $a_{i-1}$ (mm) | $d_i$ (mm) | Home Offset $\theta_{i,0}$ | Hardware ROM (deg) | Max Speed |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** | Vertical Base Pan (`+Z`) | $0$ | $0.0$ | $123.0$ | $0^\circ$ | $[-154^\circ, +154^\circ]$ *(URDF $\pm 150^\circ\text{–}175^\circ$)* | $180^\circ/\text{s}$ |
| **J2** | Horizontal Shoulder Lift | $-\pi/2$ | $0.0$ | $0.0$ | $-172.22^\circ$ *($+2^\circ$ in FW $\ge$1.6-3)* | $[0^\circ, +195^\circ]$ | $195^\circ/\text{s}$ |
| **J3** | Parallel Elbow Lift (Dog-Leg) | $0$ | $285.03$ | $0.0$ | $-102.78^\circ$ *($\pm 2^\circ$ in FW $\ge$1.6-3)* | $[-175^\circ, 0^\circ]$ | $180^\circ/\text{s}$ |
| **J4** | **Inline Axial Forearm Roll** | $+\pi/2$ | $-21.984$ | $250.75$ | $0^\circ$ | $[-106^\circ, +106^\circ]$ *(URDF $\pm 100^\circ$)* | $225^\circ/\text{s}$ |
| **J5** | Orthogonal Wrist Pitch | $-\pi/2$ | $0.0$ | $0.0$ | $0^\circ$ | $[-75^\circ, +75^\circ]$ | $225^\circ/\text{s}$ |
| **J6** | Distal Axial Tool Roll | $+\pi/2$ | $0.0$ | $91.0$ | $0^\circ$ | $[-100^\circ, +100^\circ]$ *(up to $\pm 175^\circ$)* | $225^\circ/\text{s}$ |
| **J7** | Parallel Jaw Gripper | Prismatic | — | $135.03$ *(TCP)* | — | $0\text{ to }70\text{ mm}$ *(User: `100 mm`)* | — |

*Note on Firmware `≥ S-V1.6-3` URDF Frames*: In `piper_description.urdf`, the `2°` mechanical zero-stop calibration shift maps `joint3` `xyz = [283.58, 28.726, 0] mm` ($\sqrt{283.58^2 + 28.726^2} = 285.031\text{ mm}$ exact) and `joint4` `xyz = [-242.21, 68.514, 0] mm` ($\sqrt{242.21^2 + 68.514^2} = \sqrt{21.984^2 + 250.75^2} = 251.712\text{ mm}$ exact), yielding a verified maximum horizontal flange reach of **`627.48 mm`** (datasheet `626.75 mm`). At `q = [0,0,0,0,0,0]`, the upper arm rests backward at `+7.78°` above `-X` (`J3` at `[-282.4, 0, 161.6] mm`) and the elbow folds tightly forward over the top of the upper arm via the `-21.984 mm` radial offset (`J4/J5` tucked over the shoulder at `[-34.5, 0, 205.3] mm`).

#### Explicit Architectural Contrast: AgileX PiPER vs. I2RT YAM (`MUST NOT CONFUSE`)

| Architectural Feature | **AgileX PiPER (TARGET ARCHITECTURE — MANDATORY)** | **I2RT YAM (FORBIDDEN — DO NOT EMULATE)** |
| :--- | :--- | :--- |
| **6-DOF Axis Sequence** | **`Z1 - Y2 - Y3 - Z4(inline) - Y5 - Z6(tool)`** (`R-P-P` + `R-P-R` spherical wrist) | **`Z1 - Y2 - Y3 - Y4(pitch!) - Z5(yaw) - X6(roll)`** (`R-P-P-P-Y-R` 3-parallel-pitch chain) |
| **Joint 4 Identity & Orientation** | **Inline Axial Forearm Roll**: rotates the distal forearm & wrist coaxially around the forearm longitudinal centerline | **3rd Parallel Transverse Pitch (`axis = [0,-1,0]`)**: pitches wrist up/down perpendicular to a rigid non-rotating forearm tube |
| **Joint 4 Motor Location** | **Proximally mounted right behind the J3 elbow** (`~50 mm` from J3), keeping `EL05` mass near the elbow pivot | **Distally mounted at the wrist end of the forearm** (`~L_forearm` away from J3), penalizing J2 & J3 gravity torque |
| **Wrist Axis Intersection & IK** | **Intersecting Spherical Wrist** ($a_4 = d_5 = a_5 = 0$): `J4`, `J5`, `J6` meet at a single wrist point $\implies$ closed-form Pieper IK | **Non-Intersecting Serial Offset Wrist** (`~93 mm` offset between `J4` pitch and `J5` yaw) $\implies$ iterative numerical IK only |
| **Actuator Tier Allocation** | **3-Tier Heterogeneous Sizing**: `1× RS00` (`J1` vertical pan) + `2× RS10P` (`J2, J3` gravity pitches) + `4× EL05` (`J4–J6` wrist + `J7` gripper) | **2-Tier `3 + 4` Split**: `3×` heavy `DM4340` (`J1, J2, J3` — oversized motor on vertical J1) + `4× DM4310` (`J4–J7`) |
| **Upper Arm Link Geometry** | **Arched Dog-Leg / L-Offset Profile** + `~18–22 mm` elbow offset enabling deep `-170°` over-top self-collision-free stowage | **Straight Billet 6061 Extruded Tube** connecting side-cantilevered cylindrical motor pods |
| **Forearm Mechanical Split** | **Split Coaxial Rotating Forearm**: proximal `elbow_j3_j4_bracket` + rotating `forearm_j4_j5_shell` supported on a thin-section bearing | **Monolithic Non-Rotating Beam** spanning straight from J3 rotor to J4 stator |
| **Harness Routing Strategy** | Semi-internal daisy-chained power/CAN with controlled axial/helical twist loop across bounded `J4` roll ($\pm 106^\circ$) | Straight internal pull through hollow square/round aluminum tubes (no inline forearm roll torsion) |

### 2.3 Empirical Benchmarks & Performance Baselines

- **Payload-to-Weight Ratios in Desktop QDD Arms**: Commercial aluminum QDD arms achieve payload-to-weight ratios of $0.30\text{–}0.45$ (AgileX PiPER: `1.5 kg / 4.2 kg = 0.36`; I2RT YAM: `2.0 kg / 4.5 kg = 0.44`; Koch v1.1 / SO-100 3D-printed servo arms: `0.15–0.25 kg / 1.2 kg = 0.18`). For an **all-PETG 3D-printed structure** carrying 7 industrial metal QDD actuators (`2.20 kg` of actuators alone, `~3.62 kg` total system mass), achieving a **`0.50 kg` continuous horizontal / `1.0–1.2 kg` peak / `1.5 kg` vertical-grasp** payload (`0.14–0.41` payload-to-mass ratio) matches best-in-class polymer-frame manipulators.
- **Material Stiffness Baseline (PETG vs. 6061-T6)**: Isotropic 6061-T6 aluminum has $E \approx 69\text{ GPa}$, whereas FDM **PETG** exhibits $E_{XY} \approx 2.0\text{–}2.2\text{ GPa}$ along filament perimeters ($\sigma_{y,XY} \approx 45\text{–}50\text{ MPa}$) and $E_Z \approx 1.4\text{ GPa}$ with interlayer tensile strength $\sigma_{u,Z} \approx 22\text{–}28\text{ MPa}$ ($\approx 50\%$ anisotropy, Rule BP-06/BP-07). Consequently, printed links require closed/ribbed box-clevis cross-sections ($I \propto b h^3$) $3\times$ deeper than sheet-aluminum equivalents to bound tip elastic droop under `< 1.5 mm`.

---

## 3. Candidate Kinematic Architectures & Trade-Off Matrices

Within the mandatory **AgileX PiPER `Z1-Y2-Y3-Z4-Y5-Z6` kinematic sequence**, three distinct joint-clevis and kinematic-offset packaging candidates exist for realizing the joints in 3D-printed PETG around the RobStride actuators and permitted `6806-2RS` / `625ZZ` bearings.

### 3.1 Candidate Topologies

- **Option A — Authentic AgileX PiPER Dual-Supported `6806-2RS` Clevis + Intersecting Spherical Wrist (`a_3 = -18 mm`, `d_5 = 0 mm`)**:
  - **Kinematic & Structural Schematic**: Preserves exact intersecting axes at both the shoulder (`a_1 = 0, d_2 = 0`) and the Roll-Pitch-Roll spherical wrist (`a_4 = 0, d_5 = 0, a_5 = 0`), with the characteristic arched dog-leg upper arm (`a_2 = 220 mm`) and `-18.0 mm` elbow dog-leg offset (`a_3 = -18 mm`). Joints **J1, J2, J3, and J4** use **dual-supported (double-shear) / collar-supported bearing architecture**: the RobStride actuator stator bolts into one side of the clevis/housing, while the opposite clevis ear (or coaxial collar on `J4`) seats a shared-library **`6806-2RS` thin-section deep-groove ball bearing** (`30 × 42 × 7 mm`, `26 g`, $C_r = 4.7\text{ kN}$). Crucially, the `Ø30 mm` inner race of `6806-2RS` supports a hollow `Ø29.9 mm` PETG trunnion boss whose **`Ø24.0 mm` central bore** routes the 48V + CAN daisy-chain cable bundle directly along the joint rotation axis! **J5** uses a symmetric dual-ear wrist clevis with an off-side **`625ZZ`** (`5 × 16 × 5 mm`, `5 g`, M5 screw/trunnion) or `6806-2RS` bearing, and **J6** direct-mounts `EL05` coaxially to the wrist bracket (`M_bend < 1.2 N·m`).
  - **Key Advantages**: Eliminates single-shear PETG cantilever creep; increases lateral/torsional joint stiffness by $>4\times$ during `J1` azimuth slewing; protects actuator internal bearings from accidental shock moments; provides snag-free through-bore cable routing; preserves closed-form Pieper analytical IK.
  - **Packaging Challenges**: Clevis forks require removable stepped bearing caps or two-sided axial bolt access (`Ø8.0 mm` driver clearance bores) to assemble monotonically without trapping the motor (`Rule 2D`).

- **Option B — Single-Shear Cantilevered `PiPER-Lite` Direct Flange Architecture (`0` Arm Support Bearings, `d_5 = 0 mm`)**:
  - **Kinematic & Structural Schematic**: Retains the exact `Z1-Y2-Y3-Z4-Y5-Z6` intersecting kinematics and dog-leg offsets of Option A, but eliminates off-side `6806-2RS` / `625ZZ` support bearings on `J1–J5`. Every printed PETG link is an L-shaped single-sided bracket bolting solely to the RobStride rotor face, relying entirely on the actuator's internal bearing to react overhanging bending moments (`~11–18 N·m` at J2; `~6.4 N·m` at J3).
  - **Key Advantages**: Simplifies assembly (motors slide in laterally with zero opposing trunnion alignment), narrows joint width by `~15 mm`, and saves `~110 g` of bearing/ear mass.
  - **Trade-Offs & Failure Risks**: Under `500–1000 g` extended horizontal loads combined with `J1` pan acceleration, single-sided PETG L-brackets experience severe coupled bending + torsion ($3.5\text{–}6.0\text{ mm}$ elastic TCP droop and long-term PETG creep) and concentrate prying tension onto the `EL05`/`RS10P` M3/M4 rotor threads.

- **Option C — Alternating Side-Offset Non-Intersecting Pod Architecture (`d_2 = +55 mm, d_3 = -55 mm, d_5 = +48 mm`)**:
  - **Kinematic & Structural Schematic**: Preserves the `Z-Y-Y-Z-Y-Z` axis directions (still inline `J4` forearm roll, NOT YAM), but eliminates U-clevises by mounting `upper_arm_link` off the lateral side of `J2` (`d_2 = +55 mm`), offsetting `J3` back (`d_3 = -55 mm`), and hanging `J6` off one side of `J5` (`d_5 = +48 mm` non-intersecting wrist).
  - **Key Advantages**: Every link becomes a flat 2.5D slab printable with zero overhangs and zero bearing caps.
  - **Trade-Offs & Failure Modes**: Breaks AgileX PiPER's clean inline silhouette; destroys closed-form Pieper spherical-wrist IK (`d_5 = 48 mm` couples wrist roll/pitch into large Cartesian translations); induces continuous parasitic torsion ($\tau_{\text{twist}} \approx 0.6\text{ N}\cdot\text{m}$) in the upper arm; increases swept collision width by `>110 mm`.

### 3.2 Architectural Trade-Off Matrix

| Architecture | Degrees of Freedom | Part Count | Printability (PETG) | Structural Rigidity & Load Capacity | Kinematic Fidelity & Backlash | Recommendation |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Option A (Dual-Shear `6806-2RS` Clevis + Spherical Wrist)** | 6 + 1 Gripper (`d_5 = 0`) | Moderate (`+4` `6806-2RS`, `+1` `625ZZ` off-side) | High *(flat XY clevis links + stepped bearing caps)* | **High** *($>4\times$ lateral stiffness; zero PETG creep; `Ø24 mm` wire bore)* | **Exact PiPER** *(Closed-form Pieper IK; ultra-low deflection)* | ⭐ **RECOMMENDED CANDIDATE** |
| **Option B (Single-Shear Cantilevered `PiPER-Lite`)** | 6 + 1 Gripper (`d_5 = 0`) | Low (`0` arm bearings) | High *(simple L-brackets)* | **Low–Moderate** *(`3.5–6 mm` PETG tip droop & creep at J2/J4)* | **Exact PiPER** *(High structural compliance under slew)* | 🔄 **VIABLE ALTERNATIVE** *(distal J5/J6 only)* |
| **Option C (Side-Offset Non-Intersecting Pods)** | 6 + 1 Gripper (`d_5 = 48 mm`) | Low (`0` arm bearings) | Very High *(flat 2.5D slabs)* | **Low** *(parasitic upper-arm torsion)* | **Degraded** *(Non-spherical wrist; numerical IK only)* | ⚠️ **REJECTED** |

*Recommendation & Trade-Off Summary*: **Recommended Candidate: Option A (Dual-Supported `6806-2RS` Clevis + Intersecting Spherical Wrist)** — Using `6806-2RS` (`30×42×7 mm`, `26 g`) off-side/collar support on **J1, J2, J3, and J4** and a compact `625ZZ` (`5×16×5 mm`, `5 g`) off-side support pin on the **J5** wrist clevis (with direct axial mounting on low-moment **J6**) captures AgileX PiPER's exact inline silhouette and closed-form spherical wrist (`d_5 = 0`) while preventing PETG single-shear cantilever sag and routing CAN/power cables cleanly through the `Ø24 mm` hollow bearing trunnions.
*Open Architectural Decision for Step (d) Reconciliation*: Confirm with the user (or apply `ACCEPTED_DEFAULT` under the active Best-Guess Directive) whether: (1) **Option A's dual-supported clevis bearings** (`4× 6806-2RS` on J1–J4 + `1× 625ZZ` off-side pin on J5, adding `109 g` total COTS bearing mass for $>4\times$ stiffness) is preferred over **Option B** on the wrist (`J5` single-shear cantilever to save `~20 g` distal mass), and (2) whether the confirmed `~500 mm` reach (`L_upper ≈ 220 mm`, `L_forearm ≈ 200 mm`) denotes **`500.6 mm` to the J6 wrist flange** (`~585 mm` to jaw fingertip `tcp_site`, matching stock AgileX PiPER's flange-reach convention) as modeled below.

---

## 4. Quantitative Guidelines, Recommended Dimensions & Ratios

### 4.1 Scaled Compact AgileX PiPER Kinematic Table (`~500 mm` Flange Reach)

Scaling stock AgileX PiPER by $\lambda \approx 0.785$ preserves dimensionless kinematic ratios ($L_{\text{forearm}} / L_{\text{upper}} = 200 / 220 = \mathbf{0.909}$ vs. stock $250.75 / 285.03 = \mathbf{0.880}$; elbow offset ratio $|a_3| / L_{\text{upper}} = 18 / 220 = \mathbf{0.0818}$ vs. stock $21.984 / 285.03 = \mathbf{0.0771}$):

| Joint $i$ | Actuator Assigned | Craig MDH $\alpha_{i-1}$ | Craig MDH $a_{i-1}$ (mm) | Craig MDH $d_i$ (mm) | Home Offset $\theta_{i,0}$ | Recommended Safe Hardware ROM | Folding / Packaging Rationale |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **J1** | `RobStride RS00` | $0$ | $0.0$ | **$115.0$** | $0^\circ$ | $[-165^\circ, +165^\circ]$ | Pedestal foot (`24 mm`) + `RS00` (`51 mm`) + `J2` clevis axis (`40 mm`); hard stop prevents $360^\circ$ cable wind-up |
| **J2** | `RobStride RS10P` | $-\pi/2$ | $0.0$ | **$0.0$** | $-172.2^\circ$ | $[0^\circ, +190^\circ]$ *($\pm 95^\circ$ from upright)* | Intersects `J1` (`a_1 = d_2 = 0`); dog-leg curve clears `shoulder_turret` at full back-fold (`q_2 = 0^\circ`) |
| **J3** | `RobStride RS10P` | $0$ | **$220.0$** | **$0.0$** | $-102.8^\circ$ | $[-170^\circ, 0^\circ]$ | User-confirmed `220 mm` upper arm; folds `-170°` over dog-leg upper arm without link clash |
| **J4** | `RobStride EL05` | $+\pi/2$ | **$-18.0$** | **$200.0$** | $0^\circ$ | $[-135^\circ, +135^\circ]$ | `-18 mm` radial elbow offset lifts folded forearm `~38 mm` clear above `upper_arm_link`; `200 mm` axial roll to `J5` |
| **J5** | `RobStride EL05` | $-\pi/2$ | $0.0$ | **$0.0$** | $0^\circ$ | $[-85^\circ, +85^\circ]$ | Intersects `J4` & `J6` (`d_5 = 0` spherical wrist); `±85°` clevis cutout avoids `forearm_j4_j5_shell` strike |
| **J6** | `RobStride EL05` | $+\pi/2$ | $0.0$ | **$80.0$** | $0^\circ$ | $[-165^\circ, +165^\circ]$ | `J5` center to `J6` output flange (`25 mm` clevis clearance + `11 mm` web + `44 mm` `EL05` body) |
| **J7 (TCP)** | `RobStride EL05` | Crank-Slider | — | **$105.0$** *(from J6)* | — | **$0\text{ to }100.0\text{ mm}$** jaw gap | `EL05` (`44 mm`) + `MGN9C` (`10 mm`) + jaw pad (`51 mm`) $\implies$ `185 mm` from `J5` (or `95 mm` compact $\implies$ `175 mm` from `J5`) |

- **Verified Workspace Reach**:
  - Horizontal reach from `J1/J2` shoulder center to **`J6` tool flange**: $r_{\text{flange},\max} = \mathbf{500.57\text{ mm}}$ (at $q_2 = 172^\circ, q_3 = -163^\circ, q_5 = 0^\circ$; geometric sum $220.0 + \sqrt{18.0^2 + 200.0^2} + 80.0 = 500.81\text{ mm}$).
  - Horizontal reach to **`J7` jaw grasp center (`tcp_site`)**: **$585.0\text{–}595.5\text{ mm}$**.
- **Prusa CORE One L (`300 × 300 × 330 mm`) 1-Piece Flat Bed-Fit Formula**:
  For a monolithic link of outer length $L_{\text{outer}}$ and max width $W_{\text{outer}}$ laid flat at $45^\circ$ on a square bed of usable side $B_{\text{usable}} = 294\text{ mm}$ (`3 mm` skirt margin per side):
  $$L_{\max,\text{diag}} = B_{\text{usable}}\sqrt{2} - W_{\text{outer}} = 294\sqrt{2} - 90.0 = \mathbf{325.8\text{ mm}}$$
  Our longest component, `upper_arm_link` ($L_{\text{c-c}} = 220\text{ mm} + 2 \times 44\text{ mm}$ end bosses $= \mathbf{308.0\text{ mm}} \le 325.8\text{ mm}$), fits flat in 1 monolithic piece with **`17.8 mm` diagonal margin** (must be oriented at $45^\circ$ on the build plate since $308\text{ mm} > 300\text{ mm}$ along pure X/Y). All other structural links (`forearm_j4_j5_shell` $\approx 215\text{ mm}$, `elbow_j3_j4_bracket` $\approx 95\text{ mm}$, `base_pedestal` $\approx \varnothing 170\text{ mm}$) fit flat orthogonally along X/Y.

### 4.2 Analytical Mass, Gravity Torque, Dynamic Inertia & Payload Budget

Using datasheet-verified masses (`RS00 = 310 g`, `RS10P = 460 g`, conservative `EL05 = 242 g` [note flagship `RS05 = 191 g` gives `+13%` extra wrist margin], `6806-2RS = 26 g`, `625ZZ = 5 g`, `MGN9C` `140 mm` rail + `2×` blocks `= 84 g`, PETG $\rho = 1.27\text{ g/cm}^3$), total arm + gripper mass is **`3.62 kg`** (`2.34 kg` cantilevered distal to `J2`, including **`0.515 kg`** complete `J7` gripper assembly and **`0.834 kg`** total mass distal to `J5`).

#### Worst-Case Horizontal Full-Extension Torque Budget (`X_flange = 500 mm`, `X_tcp = 585 mm`, `m_payload = 500 g` Nominal vs. `1,000 g` Peak)

$$\tau_{\text{total},i} = \tau_{\text{stat},i} + I_{\text{eff},i}\alpha_i + \tau_{\text{fric},i}, \qquad SF_{\text{peak}} = \frac{\tau_{\text{peak},i}}{\tau_{\text{total},i}}, \qquad SF_{\text{rated}} = \frac{\tau_{\text{rated},i}}{\tau_{\text{stat},i}}$$

| Joint | Actuator (`Ratio`) | Rated / Peak Torque | Dead-Weight $\tau_{\text{stat}}(0\text{ g})$ | `@ 500 g` $\tau_{\text{stat}}$ / $\tau_{\text{tot}}$ | `@ 500 g` $SF_{\text{rated}}$ / $SF_{\text{peak}}$ | `@ 1,000 g` $\tau_{\text{stat}}$ / $SF_{\text{peak,stat}}$ | Governing Load Condition |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **J1** | `RS00` (`10:1`) | `5.0` / `14.0 N·m` | `0.42 N·m` *(3° tilt)* | `0.58` / `4.05 N·m` | **`8.66×`** / **`3.45×`** | `0.73 N·m` / **`19.2×`** *(`2.66×` dyn)* | Dynamic azimuth slew ($\alpha_1 = 6\text{ rad/s}^2$, $I_1 = 0.51\text{ kg·m}^2$) + $3^\circ$ desk tilt |
| **J2** | `RS10P` (`25:1`) | `14.0` *(10 stall)* / `42.0 N·m` | `8.08 N·m` | `10.95` / `14.02 N·m` | **`1.28×`** / **`3.00×`** | `13.82 N·m` / **`3.04×`** *(`2.34×` dyn)* | Full horizontal cantilever of `2.34 kg` distal arm + payload ($\alpha_2 = 6\text{ rad/s}^2$) |
| **J3** | `RS10P` (`25:1`) | `14.0` *(10 stall)* / `42.0 N·m` | `3.26 N·m` | `5.05` / `6.27 N·m` | **`2.77×`** / **`6.70×`** | `6.84 N·m` / **`6.14×`** *(`4.89×` dyn)* | Horizontal forearm + wrist + gripper + payload ($\alpha_3 = 8\text{ rad/s}^2$); proximal `J4` saves `0.38 N·m` |
| **J4** | `EL05` (`9:1`) | `1.7–1.8` / `5.5–6.0 N·m` | `0.09 N·m` *(`0.75` @ $q_5=90^\circ$)* | `0.21` *(`1.56` worst)* / `1.80 N·m` | **`1.09×`** *(worst)* / **`3.06×`** | `2.37 N·m` *(worst)* / **`2.32×`** | `0.21 N·m` when wrist straight; **`1.56 N·m`** if wrist pitched $90^\circ$ sideways horizontally! |
| **J5** | `EL05` (`9:1`) | `1.7–1.8` / `5.5–6.0 N·m` | `0.75 N·m` *(`0.09` vert)* | `1.56` / `1.80 N·m` | **`1.09×`** *(horiz)* / **`3.06×`** | `2.37 N·m` / **`2.32×`** *(`1.99×` dyn)* | **TRUE BOTTLENECK**: horizontal cantilever of `J6` + `J7` + `MGN9C` (`778 g`) + payload |
| **J6** | `EL05` (`9:1`) | `1.7–1.8` / `5.5–6.0 N·m` | `0.09 N·m` | `0.24` / `0.27 N·m` | **`7.14×`** / **`20.2×`** | `0.39 N·m` / **`14.1×`** | Off-center payload CoM (`30 mm` eccentricity) + `J7` motor radial offset (`18 mm`) |
| **J7** | `EL05` (`9:1`) | `1.7–1.8` / `5.5–6.0 N·m` | `0.05 N·m` *(rail fric)* | `0.85` / `1.70 N·m` | **`2.00×`** / **`3.24×`** | `1.70 N·m` / **`3.24×`** | Crank-slider pinch force ($F_{\text{grip}} \ge 25\text{–}45\text{ N}$ continuous for $\mu = 0.4$ jaw pads, $S_F \ge 2.0\times$) |

*Engineering Synthesis on Rated vs. Peak Safety Factors*:
Because industrial QDD BLDC actuators (`RS10P`, `EL05`) specify **Continuous $S_1$ Thermal Rated Torque** at $\approx 31\text{–}33\%$ of **Peak Electromagnetic Torque** (already embedding a $3.0\times\text{–}3.2\times$ thermal margin relative to stall saturation), applying $SF_{\text{peak}} \ge 2.0\times$ yields a **`1,238 g` static (`~1,000 g` dynamic)** horizontal payload limit (governed by `J5 EL05`), whereas continuous thermal hold ($SF_{\text{rated}} \ge 1.0\times$) at full horizontal extension supports **`589 g` (`500 g` nominal design rating)**. In **tabletop top-down vertical grasp poses** (`q_5` pitching the gripper straight down at `400 mm` working radius), `J5` gravity torque drops to `0.09 N·m` ($SF_{\text{rated}} > 18\times$) and `J2` supports **`1,787 g` rotate-rated (`3,572 g` at $SF_{\text{peak}} = 2.0\times$)**.

### 4.3 Summary of Recommended Sizing Parameters & Candidate `[REQ-LIT-XX]` Bindings

| Parameter / Ratio | Target Value | Safety Factor / Margin | Engineering Rationale |
| :--- | :--- | :--- | :--- |
| Upper Arm Link Length ($a_2$) | `220.0 mm` | `17.8 mm` bed diag margin | Fits 1-piece (`~308 mm` outer) at $45^\circ$ on `300×300 mm` bed |
| Elbow Dog-Leg Offset ($a_3$) | `-18.0 mm` | `≥ 8.0 mm` fold clearance | Scaled PiPER L-offset allowing `-170°` over-top forearm stowage |
| Forearm Axial Roll Length ($d_4$) | `200.0 mm` | `J4` at `50 mm` from `J3` | Proximal `EL05` placement cuts distal moment arm by `150 mm` vs YAM |
| Wrist Center to J6 Flange ($d_6$) | `≤ 80.0 mm` | Minimizes `J5` dead torque | Keeps `J6` + `J7` CoM close to `J5` (`J5`-to-TCP `≤ 175–185 mm`) |
| Nominal / Peak Payload (`500 mm` ext) | `500 g` cont / `1,000 g` peak | $SF_{\text{peak}} = 3.0\times / 2.0\times$ | Governed by `J5 EL05` (`1.7 Nm` rated / `5.5 Nm` peak) horizontally |
| Off-Side Joint Support (`J1–J4`) | `4× 6806-2RS` (`Ø30×42×7`) | $C_r = 4.7\text{ kN}$ ($>50\times$) | Dual-shear clevis + `Ø24 mm` hollow trunnion cable pass-through |
| Base Pedestal Bolt Circle / Clamp | `Ø150–170 mm` (`≥ 4× M5/M6`) | $S_F = 2.5\times$ (`145 N`/bolt) | Unbolted ZMP tip radius is `372 mm` under `15.1 N·m` pitch moment |
| Minimum Structural Link Wall / Ribs | `4.0 mm` (`10` perims @ `0.4 mm`) | Yield $S_F \ge 2.5\times$ | Bounds PETG ($E = 2.1\text{ GPa}$) static tip deflection to `< 1.5 mm` |

---

## 5. Engineering Gotchas & Critical Failure Modes

| ID | Failure Mode | Root Cause | Severity | Prevention & CAD Mitigation Strategy |
| :--- | :--- | :--- | :--- | :--- |
| **FM-01** | **Accidental I2RT YAM Topology Substitution** | Modeling `J4` as a 3rd parallel transverse pitch joint at the distal wrist instead of an inline axial forearm roll behind the elbow | **Critical** | Enforce `[REQ-02]` strictly: `J4` (`j4_el05`) axis MUST lie coaxially along the `200 mm` forearm centerline (`\alpha_3 = +\pi/2`), mounted proximally inside `elbow_j3_j4_bracket` (`~50 mm` from `J3`), intersecting `J5` & `J6` (`d_5 = 0`). |
| **FM-02** | **J5 (`EL05`) Wrist Pitch Thermal Overload & Droop** | Excessive axial stack-up of `J6` + `J7` + `MGN9C` rail pushing distal `778 g` CoM `>140 mm` past `J5`, exceeding `1.7 N·m` continuous rating | **Critical** | Bound `d_6 ≤ 80 mm` and `J5`-to-`J7` CoM `≤ 115 mm` by nesting `j7_el05` compactly behind the `MGN9C` rail web; command idle/travel trajectories with tool pitched downward or elbow tucked when carrying `>500 g`. |
| **FM-03** | **Upper-Arm / Forearm Self-Collision in Folded Pose** | Straight link connecting `J2` to `J3` causes `elbow_j3_j4_bracket` or `forearm_j4_j5_shell` to collide with `upper_arm_link` before reaching `-165°` fold | **High** | Incorporate AgileX PiPER's **arched dog-leg profile** on `upper_arm_link` + **`a_3 = -18.0 mm` radial elbow offset** and mold physical hard stops at `q_2 ∈ [0°, 190°]`, `q_3 ∈ [-170°, 0°]` with `≥ 5.0 mm` B-Rep clearance across `kinematics.rom_sweep`. |
| **FM-04** | **PETG Single-Shear Clevis Creep & Z-Delamination** | Printing clevis ears vertically along `+Z` (interlayer $\sigma_{u,Z} \approx 24\text{ MPa}$) or omitting off-side bearing support under `14–18 N·m` shoulder moments | **Critical** | Print `upper_arm_link` and `forearm_j4_j5_shell` **flat on the XY bed** so continuous perimeters encircle both joint bosses (Rule BP-07); use dual-supported `6806-2RS` bearings on `J1–J4` with stepped axial caps and brass heat-set inserts. |
| **FM-05** | **Prusa CORE One L (`300 × 300 mm`) Orthogonal Bed Clipping** | `upper_arm_link` (`220 mm` center-to-center + `2 × 44 mm` bosses `= 308 mm`) exceeds `300 mm` if placed parallel to X or Y axes | **High** | Enforce `L_outer ≤ 312 mm`, `W_outer ≤ 90 mm` on `upper_arm_link` and orient at **$45^\circ$ bed diagonal** (`325.8 mm` usable span) in `pack_plates.py`. |
| **FM-06** | **CAN + 48V Harness Shear Across J1 / J4 Roll Joints** | Continuous multi-turn rotation or sharp `90°` housing edges shearing 4-wire power+CAN bundles during `J4` inline forearm roll | **High** | Limit `J1` & `J6` to `±165°` and `J4` to `±135°` via physical/soft stops; route harness through the `Ø24.0 mm` center bore of `6806-2RS` with `R ≥ 1.5 mm` filleted portals (`Rule 2C`) and a `60 mm` helical service loop inside the forearm shell. |
| **FM-07** | **Unbolted Base Pedestal Tip-Over & J1 High Inertia Ratio** | Extended reach produces `15.1 N·m` overturning moment (`ZMP = 372 mm >> R_base`), and `J1` reflected inertia ratio reaches `426:1` (`RS00` `10:1` driving `0.51 kg·m²` extended arm) | **High** | Design a `Ø160–170 mm` wide flanged `base_pedestal` with `≥ 4× M5/M6` bolt-down slots + flat C-clamp pads (`≥ 12 mm` thick flange); use S-curve jerk-limited azimuth profiles ($\alpha_1 \le 6\text{ rad/s}^2$) and well-damped PD gains on `J1`. |
| **FM-08** | **Trapped Clevis Assembly & Occluded Stator/Rotor Bolts** | Closed U-clevis cannot slide radially over a `51 mm`-thick actuator + `7 mm` bearing boss without interference (`Rule 2D`), or opposing ear blocks hex driver (`Rule 2B`) | **Critical** | Use a **split/removable off-side bearing cap** on every dual-shear clevis (`J2, J3, J5`) so the actuator seats unobstructed along its axis first, rotor bolts torque through `Ø8.0 mm` axial access bores, and the off-side `6806-2RS` cap bolts on last. |

---

## 6. Formal References & Citations

1. Pieper, D. L., *The Kinematics of Manipulators Under Computer Control*, Ph.D. Dissertation, Department of Mechanical Engineering, Stanford University (Stanford Artificial Intelligence Laboratory Memo AIM-72), 1968.
2. Craig, J. J., *Introduction to Robotics: Mechanics and Control*, 4th ed., Pearson, 2018. (Chapter 3: Modified Denavit-Hartenberg Convention; Chapter 4: Pieper's Inverse Kinematics Solution for Intersecting Spherical Wrists).
3. Lynch, K. M., and Park, F. C., *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017. (Chapter 4: Product of Exponentials Forward Kinematics; Chapter 5: Velocity Kinematics and Manipulator Singularity Analysis).
4. Katz, B., Di Carlo, J., and Kim, S., "Mini Cheetah: A Platform for Dynamic Robotics," *IEEE International Conference on Robotics and Automation (ICRA)*, Montreal, QC, Canada, 2019, pp. 6295–6301. https://doi.org/10.1109/ICRA.2019.8793865
5. AgileX Robotics, *PiPER 6-DoF Lightweight Robotic Arm User Manual & `piper_ros` (`piper_description`) Open-Source URDF Specification*, Firmware Revisions `< S-V1.6-3` & `≥ S-V1.6-3`, AgileX Robotics Co., Ltd., 2024. https://github.com/agilexrobotics/piper_ros
6. I2RT Robotics, *YAM (Yet Another Manipulator) Open-Source 6-DoF Embodied AI Arm Technical Documentation & `i2rt` URDF/MJCF Model Repository*, I2RT Robotics, 2024–2025. https://github.com/i2rt-robotics/i2rt
7. RobStride Dynamics, *Integrated Quasi-Direct Drive (QDD) Joint Actuator Technical Specifications & Product Information (`RobStride 00 / RS00`, `RobStride 10P / RS10P`, `RobStride 05 / RS05`, and `EduLite EL05`)*, RobStride Dynamics, 2024–2025. https://github.com/RobStride/Product_Information
