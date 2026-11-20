# Literature Synthesis — RobStride AgileX-PiPER-Layout 3D-Printed PETG Robotic Arm (`robstride_piper_arm`)

## 1. Source Reviews Synthesized
1. [agilex_piper_kinematics_review.md](file:///usr/local/google/home/tanyuanzheng/Documents/slop/robstride_piper_arm/research/agilex_piper_kinematics_review.md) — AgileX PiPER vs. I2RT YAM kinematic topology, scaled compact ~500 mm DH parameters, self-collision-free dog-leg folding, and static/dynamic gravity torque budgets.
2. [fdm_petg_arm_dfa_printability_review.md](file:///usr/local/google/home/tanyuanzheng/Documents/slop/robstride_piper_arm/research/fdm_petg_arm_dfa_printability_review.md) — Anisotropic FDM PETG closed-box sizing, Prusa CORE One L (`300 × 300 × 330 mm`) 45° diagonal bed orientation, slip-fit bearing race isolation, and zero-occlusion assembly sequence (DFA).
3. [crank_slider_100mm_gripper_review.md](file:///usr/local/google/home/tanyuanzheng/Documents/slop/robstride_piper_arm/research/crank_slider_100mm_gripper_review.md) — Point-symmetric coplanar offset crank-slider (`100.00 mm` jaw span) on `180 mm` HIWIN `MGN9` rail + `2× MGN9C` carriages driven by `RobStride EL05`.

---

## 2. Kinematic Topology: AgileX PiPER vs. I2RT YAM (`[REQ-LIT-01]`)
- **AgileX PiPER Architecture (`MANDATORY`)**: Anthropomorphic `R-P-P` shoulder/elbow positioning chain (`Z1` vertical pan → `Y2` horizontal shoulder lift → arched dog-leg upper arm → `Y3` parallel elbow lift) coupled to an **intersecting spherical `R-P-R` wrist** (`Z4` **inline axial forearm roll mounted proximally right behind the J3 elbow**, `Y5` orthogonal wrist pitch, `Z6` distal tool-flange roll; `d_5 = 0 mm` spherical wrist center yielding closed-form Pieper analytical IK).
- **Why I2RT YAM Is Different (`FORBIDDEN`)**: YAM uses a UR-style `Z1 - Y2 - Y3 - Y4_pitch - Z5_yaw - X6_roll` 3-parallel-pitch non-spherical chain where J4 is a transverse pitch joint mounted distally at the wrist end of a non-rotating tube. Our design strictly enforces AgileX PiPER's proximal inline forearm roll (`J4`) + intersecting `J4-J5-J6` spherical wrist.
- **Scaled Compact 1-Piece-Printable PiPER Parameters (`~500 mm` Flange Reach, Craig Modified DH)**:
  - `d_1 = 115.0 mm`: Base mounting plane (`Z = 0`) to `J1/J2` shoulder center (`J1` ROM `±165°`).
  - `a_2 = 220.0 mm`: `J2` shoulder pitch to `J3` parallel elbow pitch with **arched dog-leg offset** (`J2` ROM `[0°, +190°]` / `[-95°, +95°]` from vertical).
  - `a_3 = -18.0 mm`, `d_4 = 200.0 mm`: `-18.0 mm` radial elbow dog-leg offset lifting the folded forearm clear over `upper_arm_link` (`J3` ROM `[-170°, 0°]`) + `200.0 mm` inline `J4` forearm roll length from `J3` to the `J4/J5/J6` spherical wrist center (`J4` ROM `±135°`).
  - `d_5 = 0.0 mm`, `d_6 = 80.0 mm`: Intersecting `J4-J5-J6` wrist center (`J5` ROM `±85°`) + `80.0 mm` from `J5` pitch axis to `J6` output flange (`J6` ROM `±165°`), yielding **`500.57 mm` horizontal reach to the J6 wrist flange** (`~585 mm` to jaw-pad `tcp_site`).

---

## 3. Joint Torque Budget, Payload Envelope & Base Stability (`[REQ-LIT-02]`)
- **STEP-Verified Actuator Masses & Ratings**:
  - `J1` (`RobStride RS00`): `310 g`, `5.0 N·m` rated / `14.0 N·m` peak (`10:1`).
  - `J2, J3` (`2× RobStride RS10P`): `460 g` each, `14.0 N·m` rated / `42.0 N·m` peak (`25:1`).
  - `J4, J5, J6, J7` (`4× RobStride EL05`): `242 g` each (`EduLite 05` 9:1 gearbox), `1.8 N·m` rated / `6.0 N·m` peak.
- **Payload Bottleneck & Safe Ratings**:
  - Distal wrist + crank-slider gripper dead mass outboard of `J5` is `~0.78 kg` (`0.75 N·m` static gravity moment on `J5` when horizontal). Thus **`J5` (`EL05`: `1.8 N·m` rated / `6.0 N·m` peak)** governs horizontal-tool payload, while `J2` (`RS10P`: `42 N·m` peak) enjoys `>3.0×` peak margin:
    - **Continuous All-Pose Horizontal Payload**: **`500 g` (`0.50 kg`)** (`SF_peak ≥ 3.0×` across J1–J6; `SF_rated ≥ 1.15×`).
    - **Peak / Short-Duty Horizontal Payload (`SF_peak,stat ≥ 2.0×`)**: **`1,000 g` (`1.0 kg`)**.
    - **Vertical Top-Down Grasp Payload**: **`1,500 g` (`1.5 kg`)** continuous.
  - **Base Overturning Moment**: `15.05 N·m` at full horizontal extension (`500 g` payload), requiring a **`Ø168 mm` flanged bolt-down / C-clamp base pedestal** (`4× M4/M6` anchors on `Ø146 mm` BCD).

---

## 4. Anisotropic PETG Link Sizing, Print Orientation & Bearing Support (`[REQ-LIT-03]`, `[REQ-LIT-04]`)
- **Closed-Box Torsion vs. Open Channel (`182.8×` Stiffness Gain)**:
  - `upper_arm_link` uses a **`54 × 64 mm` closed-box dog-leg cross-section** (`t_wall ≥ 3.6–4.4 mm`), limiting peak twist under `14 N·m` torsion to `0.36°` and keeping PETG von Mises stress `< 3.0 MPa` (`SF_yield > 15×` at `42 N·m` stall; sustained static stress `< 1.0 MPa << 8.1 MPa` PETG creep limit).
  - **Prusa CORE One L (`300 × 300 × 330 mm`) Flat Bed Fit**: Printing `upper_arm_link` (`~306 mm` total outer length) **side-flat oriented at `45°` diagonal yaw** yields a `~276 × 276 mm` XY footprint (`≤ 290 mm` usable bed), placing **100% of sagittal bending, rotor-bolt hoop stress, and trunnion stresses in continuous XY filament perimeters** (`SF_z ≥ 3.0`).
- **Hybrid Off-Side Bearing Architecture (`Option C + J5 625ZZ`)**:
  - **J2 & J3 (`RS10P`)**: Dual-supported clevises with off-side **`bearing_6806_2rs` (`30 × 42 × 7 mm`)** in **slip-fit `Ø42.20–42.30 mm` pockets** inside axially removable flat-printed bearing caps (`38.8 ≤ ID_outer_lip ≤ 40.0 mm`, rotating hollow journal `Ø29.84 mm` with `32.0 ≤ OD_inner_shoulder ≤ 33.2 mm` and `Ø18.0 mm` filleted internal wire conduit). Converts `23.6 N·m` overturning moments into pure radial couples with zero Z-layer splitting.
  - **J5 (`EL05`)**: Compact off-side **`bearing_625zz` (`5 × 16 × 5 mm`)** in a removable flat-printed cap (`Ø16.30 mm` bore, `Ø13.8 mm` outer lip, steel `M3` screw core + `Ø4.85 mm` stepped bush + `Ø7.2 mm` inner-race shim), saving `~70 g` of distal wrist mass vs. `6806-2RS` while eliminating single-sided wrist deflection.

---

## 5. Zero-Occlusion Assembly Sequence & STEP-Synced Bolt Depths (`[REQ-LIT-05]`)
- Every actuator flange and bearing cap uses straight-line unobstructed hex-driver access (`≥ Ø8.0 mm` M3, `≥ Ø10.0 mm` M4, `Rule 2B`) and monotonic axial insertion (`Rule 2D`):
  - **Removable Off-Side Bearing Caps**: Driven link bolts onto the open rotor face first; off-side bearing + cap install axially afterward onto stepped shear pads with brass heat-set inserts.
  - **Critical STEP-Verified Blind Thread Depth Ceilings**:
    - `RS00`: Front stator `6× M3` (`Ø50 BCD`, `≤ 5.0 mm`), Rotor `6× M3` (`Ø27 BCD`, `≤ 5.0 mm`, `Ø9.5×3.5` pilot).
    - `RS10P`: Front stator `6× M4` (`Ø51 BCD`, `≤ 4.5 mm`), Rotor `6× M4` (`Ø27 BCD`, `≤ 5.0 mm`, `Ø18.0×5.0` pilot, `Ø27.30` dowel circle), Rear stator `4× M3` (`Ø38 BCD`, `≤ 4.0 mm`).
    - `EL05`: Front stator `8× M3` (`Ø41.5 BCD`, `≤ 4.7 mm`, **coplanar rotor requires `≥ Ø36.0 mm` center clearance bore!**), Rotor **`6× M4` (`Ø24.0 BCD`, shallow `3.0 mm` blind thread → screw protrusion MUST be `≤ 2.7 mm`!, plus `3× Ø4.25 × 3.3 mm` dowel pockets on `Ø17.70 mm` BCD!)**.
    - `MGN9C`: Rail `9× M3×8` SHCS (`3.0 mm` rail web + `5.0 mm` into `M3×5.7` inserts); Carriage **`4× M3×6` SHCS (`3.4 mm` jaw web → `2.6 mm ≤ 3.0 mm` blind hole ceiling!)**.

---

## 6. 100 mm Point-Symmetric Crank-Slider Gripper (`[REQ-LIT-06]`)
- **Selected Architecture (Option A — Coplanar Point-Symmetric Offset Crank-Slider on Overhead `180 mm` `MGN9` Bridge)**:
  - Crank radius **`r = 27.00 mm`**, coupler length **`l = 65.00 mm`** (`l/r = 2.41`), lateral wrist-pin offset **`e = ±15.00 mm`**, crank sweep **`θ ∈ [22.19°, 157.81°]`** (`Δθ = 135.62°`).
  - Exact radical cancellation guarantees **`Δx = 2 r cos(22.19°) = 50.00 mm` per jaw = `100.00 mm` symmetric jaw opening** (`jaw_gap = 0.0 mm` at `x_carriage = ±16.0 mm` to `jaw_gap = 100.0 mm` at `x_carriage = ±66.0 mm`), with slider transmission angle `γ_s ∈ [79.4°, 90.0°]`, toggle margin `≥ 17.95°`, `> +8.0 mm` coplanar coupler clearance, and 100% identical L/R couplers & jaws!
  - `MGN9C` static pitch moment rating (`7.35 N·m`) provides `SF = 2.78×` at `1.8 N·m` rated `EL05` torque and `SF = 1.89×` at a `2.5 N·m` grip-torque ceiling (`42–95 N` pinch force).

---

## 7. Bound `[REQ-LIT-XX]` Requirements
- `[REQ-LIT-01]` AgileX PiPER Kinematic Chain & Scaled DH Offsets (`d_1=115, a_2=220, a_3=-18, d_4=200, d_5=0, d_6=80 mm`; proximal inline J4 forearm roll + intersecting spherical wrist; Source: `research/agilex_piper_kinematics_review.md` §2–§4)
- `[REQ-LIT-02]` Payload & Base Overturn Sizing (`≥ 500 g` continuous all-pose / `1.0 kg` peak horizontal payload with `SF_peak ≥ 2.0×`, `Ø168 mm` bolt-down/clamp base pedestal; Source: `research/agilex_piper_kinematics_review.md` §4)
- `[REQ-LIT-03]` Closed-Box Flat-Printed PETG Link Architecture (`54×64 mm` closed-box dog-leg upper arm printed side-flat at `45°` diagonal on `300×300 mm` Prusa CORE One L bed, `t ≥ 3.6 mm`, `SF_yield ≥ 2.0`, `SF_z ≥ 3.0`; Source: `research/fdm_petg_arm_dfa_printability_review.md` §4)
- `[REQ-LIT-04]` Hybrid Dual-Supported Joint Bearings & Race Isolation (`6806-2RS` slip-fit `Ø42.24 mm` on J2 & J3 with `Ø18 mm` hollow cable conduit + `625ZZ` off-side support on J5, strict inner/outer race shoulder clearance, axially removable caps; Source: `research/fdm_petg_arm_dfa_printability_review.md` §3–§4)
- `[REQ-LIT-05]` Zero-Occlusion Fastener Tunnels & Blind Thread Ceilings (`≥ Ø8.0 mm` M3 / `≥ Ø10.0 mm` M4 unobstructed driver bores; strict protrusion limits `EL05 rotor M4 ≤ 2.7 mm` + `Ø17.70 mm` dowel pockets, `RS10P ≤ 4.5/5.0 mm`, `MGN9C ≤ 2.9 mm`; Source: `research/fdm_petg_arm_dfa_printability_review.md` §4 & COTS skills)
- `[REQ-LIT-06]` Point-Symmetric 100 mm Crank-Slider Gripper (`r=27.0 mm, l=65.0 mm, e=±15.0 mm, θ ∈ [22.19°, 157.81°]` on `180 mm` `MGN9` rail + `2× MGN9C` carriages at `x ∈ [±16, ±66] mm` + `4× 625ZZ` steel-screw-cored coupler joints; Source: `research/crank_slider_100mm_gripper_review.md` §3–§4)
