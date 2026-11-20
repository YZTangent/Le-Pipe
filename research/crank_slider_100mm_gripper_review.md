# Literature Review: 100 mm Symmetric Opposing Crank-Slider Parallel Gripper

**Topic Identifier**: `crank_slider_100mm_gripper`
**Date**: 2026-11-11
**Status**: COMPLETE
**Target Mechanism**: J7 End-Effector — 100 mm Jaw-Opening Symmetric Opposing Crank-Slider Parallel Gripper (`1× RobStride EL05` + `1× HIWIN MGN9` Linear Guide Rail with `2× MGN9C` Carriages + `4× 625ZZ` Bearings, 3D-Printed PETG Structure)

---

## 1. Executive Summary & Topic Overview

Converting the rotary output of a single Quasi-Direct Drive (QDD) actuator (`RobStride EL05`: $46 \times 46 \times 44\text{ mm}$, $191\text{ g}$, $1.6\text{--}1.7\text{ N}\cdot\text{m}$ continuous rated torque, $5.5\text{ N}\cdot\text{m}$ peak torque, $7.75:1$ planetary reduction) into a wide **$100.0\text{ mm}$ synchronized parallel jaw stroke** ($50.0\text{ mm}$ linear travel per finger) presents three tightly coupled mechanical challenges: (1) avoiding collinear toggle dead-center singularities ($\theta = 0^\circ, 180^\circ$) while keeping crank radius $r$ compact enough for a low-inertia wrist end-effector; (2) preventing 2D/3D self-collision between the two opposing connecting rods, `625ZZ` ($5 \times 16 \times 5\text{ mm}$) bearing bosses, central crank hub, and carriage fasteners across the full $0\text{--}100\text{ mm}$ sweep; and (3) bounding cantilevered fingertip overturning moments ($M_P, M_Y, M_R$) within the static permissible raceway limits of a single miniature linear guideway.

A rigorous loop-closure, Jacobian virtual-work, and 3D B-Rep clearance synthesis across inline ($e = 0$) and point-symmetric offset ($e > 0$) double slider-crank topologies demonstrates a fundamental geometric result: for **any** symmetric crank sweep $\theta \in [\theta_{\text{open}}, 180^\circ - \theta_{\text{open}}]$, the quadratic coupler-foreshortening radical $\sqrt{l^2 - (r\sin\theta - e)^2}$ cancels **identically** at the two endpoints, yielding an exact single-finger stroke $\Delta x = 2 r \cos\theta_{\text{open}}$ independent of coupler length $l$ and lateral offset $e$. However, in a purely inline ($e = 0$) coplanar arrangement ($\theta \in [15^\circ, 165^\circ]$, $r = 25.88\text{ mm}$), the closing coupler centerline sweeps within $8.17\text{ mm}$ of the opposing crank pin and $4.09\text{ mm}$ of the crank shaft, causing severe physical interference against $\varnothing 22.0\text{ mm}$ `625ZZ` bearing eyes and shrinking the closed toggle margin to just $9.09^\circ$. Introducing a **point-symmetric lateral wrist-pin offset $e = \pm 15.0\text{ mm}$** (**Option A**, recommended candidate: $r = 27.00\text{ mm}$, $l = 65.00\text{ mm}$, $\theta \in [22.19^\circ, 157.81^\circ]$, $\Delta\theta = 135.62^\circ$) simultaneously boosts minimum slider transmission angle $\gamma_{\min}$ from $66.5^\circ$ to **$79.38^\circ$** (reaching $\gamma = 89.70^\circ$ at $5\text{ mm}$ jaw gap), widens minimum toggle margin to **$17.95^\circ\text{--}26.43^\circ$**, and opens **$> +8.0\text{ mm}$ coplanar B-Rep surface clearance** between opposing couplers—allowing identical left/right couplers and identical $180^\circ$-rotated jaw sliders in a single Z-plane beneath an overhead `180 mm` `MGN9` rail bridge.

Static 3-axis carriage moment verification against HIWIN catalog ratings further establishes that **`MGN9C`** ($M_{P0} = 7.35\text{ N}\cdot\text{m}, M_{Y0} = 7.35\text{ N}\cdot\text{m}, M_{R0} = 11.76\text{ N}\cdot\text{m}$, `M3` fasteners) is mandatory over `MGN7C` ($M_{P0} = 2.84\text{ N}\cdot\text{m}$, `M2` fasteners), which reaches $93\%$ static utilization at continuous torque and fails ($302\%$ utilization, $SF = 0.33\times$) under peak stall torque. At `EL05` continuous rated torque ($1.6\text{--}1.7\text{ N}\cdot\text{m}$), the recommended gripper delivers **$27.1\text{--}28.8\text{ N}$** pinch force at mid-stroke ($50\text{ mm}$) and **$49.8\text{--}64.9\text{ N}$** near closure ($0\text{--}5\text{ mm}$) with a combined `MGN9C` static moment safety factor $SF = 2.78\text{--}4.97\times$; capping closed-loop FOC grip torque in firmware to $\tau_{\text{cmd}} \le 2.5\text{ N}\cdot\text{m}$ yields up to **$95.4\text{ N}$** peak grasp force while preserving $SF = 1.89\times$ on the `MGN9C` carriages and $SF \ge 3.9\times$ in the 3D-printed PETG fingers and couplers.

---

## 2. Survey of Established Academic & Engineering Approaches

### 2.1 Theoretical Foundations & Historical Precedent

In planar mechanism synthesis, a single-actuator symmetric parallel jaw gripper built from two opposing slider-crank loops sharing a central crank and a common linear guideway constitutes a **Watt-II six-bar linkage** ($N = 6$ rigid links: 1 ground frame/rail, 1 central crank rotor, 2 couplers, and 2 translating jaw sliders; $J_1 = 7$ single-DoF lower pairs: 1 motor revolute joint, 2 crank-pin revolute joints, 2 wrist-pin revolute joints, and 2 prismatic slider joints; $J_2 = 0$ higher pairs). Applying the planar **Grübler–Kutzbach mobility criterion** (Norton, 2020; Hartenberg & Denavit, 1964):

$$M = 3(N - 1) - 2J_1 - J_2 = 3(6 - 1) - 2(7) - 0 = 15 - 14 = 1\text{ DoF}$$

Consequently, the mechanism is strictly **isostatic in planar kinematics** ($M = 1$) with zero overconstraint in the linkage plane, meaning small FDM dimensional tolerances ($\pm 0.15\text{ mm}$) shift the closed home angle $\theta_{\text{closed}}$ slightly (readily zeroed via the `EL05` 14-bit absolute magnetic encoder) without inducing internal linkage binding.

Chen (1982) classified linkage-based industrial robot grippers in *Mechanism and Machine Theory* and identified the opposing double slider-crank as superior to rack-and-pinion and cam-slot drives when zero backlash, sealed rolling-element revolute joints, and non-linear mechanical advantage amplification near jaw closure are desired. For a general offset slider-crank with crank radius $r$, coupler length $l$, and slider wrist-pin lateral offset $e$ relative to the crank axis $(0,0)$, the vector loop-closure equation for the right jaw ($+X$) is:

$$\begin{cases} r\cos\theta + l\cos\beta = x_R(\theta) \\ r\sin\theta + l\sin\beta = e \end{cases} \implies x_R(\theta) = r\cos\theta + \sqrt{l^2 - (r\sin\theta - e)^2}$$

To achieve **exact instantaneous centering** ($x_L(\theta) \equiv -x_R(\theta)$ for all $\theta$, zero grasp-center drift), the left loop must be the exact $C_2$ central point-inversion $(x, y) \mapsto (-x, -y)$ of the right loop: its crank pin must sit at $\theta_L = \theta + 180^\circ$ ($P_L = -P_R$) and its wrist-pin path must lie at $y_L = -e$. Differentiating the loop-closure constraint yields the exact single-jaw kinematic Jacobian $J_R(\theta) = \frac{dx_R}{d\theta}$:

$$J_R(\theta) = \frac{dx_R}{d\theta} = \frac{(e - r\sin\theta)\,r\cos\theta - r\sin\theta\sqrt{l^2 - (r\sin\theta - e)^2}}{\sqrt{l^2 - (r\sin\theta - e)^2}} = -r\frac{\sin(\theta - \beta)}{\cos\beta}$$

where $\sin\beta = \frac{e - r\sin\theta}{l}$. By the **Principle of Virtual Work**, an input actuator torque $\tau$ performs virtual work $\delta W_{\text{in}} = \eta \tau\,\delta\theta$ that reacts equally against both jaws clamping an object of width $w(\theta) = 2(x_R(\theta) - x_{R,\text{closed}})$ with normal pinch force $F_{\text{grip}}$:

$$\eta\,\tau\,\delta\theta = F_{\text{grip}}\,\delta x_L - F_{\text{grip}}\,\delta x_R = 2 F_{\text{grip}}\,|J_R(\theta)|\,\delta\theta \implies F_{\text{grip}}(\theta) = \frac{\eta\,\tau}{2\,|J_R(\theta)|} = \frac{\eta\,\tau}{\left|\frac{dw}{d\theta}\right|}$$

Note the critical factor of $2$ in the denominator: while motor torque splits equally between left and right crank pins ($\tau/2$ per side), static action–reaction across the grasped object equates the clamping force $F_{\text{grip}}$ to the single-slider axial force $F_{x,R} = \frac{\eta(\tau/2)}{|J_R(\theta)|}$.

### 2.2 Modern Robotics & Mechanism Implementations

Modern embodied-AI and teleoperation manipulators—including the **AgileX PiPER** end-effector ($0\text{--}70\text{ / }100\text{ mm}$ rail-guided parallel gripper), the **Stanford ALOHA / Mobile ALOHA** leader-follower gripper (Zhao et al., 2023), and the **Universal Manipulation Interface (UMI)** gripper (Chi et al., 2024)—converge on a single miniature profiled linear ball guideway (`MGN7` or `MGN9`) carrying two opposing carriages as the structural backbone of the gripper palm. Compared to classical 4-bar parallelogram linkage grippers (e.g., Robotiq 2F-85, Yale OpenHand), a single miniature linear rail decouples structural grasp-load support from the drive transmission:
1. **Zero Arc-Height Parasitic Z-Motion**: Parallelogram linkages sweep fingertips along a circular arc $\Delta Z = L_{\text{link}}(1 - \cos\Delta\psi) \approx 12\text{--}22\text{ mm}$ over a $100\text{ mm}$ stroke, complicating tabletop top-grasps; a rail-guided crank-slider maintains pure rectilinear translation ($\Delta Z \equiv 0\text{ mm}$).
2. **Backdrivability & Proprioceptive Force Control**: Pairing a low-ratio ($7.75:1$) QDD BLDC module (`RobStride EL05`) directly with a rolling-element crank-slider (`625ZZ` ball bearings + `MGN9C` recirculating ball carriages, combined mechanical efficiency $\eta \approx 0.90\text{--}0.94$) eliminates lead-screw self-locking and spur-rack backlash, enabling accurate sensorless grasp-force estimation directly from motor phase current $I_q$ ($K_t = 0.94\text{ N}\cdot\text{m}/\text{A}_{\text{rms}}$) and rapid jaw closure ($< 0.25\text{ s}$ for full $100\text{ mm}$ stroke at $100\text{ rpm}$).

### 2.3 Empirical Benchmarks & Performance Baselines

In their statistical survey of over 300 industrial parallel grippers, Birglen & Schlicht (2018) define the specific gripper efficiency index $\text{C-factor} = \frac{F_{\text{grip}} \cdot S_{\text{total}}}{m_{\text{gripper}} \cdot g}$ (dimensionless when $S$ is normalized, or $\text{N}\cdot\text{m}/\text{kg}$), noting that commercial electric grippers with $\ge 85\text{--}100\text{ mm}$ stroke typically weigh $450\text{--}900\text{ g}$ and achieve continuous pinch forces of $20\text{--}65\text{ N}$ (e.g., AgileX PiPER gripper: $\sim 30\text{--}50\text{ N}$; Robotiq Hand-E: $50\text{ mm}$ stroke, $130\text{ N}$, $1070\text{ g}$; UMI `MGN7C` gripper: $70\text{--}80\text{ mm}$ stroke).

For crank-driven slider linkages, classical transmission-angle standards (Norton, 2020; VDI 2127) distinguish two complementary conditioning angles that must **both** be satisfied across the working stroke:
- **Slider Transmission Angle $\gamma_s = 90^\circ - |\beta|$** (acute angle between the coupler axis and the normal to the rail axis, so useful axial force is $F_{\text{coupler}}\sin\gamma_s = F_{\text{coupler}}\cos\beta$ and parasitic lateral rail force is $F_y = F_x\cot\gamma_s = F_x\tan|\beta|$): must satisfy **$\gamma_{s,\min} \ge 45^\circ\text{--}60^\circ$** ($|\beta|_{\max} \le 30^\circ\text{--}45^\circ$; ideally $\gamma_{s,\min} \ge 75^\circ$ to minimize carriage side-load).
- **Crank-to-Coupler Toggle Margin $\psi_{\text{tog}} = \min(\psi_{cc}, 180^\circ - \psi_{cc})$** (angular clearance from collinear dead-center singularities $|J_R(\theta)| = 0$): must satisfy **$\psi_{\text{tog}} \ge 15^\circ$** across the active stroke so elastic deformation of PETG links or encoder zero drift can never push the crank over-center into toggle lockup.

---

## 3. Candidate Kinematic Architectures & Trade-Off Matrices

### 3.1 Candidate Topologies

- **Option A (Coplanar Point-Symmetric Offset Crank-Slider on Overhead `MGN9C` Rail Bridge)**:
  - *Kinematic Schematic & Mobility*: Single central crank disc mounted on the `J7 EL05` rotor (coaxial with `J6` wrist roll) carrying two diametrically opposed crank pins at $\theta_R(\phi) = \theta_0 + \phi$ and $\theta_L(\phi) = 180^\circ + \theta_0 + \phi$ ($\theta_0 = 22.19^\circ$, $r = 27.0\text{ mm}$) in the **exact same Z-plane**. Two identical `625ZZ`-equipped connecting rods ($l = 65.0\text{ mm}$) drive two identical ($180^\circ$-rotated) jaw slider adapters whose wrist pins are laterally offset by $y_{S,R} = +15.0\text{ mm}$ and $y_{S,L} = -15.0\text{ mm}$ on opposite sides of a central `180 mm` `MGN9` rail bridge ($1\text{ DoF}$ planar Watt-II linkage).
  - *Key Advantages*: Exact zero-drift symmetry ($x_L \equiv -x_R$); **100% part commonality** between left and right couplers and between left and right jaw sliders; highest slider transmission angle ($\gamma_{s,\min} = 79.38^\circ$, reaching $89.7^\circ$ near closure); balanced toggle margins ($17.95^\circ$ open, $26.43^\circ$ closed); **$> +8.0\text{ mm}$ coplanar surface-to-surface clearance** between opposing couplers without Z-stack height penalty; coaxial motor placement eliminates eccentric wrist-roll inertia.
  - *Packaging Trade-Offs*: The $e = 15.0\text{ mm}$ lateral wrist-pin offset introduces a modest static yaw couple $M_Y = F_{\text{grip}} \cdot e$ ($0.43\text{--}0.79\text{ N}\cdot\text{m}$ at rated torque, well below `MGN9C`'s $7.35\text{ N}\cdot\text{m}$ yaw rating) and widens the palm housing center section to $\approx 84\text{ mm}$ in $Y$ at mid-stroke.

- **Option B (Stacked Z-Plane Inline Crank-Slider on `MGN9C` Rail)**:
  - *Kinematic Schematic & Mobility*: Zero lateral wrist-pin offset ($e = 0\text{ mm}$; wrist pins sit directly over the `MGN9` rail centerline $Y = 0$). Because inline couplers at $e = 0$ pass within $8.17\text{--}11.34\text{ mm}$ of the opposing crank pin near closure ($\theta \to 160^\circ\text{--}165^\circ$), the left and right couplers are separated axially into **two stacked Z-planes** ($Z_1$ and $Z_2 = Z_1 + 8.0\text{ mm}$) driven by stepped crank pins at $\theta$ and $\theta + 180^\circ$ ($r = 26.6\text{ mm}, l = 68.0\text{ mm}, \theta \in [20^\circ, 160^\circ]$; $1\text{ DoF}$).
  - *Key Advantages*: Eliminates yaw moment $M_Y \approx 0\text{ N}\cdot\text{m}$ for centered grasps and narrows palm $Y$-width by $\sim 8\text{ mm}$ ($r + R_{\text{eye}} \approx 37.6\text{ mm}$ half-width).
  - *Packaging Trade-Offs*: Requires **asymmetric left vs. right parts** (long cantilevered upper crank pin $L_{\text{pin}} \approx 16\text{ mm}$ in single shear since `coupler_R` sweeps directly over `pin_L`, precluding a planar double-shear rotor bridge); increases distal palm Z-stack height by $+8.0\text{ mm}$; increases slider lateral side-load $F_y$ by $2.2\times$ ($\gamma_{s,\min} = 66.97^\circ$ vs. $79.38^\circ$); and creates an $8.0\text{ mm}$ unequal pitching moment arm between the left and right `MGN9C` carriages.

- **Option C (Slotted Scotch-Yoke / Cam-Slot Parallel Slider)**:
  - *Kinematic Schematic & Mobility*: Two opposing crank pins at $\pm r$ ($r = 25.9\text{ mm}$) carry `625ZZ` outer-ring rollers that ride directly inside transverse $Y$-slots printed into extended inner tails of the left and right `MGN9C` jaw plates ($l \to \infty$ kinematic limit, $x_R(\theta) = x_0 + r\cos\theta$, higher-pair cam-roller joints $J_2 = 2$; $M = 3(4-1) - 2(3) - 1(2) = 1\text{ DoF}$).
  - *Key Advantages*: Eliminates both connecting rods (2 fewer printed parts, 2 fewer `625ZZ` bearings) and reduces $X$-span of the internal linkage.
  - *Failure Modes & Trade-Offs*: High-stress steel-on-PETG **Hertzian line contact** ($\varnothing 16\text{ mm}$ `625ZZ` outer ring pressing at $50\text{--}200\text{ N}$ against FDM PETG slot walls) causes rapid plastic brinelling, groove fretting, and $0.4\text{--}1.0\text{ mm}$ jaw slop; requires overlapping interleaved jaw tails across $X = 0$; and imposes a large variable yaw moment $M_Y = F_{\text{grip}} \cdot r\sin\theta$ peaking at $r = 25.9\text{ mm}$ at mid-stroke.

```mermaid
flowchart LR
    subgraph OptA["Option A: Coplanar Point-Symmetric Offset (Recommended)"]
        A1["EL05 Rotor + Single Crank Disc"] --> A2["Coplanar Pins P_R(θ), P_L(θ+180°)"]
        A2 --> A3["2x Identical Couplers (Z = Z_1)"]
        A3 --> A4["Offset Wrist Pins y = +e, -e on Identical Jaws"]
    end
    subgraph OptB["Option B: Stacked Z-Plane Inline (Viable Alternative)"]
        B1["EL05 Rotor + Stepped Crank"] --> B2["Short Pin (Z_1) & Tall Cantilever Pin (Z_2)"]
        B2 --> B3["Lower Coupler (Z_1) & Upper Coupler (Z_2)"]
        B3 --> B4["Inline Wrist Pins y = 0 (Asymmetric Jaws)"]
    end
    subgraph OptC["Option C: Slotted Scotch-Yoke (Rejected)"]
        C1["EL05 Rotor + Dual Rollers"] --> C2["625ZZ Outer Ring in Printed PETG Slot"]
        C2 --> C3["High Hertzian Wear & Interleaved Tail Clash"]
    end
```

### 3.2 Architectural Trade-Off Matrix

| Architecture | Degrees of Freedom | Part Count | Printability | Load Capacity | Backlash | Recommendation |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Option A (Coplanar Point-Symmetric Offset Crank-Slider on `MGN9C`)** | 1 DoF ($J_1=7, J_2=0$) | Low (2 identical couplers, 2 identical jaws, 4× `625ZZ`) | High (all links flat in XY, 0 supports on couplers/crank) | High ($\gamma_{\min}=79.4^\circ$, short equal pins, `MGN9C` $SF=2.8\times$) | Very Low (preloaded `625ZZ` + `MGN9C` ball raceways) | ⭐ RECOMMENDED CANDIDATE |
| **Option B (Stacked Z-Plane Inline Crank-Slider on `MGN9C`)** | 1 DoF ($J_1=7, J_2=0$) | Moderate (distinct L/R stepped pins & jaws, 4× `625ZZ`) | Moderate (tall stepped bosses, $+8\text{ mm}$ Z height) | Moderate ($16\text{ mm}$ single-shear cantilever pin, $2.2\times$ higher $F_y$) | Low (higher elastic pin deflection on upper plane) | 🔄 VIABLE ALTERNATIVE |
| **Option C (Slotted Scotch-Yoke / Cam-Slot Slider)** | 1 DoF ($J_1=3, J_2=2$) | Minimal (0 couplers, 2× `625ZZ` rollers) | High (flat slotted plates, interleaved tails) | Low (Hertzian line-contact indentation in PETG slot) | High ($0.4\text{--}1.0\text{ mm}$ slot clearance + wear groove) | ⚠️ NICHE / REJECTED |

*Recommendation & Trade-Off Summary*: **Recommended Candidate: Option A (Coplanar Point-Symmetric Offset Crank-Slider on `MGN9C` Rail)** — Option A achieves exact $100.0\text{ mm}$ symmetric jaw motion in a single compact Z-plane with $>8.0\text{ mm}$ inter-coupler B-Rep clearance, $100\%$ L/R coupler and jaw part symmetry, short low-bending crank pins, and a $79.4^\circ\text{--}90.0^\circ$ slider transmission angle that cuts lateral rail side-loads by more than half relative to inline Option B while completely avoiding the PETG slot-wear and backlash of Option C.

*Open Architectural Decision for Step (d) Reconciliation*: Should the gripper bind **Option A (Coplanar Point-Symmetric Offset, $e = \pm 15.0\text{ mm}$)** for compact axial Z-height ($-8\text{ mm}$), identical left/right couplers & jaws, and short low-stress pins (accepting an $84\text{ mm}$ palm $Y$-depth), or **Option B (Stacked Z-Plane Inline, $e = 0\text{ mm}$)** for a $\sim 10\text{ mm}$ narrower palm $Y$-depth at the expense of $+8\text{ mm}$ distal Z-stackup, distinct left/right jaw parts, and a $16\text{ mm}$ cantilevered upper crank pin? *(Under the active Best-Guess Directive, Option A is recommended as `ACCEPTED_DEFAULT` unless narrow palm Y-width is prioritized over wrist Z-compactness and pin stiffness.)*

---

## 4. Quantitative Guidelines, Recommended Dimensions & Ratios

### 4.1 Exact Kinematic, Force & Carriage Moment Equations

Let the gripper coordinate frame have its origin on the `J7 EL05` rotation axis, with **$X$** along the `MGN9` linear rail (jaw opening axis), **$Y$** transverse across the palm, and **$+Z$** pointing distally from the `J7` rotor face toward the fingertips (tool approach axis):

1. **Exact Symmetric Stroke & Radical-Cancellation Law**:
   With right crank pin $P_R(\theta) = (r\cos\theta, r\sin\theta)$, left crank pin $P_L(\theta) = (-r\cos\theta, -r\sin\theta)$, right wrist pin at $y_R = +e$, and left wrist pin at $y_L = -e$:
   $$x_R(\theta) = r\cos\theta + \sqrt{l^2 - (r\sin\theta - e)^2}, \qquad x_L(\theta) = -x_R(\theta)$$
   For any symmetric angular stroke $\theta \in [\theta_{\text{open}}, \theta_{\text{closed}}]$ with $\theta_{\text{closed}} = 180^\circ - \theta_{\text{open}}$, $\sin\theta_{\text{closed}} \equiv \sin\theta_{\text{open}}$, so:
   $$\Delta x_R = x_R(\theta_{\text{open}}) - x_R(180^\circ - \theta_{\text{open}}) = 2 r \cos\theta_{\text{open}} = 50.00\text{ mm} \implies \Delta w_{\text{total}} = 2\Delta x_R = 100.00\text{ mm}$$
   - *Inline Reference ($\theta \in [15^\circ, 165^\circ]$, $\Delta\theta = 150^\circ$, $e = 0$)*: $r = \frac{50.0}{2\cos 15^\circ} = \frac{50.0}{1.93185} = \mathbf{25.88\text{ mm}}$ (triggers coplanar clash at $e=0$ unless Z-stacked as Option B).
   - *Recommended Offset Synthesis ($r = \mathbf{27.00\text{ mm}}, l = \mathbf{65.00\text{ mm}}, e = \mathbf{15.00\text{ mm}}$)*: $\theta_{\text{open}} = \arccos\!\left(\frac{50.0}{54.0}\right) = \mathbf{22.19^\circ}$, $\theta_{\text{closed}} = \mathbf{157.81^\circ}$ ($\Delta\theta = \mathbf{135.62^\circ} = 2.367\text{ rad}$), giving $x_{R,\text{closed}} = \mathbf{39.82\text{ mm}}$ and $x_{R,\text{open}} = \mathbf{89.82\text{ mm}}$.

2. **Dimensionless Ratios & Singularity Bounds**:
   - **Coupler-to-Crank Ratio**: $\lambda^{-1} = \frac{l}{r} = \frac{65.0}{27.0} = \mathbf{2.41}$; **Offset Ratio**: $\varepsilon = \frac{e}{r} = \frac{15.0}{27.0} = \mathbf{0.556}$.
   - **Slider Transmission Angle**: $\gamma_s(\theta) = \arccos\!\left(\frac{|r\sin\theta - e|}{l}\right) \ge \arccos\!\left(\frac{27.0 - 15.0}{65.0}\right) = \mathbf{79.38^\circ}$ across the entire stroke ($\gg 40^\circ$ minimum threshold).
   - **Collinear Toggle Singularities**: $\theta_{\text{tog,open}} = \arcsin\!\left(\frac{e}{l + r}\right) = \mathbf{9.38^\circ}$ and $\theta_{\text{tog,closed}} = 180^\circ + \arcsin\!\left(\frac{e}{l - r}\right) = \mathbf{203.25^\circ}$, maintaining a **$\ge 17.95^\circ$ open** and **$\ge 26.43^\circ$ closed** angular buffer against toggle lockup.

3. **3-Axis Carriage Moment Equations & HIWIN Static Safety Factor**:
   For fingertip contact at axial height $\Delta Z_{\text{arm}} = Z_{\text{tip}} - Z_{\text{coupler}} = 35.0\text{ mm}$ above the coupler plane (with coupler plane $\Delta Z_c = 12.0\text{ mm}$ from the `MGN9C` ball raceway):
   $$M_P = F_{\text{grip}} \cdot \Delta Z_{\text{arm}}, \qquad M_Y = F_{\text{grip}} \cdot |e|, \qquad M_R = F_y \cdot \Delta Z_c = (F_{\text{grip}}\tan|\beta|)\,\Delta Z_c$$
   Combined static raceway utilization follows the HIWIN linear guideway interaction criterion:
   $$U_{\text{static}} = \frac{M_R}{M_{R0}} + \frac{M_P}{M_{P0}} + \frac{M_Y}{M_{Y0}} \le \frac{1}{S_{F,\text{rail}}}$$
   where **`MGN9C`** provides $(M_{R0}, M_{P0}, M_{Y0}) = (\mathbf{11.76}, \mathbf{7.35}, \mathbf{7.35})\text{ N}\cdot\text{m}$ versus `MGN7C`'s $(4.70, 2.84, 2.84)\text{ N}\cdot\text{m}$.

### 4.2 Jaw Pinch Force, Transmission Angle & Rail Moment Profile (`0..100 mm` Span)

Computed for Recommended Option A ($r = 27.00\text{ mm}, l = 65.00\text{ mm}, e = 15.00\text{ mm}, \eta = 0.92, \Delta Z_{\text{arm}} = 35.0\text{ mm}$):

| Jaw Gap $w$ (mm) | Crank $\theta$ ($^\circ$) | Pin $x_R$ (mm) | Slider $\gamma_s$ ($^\circ$) | Toggle Margin ($^\circ$) | $\left|\frac{dw}{d\theta}\right|$ (mm/rad) | $F_{\text{grip}}$ @ 1.6 Nm (N) | $F_{\text{grip}}$ @ 1.7 Nm (N) | $F_{\text{grip}}$ @ 2.5 Nm Limit (N) | $F_{\text{grip}}$ @ 5.5 Nm Peak (N) | Lateral $F_y$ @ 1.7 Nm (N) | `MGN9C` Pitch $M_P$ @ 1.7 Nm (N·m) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **0.0** (Closed) | 157.81 | 39.82 | 85.76 | 26.43 | 24.10 | **61.1** | **64.9** | **95.4** | 210.0 | 4.8 | 2.27 |
| **5.0** | 147.12 | 42.32 | **89.70** | 33.18 | 29.55 | **49.8** | **52.9** | **77.8** | 171.2 | **0.3** | 1.85 |
| **10.0** | 138.13 | 44.82 | 87.34 | 39.21 | 34.17 | **43.1** | **45.8** | **67.3** | 148.1 | 2.1 | 1.60 |
| **20.0** | 123.06 | 49.82 | 83.26 | 50.20 | 41.78 | **35.2** | **37.4** | **55.1** | 121.1 | 4.4 | 1.31 |
| **40.0** | 98.77 | 59.83 | 79.64 | 70.88 | 51.86 | **28.4** | **30.2** | **44.3** | 97.6 | 5.5 | 1.06 |
| **50.0** (Mid) | 88.01 | 64.82 | 79.38 | 81.36 | 54.32 | **27.1** | **28.8** | **42.3** | 93.2 | 5.4 | 1.01 |
| **60.0** | 77.54 | 69.82 | 79.93 | 87.61 | 54.80 | **26.9** | **28.5** | **42.0** | 92.3 | 5.1 | 1.00 |
| **80.0** | 55.65 | 79.82 | 83.56 | 62.09 | 48.02 | **30.7** | **32.6** | **47.9** | 105.4 | 3.7 | 1.14 |
| **100.0** (Open) | 22.19 | 89.82 | 85.76 | 17.95 | 16.69 | **88.2** | **93.7** | **137.8** | 303.1 | 6.9 | 3.28 |

- **3-Axis Static Carriage Utilization Summary**:
  - At $w = 5\text{ mm}$, $\tau = 1.7\text{ N}\cdot\text{m}$ (rated): **`MGN9C`** $U_{\text{static}} = 36.0\%$ (**$SF = 2.78\times$** ✅) vs. `MGN7C` $U_{\text{static}} = 93.2\%$ ($SF = 1.07\times$ ⚠️ marginal).
  - At $w = 5\text{ mm}$, $\tau = 2.5\text{ N}\cdot\text{m}$ (recommended FOC grip ceiling): **`MGN9C`** $U_{\text{static}} = 53.0\%$ (**$SF = 1.89\times$** ✅) vs. `MGN7C` $U_{\text{static}} = 137.1\%$ ($SF = 0.73\times$ ❌ overloaded).
  - At $w = 5\text{ mm}$, $\tau = 5.5\text{ N}\cdot\text{m}$ (unfiltered stall peak): **`MGN9C`** $U_{\text{static}} = 116.6\%$ ($SF = 0.86\times$ ❌) — confirming that firmware current limiting ($\tau_{\text{cmd}} \le 2.5\text{ N}\cdot\text{m}$ during grasping) is mandatory to protect the linear rail raceways.

### 4.3 Recommended Sizing Parameters, Rail Spacing & Axial Z-Stackup

**Collision-Free Axial Z-Stackup (Datum `Z = 0.0 mm` at `J7 EL05` Output Rotor Face)**:
- **`Z ∈ [-44.0, 0.0] mm`**: `J7 RobStride EL05` stator ($46 \times 46 \times 44\text{ mm}$) housed in ventilated `gripper_housing_base` bolted coaxially to `J6 EL05` rotor; unobstructed rear/side CAN + 48V daisy-chain port egress.
- **`Z ∈ [+1.5, +7.5] mm` (`6.0 mm` thick)**: `gripper_crank_disc` ($\varnothing 72\text{ mm}$ rounded lozenge, $1.5\text{ mm}$ axial clearance above stationary `EL05` front face) bolted to `EL05` rotor.
- **`Z ∈ [+7.5, +8.5] mm` (`1.0 mm` step)**: Concentric raised **inner-ring-only shim bosses** of **`Ø7.2 mm`** ($\le d_{1,\min} = 7.4\text{ mm}$ per `part_skills/bearing_625zz/SKILL.md`) at $P_R, P_L$ so `625ZZ` outer rings and shields have a guaranteed $1.0\text{ mm}$ axial air gap.
- **`Z ∈ [+8.5, +15.0] mm` (`6.5 mm` thick)**: Coplanar `gripper_coupler_left` & `gripper_coupler_right` ($W_{\text{shank}} = 10.0\text{ mm}$, eye OD $= 22.0\text{ mm}$, $\varnothing 16.30\text{ mm} \times 5.15\text{ mm}$ `625ZZ` pocket backed by a $1.35\text{ mm}$ axial retention lip of bore **`Ø13.8 mm`** = `BEARING_625ZZ_HOUSING_SHOULDER_ID`).
  - *Bearing Pin Retention (Rule BP-07 & `KIT-CLOSURE` Compliant)*: Either **(a)** kit-native `M3×20` Grade 12.9 steel SHCS + `Ø7.2 mm` cap washer through a concentric `Ø4.85 mm` (`BEARING_625ZZ_PRINTED_AXLE_SNUG_D`) centering spigot into an `M3×5.7` Ruthex brass heat-set insert (100% steel core carrying bending/shear, zero `INDIVIDUAL_PARTS` required), or **(b)** sourced `M5×16` ISO 4762 SHCS (`INDIVIDUAL_PARTS`) into an `M5×9.5` Ruthex brass insert (`k5_ruthex_m2_m5_box`). Pin screw heads terminate at `Z ≤ +17.0 mm`.
- **`Z ∈ [+18.5, +25.5] mm` (`7.0 mm` thick)**: Removable structural `gripper_rail_bridge` ($X \in [-92, +92]\text{ mm}$, $Y \in [-7.5, +7.5]\text{ mm}$, $15.0\text{ mm}$ wide; $+1.5\text{ mm}$ Z clearance above crank-pin bolt heads) bolted into end-pillars at $X \in [\pm 102, \pm 110]\text{ mm}$ (outside the $\pm 100.8\text{ mm}$ max coupler eye sweep).
- **`Z ∈ [+25.5, +35.5] mm` (`H = 10.0 mm`)**: **1× HIWIN `MGN9` rail (`180 mm` length, $9 \times \text{M3}$ holes at $P = 20.0\text{ mm}$ pitch, $E = 10.0\text{ mm}$ end distance; $\varnothing 6.0 \times 3.5\text{ mm}$ counterbore, $\varnothing 3.5\text{ mm}$ thru)** fastened with `M3×8` SHCS into `M3×5.7` inserts in `rail_bridge`, carrying **2× `MGN9C` blocks** ($28.9 \times 20.0\text{ mm}$).
- **`Z ∈ [+35.5, +42.5] mm` (`7.0 mm` base) + `Z ∈ [+42.5, +80.0] mm` (`37.5 mm` finger)**: Identical $180^\circ$-symmetric `gripper_jaw` adapters bolted to each `MGN9C` carriage via `4× M3×8` SHCS ($2.5\text{ mm}$ thread engagement into $3.0\text{ mm}$-deep `MGN9C` tapped holes). Each adapter has an outboard wrist-pin drop-boss at $(X_{\text{carr}} + 23.82\text{ mm}, Y = \pm 15.0\text{ mm})$ reaching down to `Z = +15.0 mm` (`Y_inner = 11.0 mm` for `M3`-cored boss, clearing `MGN9C` $\pm 10.0\text{ mm}$ by $+1.0\text{ mm}$ and `rail_bridge` $\pm 7.5\text{ mm}$ by $+3.5\text{ mm}$).

| Parameter / Ratio | Target Value | Safety Factor / Margin | Engineering Rationale |
| :--- | :--- | :--- | :--- |
| Crank Radius ($r$) | **27.00 mm** | Exact $100.0\text{ mm}$ span | $2 r \cos(22.19^\circ) = 50.00\text{ mm}$ per finger |
| Connecting Rod Length ($l$) | **65.00 mm** | $l / r = 2.41$ | Compact wrist width; Euler buckling $P_{\text{cr}} = 1,123\text{ N}$ ($SF = 4.2\times$) |
| Wrist-Pin Lateral Offset ($e$) | **$\pm 15.00\text{ mm}$** | $+8.1\text{ mm}$ B-Rep gap | Coplanar coupler separation + $\gamma_{s,\min} = 79.38^\circ$ + clears `MGN9C` |
| Crank Angular Stroke ($\Delta\theta$) | **$135.62^\circ$** ($[22.19^\circ, 157.81^\circ]$) | $\ge 17.95^\circ$ to toggle | Prevents dead-center lockup at both $0\text{ mm}$ and $100\text{ mm}$ stops |
| Linear Rail & Carriages | **1× `MGN9` (`180 mm`) + 2× `MGN9C`** | $SF = 2.78\times$ @ rated | `MGN7C` overloaded ($SF = 0.73\times$ @ $2.5\text{ N}\cdot\text{m}$); `MGN9` uses `M3` |
| Carriage Center Spacing ($X_{\text{carr}}$) | **32.0 mm** ($0\text{ mm}$ gap) $\to$ **132.0 mm** ($100\text{ mm}$ gap) | $3.1\text{ mm}$ inner / $9.55\text{ mm}$ end | Outer wipers reach $\pm 80.45\text{ mm}$ ($160.9\text{ mm}$), safely inside `180 mm` rail |
| Wrist-Pin Outboard X-Offset | **+23.82 mm** from carriage center | $9.37\text{ mm}$ past wiper | Zero X-overlap with `4× M3` carriage bolts ($100\%$ vertical hex access) |
| Coupler Cross-Section ($W \times B$) | **10.0 × 6.5 mm** (eye OD **22.0 mm**) | $SF = 4.8\times$ tear-out / $4.2\times$ buckling | Houses `625ZZ` ($\varnothing 16.30 \times 5.15\text{ mm}$) + $\varnothing 13.8\text{ mm}$ retention lip |
| Finger Root Section ($t_X \times w_Y$) | **10.0 × 22.0 mm** ($L_{\text{finger}} \le 40\text{ mm}$) | $SF = 3.9\times$ @ $100\text{ N}$ | Limits elastic tip splay $\delta_{\text{tip}} \le 0.56\text{ mm}$ in PETG ($E = 2.1\text{ GPa}$) |
| Firmware Grip Torque Ceiling | **$\tau_{\text{cmd}} \le 2.5\text{ N}\cdot\text{m}$** ($1.6\text{ Nm}$ cont.) | $SF = 1.89\times$ on `MGN9C` | Delivers $42\text{--}95\text{ N}$ grasp force without exceeding `MGN9C` $M_{P0}=7.35\text{ N}\cdot\text{m}$ |

### 4.4 Candidate `[REQ-LIT-XX]` Requirements for Downstream Synthesis

- **`[REQ-LIT-GRIP-01]`** (*Crank-Slider Kinematic & Toggle-Safe Synthesis*): Size the symmetric opposing crank-slider to $r = 27.0\text{ mm}, l = 65.0\text{ mm}, e = \pm 15.0\text{ mm}$ (Option A) or $r = 26.6\text{ mm}, l = 68.0\text{ mm}, e = 0\text{ mm}$ Z-stacked (Option B), enforcing $\Delta x_R = 50.0\text{ mm}$ ($100.0\text{ mm}$ jaw span), slider transmission angle $\gamma_{s,\min} \ge 65^\circ$, crank-coupler toggle margin $\psi_{\text{tog}} \ge 15^\circ$, and physical hardstops at $0\text{ mm}$ and $100\text{ mm}$ jaw opening.
- **`[REQ-LIT-GRIP-02]`** (*`MGN9C` Rail Sizing & Carriage Overturning Moment Protection*): Use a single `175–180 mm` `MGN9` linear rail + `2× MGN9C` carriages with closed carriage center spacing $\ge 32.0\text{ mm}$ ($\ge 3.0\text{ mm}$ inter-block clearance) and $\ge 7.0\text{ mm}$ rail end-overrun margin at $100\text{ mm}$ jaw opening; keep fingertip contact height $\Delta Z_{\text{arm}} \le 38\text{ mm}$ above the coupler plane and enforce $\tau_{\text{grip,max}} \le 2.5\text{ N}\cdot\text{m}$ in `J7` control/simulation ($SF_{\text{rail}} \ge 1.8\times$).
- **`[REQ-LIT-GRIP-03]`** (*`625ZZ` Anti-Pinch Bearing Integration & Steel-Core Pin Rule*): Every `625ZZ` revolute joint must contact the inner ring exclusively via $\varnothing 7.2\text{ mm}$ (`BEARING_625ZZ_AXLE_SHIM_OD`) axial shim steps ($\ge 0.6\text{--}1.0\text{ mm}$ outer-ring clearance), retain the outer ring via a $\varnothing 13.8\text{ mm}$ (`BEARING_625ZZ_HOUSING_SHOULDER_ID`) bore lip, and carry shear/bending through a continuous steel screw (`M3` Grade 12.9 through $\varnothing 4.85\text{ mm}$ spigot or `M5` SHCS) — zero unreinforced Z-printed pins.

---

## 5. Engineering Gotchas & Critical Failure Modes

| ID | Failure Mode | Root Cause | Severity | Prevention & CAD Mitigation Strategy |
| :--- | :--- | :--- | :--- | :--- |
| **FM-01** | **Over-Center Toggle Lockup / Jamming** | Crank rotates to collinear dead-centers ($\psi_{\text{tog}} \to 0^\circ$), causing $|J_R(\theta)| \to 0$, infinite mechanical advantage spike, or sign reversal of jaw travel | Critical | Restrict crank sweep to $\theta \in [22.19^\circ, 157.81^\circ]$ ($\ge 17.95^\circ$ from toggle) and model rigid mechanical hardstops at $w = 0\text{ mm}$ (jaw pad contact) and $w = 100.5\text{ mm}$ (housing end-stop pillars). |
| **FM-02** | **Coplanar Coupler-to-Crank-Pin & Hub Clash** | In an inline ($e=0$) single-Z-plane layout, closing to $\theta = 165^\circ$ brings the right coupler centerline within $8.17\text{ mm}$ of left crank pin $P_L$ ($\varnothing 22\text{ mm}$ eye) and $4.09\text{ mm}$ of $(0,0)$ | Critical | Use point-symmetric wrist-pin lateral offsets $e = \pm 15.0\text{ mm}$ (**Option A**, giving $+8.06\text{ mm}$ eye-to-eye and $+9.28\text{ mm}$ shank-to-eye B-Rep clearance) or separate couplers by $\Delta Z \ge 8.0\text{ mm}$ (**Option B**). |
| **FM-03** | **Phase-Angle Mirror Error (Both Jaws Translate Together)** | Placing crank pins mirror-symmetrically at $\pm\theta_0$ (both on $+X$) instead of $180^\circ$ point-symmetrically ($\theta_L = \theta_R + 180^\circ$) causes $\sin\theta_L$ and $\sin\theta_R$ to share sign at $\phi = 90^\circ$ | Critical | Mandate strict $C_2$ central point-inversion $(x,y) \mapsto (-x,-y)$: $P_L \equiv -P_R$ ($\Delta\theta_{\text{pins}} = 180.0^\circ$ exact) and $y_{S,L} \equiv -y_{S,R}$. |
| **FM-04** | **`MGN` Carriage Pitch/Yaw Raceway Brinelling** | Distal fingertip pinch force $F_{\text{grip}}$ at $\Delta Z_{\text{arm}} \ge 35\text{ mm}$ creates pitching couple $M_P = F_{\text{grip}}\Delta Z_{\text{arm}}$ exceeding `MGN7C`'s $2.84\text{ N}\cdot\text{m}$ limit or `MGN9C`'s $7.35\text{ N}\cdot\text{m}$ limit under $5.5\text{ N}\cdot\text{m}$ stall | Critical | Mandate **`MGN9C`** (never `MGN7C`), bound finger overhang $\Delta Z_{\text{arm}} \le 35\text{--}38\text{ mm}$, and cap `J7 EL05` grip torque to $\tau_{\text{cmd}} \le 2.5\text{ N}\cdot\text{m}$ ($SF \ge 1.89\times$). |
| **FM-05** | **`625ZZ` Bearing Shield Pinching & Axial Walk-Out** | Clamping flat printed faces against the $\varnothing 16\text{ mm}$ bearing face binds the shields/outer ring; open cylindrical bores allow the coupler to slide off the bearing under $M_P$ | High | Model concentric $\varnothing 7.2\text{ mm}$ (`BEARING_625ZZ_AXLE_SHIM_OD`) inner-ring bosses ($\ge 0.8\text{--}1.0\text{ mm}$ tall) and a $\varnothing 13.8\text{ mm}$ (`BEARING_625ZZ_HOUSING_SHOULDER_ID`) outer-ring lip inside the $6.5\text{ mm}$-thick coupler. |
| **FM-06** | **Z-Printed Crank/Wrist Pin Shear Delamination** | Purely 3D-printed $\varnothing 4.85\text{ mm}$ vertical pins shear cleanly across XY layer lines under $150\text{--}270\text{ N}$ coupler load (Rule BP-07) | Critical | Pass a continuous alloy steel SHCS (`M3×20` through a $\varnothing 4.85\text{ mm}$ centering sleeve into an `M3×5.7` insert, or `M5×16` SHCS into an `M5×9.5` insert) through every `625ZZ` pivot. |
| **FM-07** | **Carriage Bolt Bottoming & Driver Occlusion** | `MGN9C` tapped holes are only **$3.0\text{ mm}$ deep** (`M3×3`); over-long screws bottom out against recirculating ball return caps and lock the carriage, while placing wrist pins over the block occludes hex keys | High | Offset wrist-pin bosses $+23.82\text{ mm}$ outboard of carriage center (zero X-overlap with `15×10 mm` bolt grid); size `slider_jaw` flange grip ($5.5\text{ mm}$ below counterbore) so standard `M3×8` SHCS engages exactly $2.5\text{ mm}$ ($\le 2.8\text{ mm}$ safe depth). |
| **FM-08** | **Trapped Rotor Bolts & `EL05` Thermal Softening** | Overhead continuous `MGN9` rail blocks access to `EL05` rotor screws if molded monolithically with housing; sealed PETG shrouds trap BLDC heat during sustained holding | High | Make `gripper_rail_bridge` a bolt-on subassembly installed *after* torqueing `crank_disc` to `EL05` rotor (`Rule 2D`); use open-sided ventilated `gripper_housing_base` cradles and limit continuous holding torque to $\le 1.4\text{ N}\cdot\text{m}$. |

---

## 6. Formal References & Citations

1. Chen, F. Y., "Gripping Mechanisms for Industrial Robots: An Overview," *Mechanism and Machine Theory*, Vol. 17, No. 5, 1982, pp. 299–311. https://doi.org/10.1016/0094-114X(82)90011-8
2. Norton, R. L., *Design of Machinery: An Introduction to the Synthesis and Analysis of Mechanisms and Machines*, 6th ed., McGraw-Hill Education, New York, 2020 (Ch. 3: Graphical Linkage Synthesis; Ch. 4: Position Analysis of Offset Slider-Crank; Ch. 7: Virtual Work & Mechanical Advantage).
3. Birglen, L., and Schlicht, T., "A Statistical Review of Industrial Robotic Grippers," *Robotics and Computer-Integrated Manufacturing*, Vol. 49, 2018, pp. 88–97. https://doi.org/10.1016/j.rcim.2017.05.007
4. Monkman, G. J., Hesse, S., Steinmann, R., and Schunk, H., *Robot Grippers*, Wiley-VCH, Weinheim, 2007. https://doi.org/10.1002/9783527610280
5. Chi, C., Xu, Z., Pan, C., Cousineau, E., Burchfiel, B., Feng, S., Tedrake, R., and Song, S., "Universal Manipulation Interface: In-The-Wild Robot Teaching Without In-The-Wild Robots," *Proceedings of Robotics: Science and Systems (RSS)*, Delft, Netherlands, July 2024. https://arxiv.org/abs/2402.10329
6. HIWIN Technologies Corp., *MG Series Miniature Linear Guideways Technical Catalogue (MGN7C / MGN9C Dimensions, Static Permissible Moments $M_R, M_P, M_Y$, and Mounting Bolt Specifications)*, Document G99TE21-1911, Taichung, Taiwan.
7. RobStride Dynamics, *RobStride 05 / EL05 Integrated Quasi-Direct Drive (QDD) Actuator Technical Datasheet & Product Information*, 2024. https://github.com/RobStride/Product_Information
