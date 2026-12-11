# One link body for upper arm and forearm; J5 bracket walls level with its legs: requirement

Branch `link-body-same`, base `main` 111e32e (started on 4bd6150, fast-forwarded 2026-12-11). Owner decisions 2026-12-09 and 2026-12-11.
Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/` on main).

## Purpose

1. Owner: `upper_arm_body` (138.0 mm) and `forearm_body` (138.5 mm) differ by 0.5 mm; make them the same.
   Both are `links._body()` with the same seats and screw rows. J2 to J3 and J3 to J5 are already equal (220).
2. Owner, from a slicer view of `wrist_j5_bracket`: remove the line across the top of each leg and the small notch at
   each end of it.

## Measured on main 4bd6150

| Item | Value |
|---|---|
| `upper_arm_body` / `upper_arm_lid` | 138.0 mm, 126904.26 / 18498.11 mm3, 538 / 74 faces |
| `forearm_body` / `forearm_lid` | 138.5 mm, 127225.18 / 18576.11 mm3, 538 / 74 faces |
| Bracket legs' outer faces | y = +/-33.05 |
| Bracket walls' outer faces | y = -32.55 and +33.55 (J5's body spans -25.05 .. +26.05, walls 7.5 each) |
| Line, -Y | leg 0.5 mm outside the wall, 0.5 mm 45 deg chamfer at z = 0 .. 0.5 |
| Line, +Y | wall 0.5 mm outside the leg, square step at z = 0 |
| Notch, both sides, both leg corners | pocket at x = +/-23.59 .. 24.00, z = 1.00 .. 1.41, 0.29 mm deep: the bevel of the slanted foot edge reaches inside the leg's width, above the 1 x 1 mm bar that fills the wall's lower bevel |

## Owner decisions

| # | Decision |
|---|---|
| D1 | 2026-12-11 (replaces the 2026-12-09 choice, floor 8.5 only): the two bodies are the same and sit the same on their links. The forearm body runs 41.0 .. 179.0 from J3, as the upper-arm body runs 41 .. 179 from J2 (today 42.0 .. 180.5). J4 end piece's plate `links.J4_JOINT_T` 8.0 to 7.0; J5 bracket's floor `params.WRIST_FLOOR_T` 8.0 to 9.5. J3 to J5 stays 220. |
| D2 | The line goes by moving J5 0.5 mm toward -Y: its 51.1 mm body is centred on Y = 0, as J2 and J3's bodies are (today its overall length with the rotor is centred). Walls stay 7.5 mm, legs stay 5.55 mm. |
| D3 | The notches are fixed in the same change. |

Costs of D1 the owner accepted (arithmetic from the code and `fastener_check.txt` on main; the build confirms): plate
under the six J4 rotor screws' heads 3.8 mm (4.8 today; 2.8 on the 6 mm plate before 2026-12-02); the M3x16 stay and
reach 4.3 mm into the rotor tightened (3.3 today), maker's limit 5.0; J5's plug head stops 2.5 mm short of the body's
end (1.0 today).

Rejected by the owner's choice: floor 8.5 alone (bodies equal in length but 1 mm apart along their links); upper-arm
body 0.5 mm longer (plug room at J2 / J3 shrinks, both plate prints change). For the line: bracket legs 5.05 / 6.05 (1.85 mm under
the M3 heads on -Y); walls back to 8 / 7 (undoes M3x8 on both faces of J5, 2026-12-06).

## Assumptions (not owner decisions)

| # | Assumption | Why |
|---|---|---|
| A1 | Labels in the assembly stay `upper_arm_body`, `upper_arm_lid`, `forearm_body`, `forearm_lid`. One STL per pair: `link_body.stl`, `link_lid.stl`, through `export_arm.SAME`; the four old STLs are deleted. | Checks, views and joints name the parts by place; the spacers were done this way on 2026-12-09. |
| A2 | `WRIST_FLOOR_T = J5_PLUG_H - SADDLE + 2.5` (was + 1.0). `J4_TO_J5` 41.0, `WRIST_BASE_Z` 179.0. | The 1.0 was an allowance, not a measured figure. |
| A3 | `J5_STATOR_Y = -RS00_BODY_L / 2` = -25.55. Everything placed from it follows: carrier legs' inner faces +/-34.55 (were -34.05 / +35.05), spacer, sleeve, 608 boss, plug slot (centred; 1 mm shorter, 48.8, as the plug's far edge moves from 22.9 to 22.4: the 2026-12-09 draft said longer, which was wrong). | Derived in `parts/wrist.py`; read from the code, to be confirmed by the build. |
| A4 | Notch: the wall's lower bevel is filled over the leg's whole width up to where the slanted foot edge's bevel starts, so the wall's outer face is flat down to the leg between x = +/-24. | The fill bar today is 1 mm tall; the pocket sits above it. |
| A5 | No ADR: the project keeps decisions in `DESIGN_NOTES.md`; an entry goes there. | Project convention. |

## Requirements

| # | Requirement |
|---|---|
| R1 | `forearm_body` is 138.0 mm long and is the same solid as `upper_arm_body` when one is laid on the other (same volume to 0.01 mm3; volume of the symmetric difference under 0.01 mm3). The same for `forearm_lid` and `upper_arm_lid`. |
| R2 | J3 axis to J5 axis is 220.0 mm; in `checks/skeleton_check.txt` the six skeleton lengths are unchanged except `Wrist frame -> J5 axis` 41.0. The forearm body runs 41.0 .. 179.0 from J3. |
| R3 | `wrist_j5_bracket`: both walls' outer faces at \|y\| = 33.05 = the legs' outer faces. Over the legs' width (\|x\| < 24) the outer face is one plane from the leg's lower end up into the wall: no chamfer or step at z = 0, no pocket at the leg's top corners. One valid solid. |
| R4 | Walls 7.5 mm, legs 5.55 mm, J5's screws (M3x8 both faces) and every other screw length unchanged; `fastener_check` 0 failures, BOM unchanged. `roll_end_rotor` stays M3x16: tightened, at most 5.0 mm in the rotor (4.3 expected). |
| R5 | `arm.py`: 0 clashes over `params.POSES`. Every check in `checks/` exits 0 with no new failures. |
| R6 | Every part that changed is listed with its volume before and after; parts not meant to change (all but `forearm_body`, `forearm_lid`, `forearm_roll_end_j4`, `wrist_j5_bracket`, `wrist_j6_carrier`) keep their volume. A part outside that list that changes is reported, not accepted silently. |
| R7 | Exports written again: `link_body.stl`, `link_lid.stl`, `forearm_roll_end_j4.stl`, `wrist_j5_bracket.stl`, `wrist_j6_carrier.stl`, `arm_home.step`, `export_arm.txt`. |
| R8 | `DESIGN_NOTES.md` entry; stale comments that state 138.5, 42.0, 180.5, 39.5, -25.05, -34.05 / +35.05 or "0.5 mm inside / outside" are corrected. |

## Checks

| # | Item |
|---|---|
| C1 | `checks/body_check.py` gains the R1 comparison (body against body, lid against lid). |
| C2 | A probe of `wrist_j5_bracket`'s outer skin at the leg / wall junction, both sides (R3), added to `checks/assembly_check.py`. |
| C3 | `arm.py` and all of `checks/*.py` (R2, R4, R5); volumes of all parts before and after (R6). |

## Not in scope

Renders and README are not regenerated. Nothing else on the bracket or the bodies changes.
