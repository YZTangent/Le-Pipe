# J5 fork split into two plates: requirement

Branch `split_j5_fork_plates`, base 7d8be38. Owner decisions 2026-12-19. No `docs/spec/` in this project; decision log is `DESIGN_NOTES.md`.
Figures below are read from the source at 7d8be38 or worked by hand from it. Nothing has been built.

## Purpose

Owner: "split the J5 fork into 2 plates just like the J2J3 plates". `wrist_j5_bracket` (one U: floor, two walls, two legs) becomes
two side plates that hold the J5 motor (RS00) between them, as the upper-arm plates hold the RS10P at J2 and J3.

## Owner decisions

| # | Decision |
|---|---|
| D1 | No floor. Two plates, a wall and a leg each. The forearm body's end stays 41 mm from the J5 axis and is open; the plug drops into it. |
| D2 | Outer faces stay at 33.05 mm from the mid-plane ("no need to expand the outer face"). `wrist_j6_carrier` is not redrawn. |
| D3 | Each plate cups the motor's end. The cup's rim is flush with the top of the dovetail pin (owner: "make the cup height flush with the top of the dovetail"), which makes the cup 2.35 mm deep (first asked: 2 mm). |
| D4 | `sim/` is not rebuilt in this change (owner: "ill rebuild later together with other changes"). |

## Figures

| # | Figure | Source |
|---|---|---|
| A1 | Parts: `wrist_j5_plate_motor` (-Y: 38 mm hole for `wrist_j5_spacer`, 6 x M3 stator seats) and `wrist_j5_plate_pivot` (+Y: 4 x M3 rear-cap seats, M3 insert bore for the pivot sleeve). `wrist_j5_bracket` is removed. | names: agent |
| A2 | Leg: 5.55 mm thick on the body's seat at y = 27.5, 48 mm wide, 40 mm long, one dovetail pin (4.3 mm high, top at y = 23.2) and 4 x M3, as `links.add_roll_legs` draws them today. `link_body` unchanged. | unchanged |
| A3 | Wall, above the body's end (z >= 0): from y = 23.2 to 33.05, 9.85 mm. It stands 4.3 mm inward of the leg's seat face; that step sits on the body's end face. | D2, D3 |
| A4 | Cup: R29.0 (RS00 barrel 28.5 + 0.5, the clearance of `links.MOTOR_CUP_R`), from the rim at y = 23.2 to its floor at y = 25.55, the motor's end face: 2.35 mm deep. 7.5 mm of wall behind the motor's end, as today. Rim 3.5 mm wide at the round end (R29.0 to R32.5). | radius: agent |
| A5 | The rim is the wall's whole inside face, not a ring. | agent |
| A6 | Outline seen along Y, rest blocks, 1 mm edge bevel round each outer face, J5 stator and rear screws (M3x8, heads sunk 3.0, 3.5 mm in thread), pivot insert (5 mm): as on `wrist_j5_bracket`. | unchanged |
| A7 | Removed with the floor: plug slot, 45 deg blend onto the body, wall-to-floor fillets, `P.WRIST_FLOOR_T` as a thickness of anything printed (`P.J4_TO_J5` stays 41.0). | D1 |
| A8 | `exports/stl/wrist_j5_bracket.stl` is deleted, not kept in `exports/stl/old/`. | agent |

## Requirements

| # | Requirement |
|---|---|
| R1 | `wrist.j5_plate_motor()` and `wrist.j5_plate_pivot()`: one valid solid each, with A2 .. A6. Their two solids do not overlap each other. |
| R2 | Against the J5 motor in place: 0 overlap; each end face on its cup floor (0.000 mm); radial air 0.5 mm round the barrel in the cup. |
| R3 | Against `link_body` in place: 0 overlap; each wall's step on the body's end face (0.000 mm); dovetail and leg screws as `dovetail_check` and `fastener_check` judge them today. |
| R4 | `wrist_j6_carrier`, `wrist_j5_spacer`, the pivot sleeve and every screw length are unchanged. The J5 stop tabs are recut from the two plates by the same code; `joint_stop_check` FAILURES: 0, with the J5 rows (0.000 mm at +/-120, clear at +/-119, cut at +/-121) as on the base. If the carrier's solid changes, the change is measured and reported. |
| R5 | `arm.py`: 0 clashes over `params.POSES`. Every `checks/*.py` exits as on the base; each changed record explained. A check that names `wrist_j5_bracket` names the two plates instead. |
| R6 | The gap from each plug's stand-in box (y up to 22.4) to the rim (y = 23.2) is measured and reported: 0.8 mm by hand. No overlap between plug box and plates. |
| R7 | `fastener_check` passes; `BOM.md` and `exports/bom_fasteners.txt` name the new parts. Fastener counts do not change; if they do, stop and report. |
| R8 | `export/export_wrist.py` writes `wrist_j5_plate_motor.stl` and `wrist_j5_plate_pivot.stl`, each outside face on the bed, cup and pin up; `arm_home.step`, `export_arm.txt` regenerated; A8. |
| R9 | Views that import `j5_bracket` build again; renders of the wrist regenerated. `parts/wrist.py` docstring, `README.md` assembly steps and `DESIGN_NOTES.md` say: plates and motor go together first, then slide onto the body's dovetails as one (the cups stop the walls being sprung over the motor). |
| R10 | Reported, not fixed: the two walls are tied only by the motor and the body (stiffness not assessed); the 0.8 mm plug gap is against a stand-in box, not a measured plug; `sim/` is stale (it still has `wrist_j5_bracket`); mass change of the wrist. |

## Out of scope

`sim/` (D4); strength or stiffness analysis; `wrist_j6_carrier` and J5 stop design; `link_body`; the J4 end piece's legs; cable routing.

## Blast radius

`j5_bracket()` is used by `wrist.j5_bracket_at` (J5 stop tabs and the carrier's limit cuts), `arm.py`, `export/export_wrist.py`,
seven checks (`joint_stop`, `spacer_fit`, `assembly`, `joint`, `j4_elbow`, `dovetail`, `rest_stop`) and six views. A part label
`wrist_j5_bracket` appears in `links.roll_leg_joint` callers, `BOM.md` and `sim/` (left as is).
