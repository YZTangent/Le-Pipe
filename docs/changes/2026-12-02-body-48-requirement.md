# Arm bodies, 48 mm section, plug room, lid tabs: requirement

Branch `body-48`, base `main` 754de74 (after the merge of `elbow-solid-wedge`).
Owner decisions 2026-12-02. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).

## Purpose

Owner, with the printed bodies in hand and the motors not yet arrived:

- c1: does a 10 mm bent XT30 (2+2) fit between J2 / J3 and the body? "it looks kinda too small".
- i1: "make the body the same height as the tongue, and make the fillets blend in seamlessly at the tongue length".
- i2: "i want the cover to extend until the side holes".
- Lid screws: "the covers do not have an offset for the m3 screw head".

## Before (main 754de74)

- Both bodies from `links._body()`: 55 (X) x 55 (Y) mm, R6 on the four long edges all along. Upper arm 160 mm, forearm 140.5 mm.
- Plate tongues and legs 43 mm wide, on the flat part of the body's side face between the rounded edges.
- Upper-arm body ends 30 mm from the J2 / J3 axes (`MOTOR_GAP`): 1.5 mm from the 28.5 mm barrel.
- End-wall opening 20 x 24 mm, a closed hole. Lid: flat panel, end to end.
- Lid screws at y = +/-16.5, plain 3.4 mm holes through the 4 mm lid, no counterbore. Insert bosses with a 45 deg underside.

## Owner decisions

| # | Decision |
|---|---|
| D1 | Body and tongue both 48 mm (owner chose 43, then, on the nut pockets not fitting: \"meet in the middle\", then 48 of 47 / 48 / 49). |
| D2 | Body corners square under the tongue; R6 only between the seats, fading to zero at the tongue's end, and \"it should also blend into the tongue's corner fillet\". |
| D3 | Both bodies. The J4 end piece's plate goes to 48 too; the J5 bracket's legs go from 43 to 48. |
| D4 | c1: the body ends move away from the motors, the links stay 220 mm (option A1). The end opening stays centred; the cable jogs sideways in the gap. |
| D5 | i2: the lid reaches down each end wall to the opening: \"when the cover is removed, the holes on each end is not a hole but a u shape\". |
| D6 | Lid screws: holes moved slightly toward the centre, lowered so the M3 head sits flush inside the lid, and the slopes to the heat-set inserts less steep. |

## Assumptions (not owner figures; shown to the owner in the design summary and accepted with \"looks good\")

| # | Assumption | Why |
|---|---|---|
| A1 | Body ends 41 mm from the J2 / J3 axes: 28.5 barrel + 10 plug + 1.5 air + 1. Upper-arm body 138 mm. | Plug height 10 mm is the owner's; its 16.5 x 6.5 mm footprint is the spec's and is marked unverified there. |
| A2 | Lid screws at y = +/-14.5. | A 5.8 mm counterbore at 16.5 breaks out of the side of the lid's 2 mm plug (edge at 18.5); at 14.5 it keeps 1.1 mm. |
| A3 | Counterbore 5.8 x 3.2 mm (as the plate screws); a 1 mm pad under the lid at each screw (5 mm locally, 1.8 mm under the head); insert bosses 1 mm lower. | The 4 mm lid would leave 0.8 mm under a 3.2 mm counterbore. |
| A4 | Boss undersides 30 deg off the side wall (were 45). | \"less steep\" read as a longer, gentler ramp. |
| A5 | The two side ribs are notched at each lower nut station. | At 48 mm the lower nut pockets lie wholly below the 7 mm rib tops. |
| A6 | Fade of the R6 edge: over the tongue's 6 mm corner radius, from square at the start of the tongue's corner to R6 at the tongue's end. | D2 gives no length. |
| A7 | Lid tab: 20 mm wide (the opening's width) less 0.15 mm fit each side, as thick as the end wall. | |

## Requirements

| # | Requirement |
|---|---|
| R1 | `_body()` section 48 (X) x 55 (Y) at both lengths. Plate screws stay at x = +/-16, dovetail stays 4.3 / 12 / 20.6. |
| R2 | Over each 40 mm seat the body's four corners are square and the 48 mm tongue or leg covers the side face edge to edge. Between the seats the long edges are R6; the transition follows A6. Nothing stands proud of the 48 x 55 section. |
| R3 | Tongues of the four upper-arm plates, legs of `forearm_roll_end_j4` and of `wrist_j5_bracket`: 48 mm wide. `forearm_roll_end_j4`'s plate 48 mm in X. The J5 bracket otherwise unchanged (57 mm). |
| R4 | Upper-arm body from 41 to 179 mm along the link (138 mm). Plates reach it: their tongues start at 41. `UPPER_ARM_L` unchanged. |
| R5 | A mated-plug box, 16.5 x 6.5 mm and 10 mm off the barrel, on the body-facing socket of J2 and of J3, clears the body and the plates. Checked in `checks/body_check.py`. |
| R6 | Each end-wall opening is a U, 20 mm wide, open to the lid face. The lid carries a tab at each end that closes the U down to the opening's upper edge. Lid on the body: no overlap. |
| R7 | Lid screws per A2, A3: head flush or below the lid's face, counterbore whole (not broken out at the lid's edge or into the lid opening), bosses whole. |
| R8 | Boss undersides per A4, clear of the floor ribs. |
| R9 | Every plate-screw nut can reach its pocket (A5). |

## Checks and records

- `checks/body_check.py` and `checks/dovetail_check.py` updated and run.
- `arm.py` clash list, `j4_elbow_check`, `roll_check`, `rest_contact`, `loads` rerun.
- Renders of both bodies, lid on and off, shown to the owner before any merge.
- `DESIGN_NOTES.md` entry.

## Out of scope

- `renders/`, `README.md`, `exports/` on main.
- Strength sizing, print orientation.
- The elbow housing, the fork, the wrist bracket's walls.
