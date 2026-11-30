# Arm bodies, inside redone: requirement

Branch `explore/body-inside`, base `main` d0fd7de.
Owner decisions 2026-11-29 and 2026-11-30. Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/`).
Built (2026-11-30). Owner, on the renders: "lgtm lets merge to main". Results are in the `DESIGN_NOTES.md` entry "2026-11-30, arm bodies: inside redone". Unless marked "measured", numbers are worked out from the constants in `parts/links.py`.

## Purpose

Owner, from the inside renders of `upper_arm_body` and `forearm_body`: too many cable openings, the lid stops short of the ends and leaves a strip hanging free over each end wall, the ribs are to be redone.

## Before

- Both bodies come from `_body()`: 55 x 55 mm, 4 mm walls, 9.5 mm side walls behind the plate seats.
- Per end: end-wall opening 30 x 26, floor slot 14 x 24, lid slot 14 x 24. The forearm's J4 end has no end-wall opening (`end_open=(False, True)`).
- Lid stops 6 mm short of each end (`LID_END`).
- Two 2 x 4 mm floor spines at y = +/-13, end wall to end wall; 2 x 4 mm cross ribs in the middle stretch only.
- Seats: upper arm 45 mm, screw rows 7.5 / 7.5 mm from the seat's ends; forearm 36 mm, rows 11.5 / 7.5 mm.

## Owner decisions

| # | Decision |
|---|---|
| D1 | Both bodies. |
| D2 | The two bodies are the same thing with a different length. No special case for the J4 end: "the J4 joint part already handles that". |
| D3 | Seat length 40 mm on both. |
| D4 | Lid runs the full length, its panel over both end walls. |
| D5 | All three openings stay at every end (end wall, floor, lid), all the same shape and size. |
| D6 | Ribs: a grid. The lengthwise ones matter most: three of them. Asked for 15 mm; after the nut-pocket conflict: "lets try 7mm for all 3 first". |
| D7 | On the bodies: the dovetail "ever so slightly" larger and the plate screws moved to the sides ("lets try that"). No figures given. |

## Assumptions (not owner decisions; made so that something can be drawn)

| # | Assumption | Why | Alternative |
|---|---|---|---|
| A1 | The common opening is 20 x 24 mm, R3 corners. End wall: 20 along Y, 24 along X, centred. Floor and lid: 20 along Y, 24 along Z, 4 to 28 mm from the end. | The lid's end screw bosses start at y = +/-12.5 and overlap the slot along Z, so the lid slot cannot be much wider than 20. The end-wall opening shrinks from 30 x 26. No plug or cable is modelled, so whether 20 x 24 passes what it must is not known. | Another size up to about 22 mm wide; or give up "same size" for the end wall. |
| A2 | The centre rib stops at the inner end of each floor slot (28 mm from each end). The two side ribs run end wall to end wall. | A rib at y = 0 crosses the floor slot, which is on the centreline. | Split each floor slot in two beside the centre rib; or move the floor slots off centre. |
| A3 | Side ribs at y = +/-12 (was +/-13). | 1 mm clear of the 20 mm floor slot; 2 mm clear of the nuts' way in. | |
| A4 | Plate-screw rows 7.5 mm from each end of every seat. The forearm's row at 11.5 mm moves to 7.5 mm. | One screw layout is needed for D2; 7.5 / 7.5 is the upper arm's. | 11.5 / 7.5 on both (then the four upper-arm plates' rows move instead). |
| A6 | D7 as built: dovetail 4.3 deep, 12 at the root, 20.6 at the tip (was 4 / 10 / 18; the renders the owner saw had 4.5 deep, which failed `dovetail_check`'s 2.0 mm between socket floor and nut pocket floor with 1.85); screws at x = +/-16 (was +/-12.6). Bodies and the parts on them only (upper-arm plates, J4 end piece, J5 bracket legs). | Head 2.6 mm from the edge of the 43 mm flat face; 3.64 mm of body between socket and screw hole; nut pocket 0.5 mm short of the cavity's corner chamfer. The J4 cup and elbow plates keep 4 / 10 and 12.6: on their 34 mm feet the heads already keep only 1.5 mm of wall. | Other figures; or the cup and elbow plates too, with wider feet. |
| A5 | Cross ribs stay 2 x 4 mm, U-shaped (floor and side walls). | Owner named only the lengthwise ribs' height. | |

## Requirements

| # | Requirement |
|---|---|
| R1 | `_body()` takes a length and nothing else that differs between the two bodies. `end_open` and the per-seat screw-row override are removed. Upper arm body stays 160 mm long, forearm body 114.4 mm (measured; a stale comment in `forearm_roll_parts` says 175.5 for its upper end, `params.WRIST_BASE_Z` is 180.5). |
| R2 | A 40 mm seat at each end, both sides: dovetail socket open at the body's end, four M3 holes with nut pockets, rows at 7.5 and 32.5 mm from the end (A4). |
| R3 | Parts that follow the seats: the four upper-arm plates (tongue 45 to 40 mm); `forearm_roll_end_j4` and `wrist_j5_bracket` (legs 36 to 40 mm, near row 4 mm closer to the plate). The elbow plates on the J4 cup stay 36 mm: they do not sit on a body. |
| R4 | Lid: one panel from end face to end face. No strip of body left over either end wall. Lid screws: a pair 20 mm from each end (between the two nut rows) and a pair at mid length, with bosses as now. |
| R5 | Openings per end: one in the end wall, one in the floor, one in the lid, identical in shape and size (A1). Same at all four ends. |
| R6 | Three lengthwise ribs on the floor, 2 mm thick, 7 mm tall, at y = 0 and +/-12 (A2, A3). Their tops are 0.6 mm below the lowest point of the lower nut pockets and 3.5 mm below the end-wall opening. |
| R7 | Cross ribs (A5) from end wall to end wall: at 13.3, 26.7 and 40 mm from each end, then evenly spaced in between at the pitch nearest 13.3 mm (upper arm: five more, 13.3 mm apart; forearm: two more, 11.5 mm apart). These stations miss the nut rows by 1.9 mm and the lid bosses by 1.7 mm. On the floor they are cut by the floor slots. |
| R4a | The lid panel rests on its ledge. On `main` the ledge is cut 1 mm too deep (measured: body ends at x = 24.5, panel starts at 25.5), so the lid sits only on its screw bosses; with a full-length lid that gap would show as a slit across each end face. Ledge now at 25.5 (measured: no gap, no overlap). |
| R7a | Known, not resolved: with the screws at x = +/-16 the lower nut pockets sit 4.2 to 10.8 mm above the floor (were 7.6 to 14.2), so their lower half is level with the 7 mm side ribs, which stand 5 mm in front of that wall. |
| R8 | Every plate-screw nut pocket can be reached from the lid opening with nothing in front of it: nut pockets are cut last, as now. Every lid-screw boss is whole. |

## Checks and records

| # | Item | State on this branch |
|---|---|---|
| C1 | Renders for the owner | Two rounds, body sheets from `views/upper_arm_body_view.py` and `views/j4_elbow_view.py`, assemblies from `views/upper_arm_view.py` and `views/j4_elbow_view.py`. Shown in the conversation, not kept in `renders/`. Both rounds predate the change from 4.5 to 4.3 mm. |
| C2 | Screw heads at 7.5 mm from the plate on the J4 end piece and J5 bracket legs | Not measured as a clearance. `dovetail_check`: both parts valid, screws pass through leg and wall, 0 overlap seated. |
| C3 | `checks/body_check.py` | Rewritten for the new body. Run: 82 ok, 0 failures. |
| C4 | `checks/dovetail_check.py` | Updated (body screws at 16, cup screws at 12.6, both dovetail sizes, head-to-edge line added). Run: 79 ok, 0 failures. |
| C5 | `arm.py` clash list and every other check (`assembly_check`, `j4_elbow_check`, `roll_check`, `j5_fit_check`, `rest_contact`, `loads`) | Not run. Their `.txt` files are for the old bodies. |
| C6 | `DESIGN_NOTES.md` entry | Done. |

## Out of scope

- `renders/` and `exports/`: already stale on `main`; not regenerated unless the owner asks.
- `checks/loads.py`, strength sizing, print orientation.
- Cable routes and plug sizes.
- The elbow plates and the J4 cup.
