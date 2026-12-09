# One pivot sleeve for J2, J3 and J5: requirement

Branch `sleeve-collar` (continues `2026-12-08-sleeve-collar-requirement.md`), on df008e8. Owner decisions 2026-12-09.
Project decision log: `DESIGN_NOTES.md` (no `docs/spec/`, no `docs/adr/` on main). Not built yet.

## Purpose

Owner: the collared sleeve built for J2 / J3 is used at all three 608 bearings, with the J5 sleeve's measurements
("more accurate since I've printed and tested that").

## Owner decisions

| # | Decision |
|---|---|
| D1 | J5 takes the collared sleeve too: the raised 12 x 1.5 mm ring comes off `wrist_j5_bracket`, the sleeve's collar takes its place. |
| D2 | The sleeve follows J5's measurements: 8.2 mm OD (press fit in the 608), 6.7 mm in the bearing, 0.4 mm lead-in. |
| D3 | M3x8 at all three, the head sunk far enough that the screw has 3 mm in the heat-set insert. |

## Assumptions (not owner decisions)

| # | Assumption | Why |
|---|---|---|
| A1 | Head recess 3.2 mm (`F.M3.sink`): 8.2 mm of sleeve - 3.2 = 5.0 under the head, 8 - 5.0 = 3.0 in the 5 mm insert. The head lies 0.2 below the sleeve's end. | D3. 3.0 is `fastener_check`'s minimum: no margin. |
| A2 | One part, three off: collar 12 x 1.5, pin 8.2 x 6.7, 12.0 x 8.2 x 12.0 overall. One STL, `pivot_sleeve.stl`, written collar down; `upper_arm_sleeve.stl` and `wrist_j5_pivot_sleeve.stl` are removed. Part labels in the arm stay (`upper_arm_sleeve_j2` / `_j3`, `wrist_j5_pivot_sleeve`). | D1, D2; fewest renames in checks and views. |
| A3 | The 0.4 mm lead-in is on the pin's free end (J5's was on the boss end). | The sleeve now enters the bearing free end first. |
| A4 | J5 goes together as J2 / J3 do: 608 into the carrier's leg, sleeve into the 608 from inside, carrier slides down past the bracket with the collar filling the 1.5 mm gap, M3x8 from outside. | The collar cannot pass the 608's bore. Same 0 mm slide-in as the boss had. |
| A5 | J5's insert stays M3x5, in a through bore; its mouth moves from the boss's end to the wall's outside face (7.5 mm of wall, was 8.5 with the boss). | D1. |
| A6 | J2 / J3 clamp screws go from M3x12 to M3x8 (3.80 -> 3.00 mm in the insert); J5's stays M3x8 (4.30 -> 3.00). | D3. |

## Scope

In:

- `parts/links.py`: `pivot_sleeve(y0)` and `pivot_sleeve_seat(y0)` draw the common part from the face it sits on; J5's measurements; `ua_pivot_*` M3x8.
- `parts/wrist.py`: boss removed from `j5_bracket`; insert mouth on the wall; `j5_pivot_sleeve()` returns the common part; own sleeve constants removed; assembly order in the docstring.
- `checks/fastener_check.py`: the `SLEEVE_HEAD_H` allowance removed (the name is gone). `checks/j5_fit_check.py`: docstring.
- `export/export_arm.py` writes `pivot_sleeve.stl` (x3, collar down); `export/export_wrist.py` no longer writes the sleeve. `views/wrist_exploded.py`: sleeve drawn inside the carrier's leg.
- `arm.py`, all checks, both exports re-run; records regenerated; `DESIGN_NOTES.md` entry.

Out:

- Other screws. M3 lengths in use stay 6, 8, 12, 16 (M3x10 is not introduced; the leg screws stay M3x12).
- `renders/`.

## Done when

- `links.pivot_sleeve` is the only code that draws a pivot sleeve; the three parts are the same solid: valid, one solid, 12.0 x 8.2 x 12.0, largest cylinder radii 6.0 and 4.1.
- `wrist_j5_bracket` has nothing standing proud of its +Y wall's outside face on the J5 axis.
- `arm.py`: 0 clashes in all poses; all checks exit 0; `fastener_check` 0 failures with `ua_pivot_j2`, `ua_pivot_j3`, `j5_pivot` all M3x8, 3.00 mm in the insert.
- `exports/stl/pivot_sleeve.stl` exists (x3 in `export_arm.txt`); the two old sleeve STLs do not.
